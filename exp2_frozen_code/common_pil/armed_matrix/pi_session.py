"""Pi-side platform and co-runner session for one `rq4-mx-1` run. Runs ON the Pi, beside (never inside) the TASK-035
PX4 runner. It arms nothing, touches no PX4 process, and starts no network listener.

Line protocol (stdout out, stdin in):

  -> STARTED
  -> QUIET {json}         the quiet-Pi gate (whole SoC <= 2 % busy over 20 s, load1 <= 0.25) and pre-run temperature
  -> READY {json}         platform snapshot before the run; BW: MB1 built, self-tested and idle (MB_READY)
  <- GO                   host: PX4 MAVLink is ready, the scenario has not started; BW: MB1 released
  -> GO_ACK {json}        PX4 thread placement observed; frequency sampling started
  <- STOP                 host: the scenario has ended
  -> RESULT {json}        after teardown; the same object is written to <run-dir>/platform_session.json

The host sends ALIVE about every second once READY is out; silence longer than 10 s tears the session down. C0 runs
the same session without a co-runner, so both conditions carry identical platform evidence.

    python3 -m common_pil.armed_matrix.pi_session --condition C0|BW --run-dir DIR --stage-dir DIR
"""
import argparse
import json
import os
import select
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from common_pil.membw import pi_membw as pm

SCHEMA = "rq4-platform-1"
QUIET_WINDOW_S, QUIET_MAX_BUSY, QUIET_MAX_LOAD1, QUIET_WAIT_MAX_S, TEMP_MAX_C = 20.0, 0.02, 0.25, 5400.0, 45.0
CO_RUNNER = {"mode": "bw", "threads": 2, "placement": "iso", "registry": "mb_placements_v2.json"}
DURATION_CAP_S = 240
# TASK-035 A2 ladder step L3 only (a Disarmed soak longer than a matrix attempt): never used by a matrix attempt
L3_DURATION_CAP_S = 900
DURATION_CAPS_S = (DURATION_CAP_S, L3_DURATION_CAP_S)
SILENCE_S = 10.0
GO_WAIT_MAX_S = 900.0
FREQ_PERIOD_S = 2.0


def emit(tag, obj=None):
    print(tag if obj is None else f"{tag} {json.dumps(obj, sort_keys=True, default=str)}", flush=True)


def temp_c(text):
    try:
        return float(str(text).split("'")[0])
    except (TypeError, ValueError):
        return None


class Aborted(RuntimeError):
    pass


class FrequencySampler(threading.Thread):
    """Read-only per-core scaling_cur_freq every ~2 s (never changes a governor or frequency)."""

    def __init__(self, read=pm.cpu_frequency_state, clock_ns=time.monotonic_ns, period_s=FREQ_PERIOD_S):
        super().__init__(daemon=True)
        self.read, self.clock_ns, self.period_s = read, clock_ns, period_s
        self.samples, self._halt = [], threading.Event()

    def run(self):
        while not self._halt.is_set():
            self.samples.append({"t_mono_ns": self.clock_ns(), "khz": list(self.read()["cpu_freq_khz"])})
            self._halt.wait(self.period_s)

    def stop(self):
        self._halt.set()
        self.join(timeout=5)


def pgrep(name):
    return subprocess.run(["pgrep", "-x", name], capture_output=True, text=True).stdout.split()


def execute(condition, run_dir, stage_dir, *, stdin_fd=0, quiet_fn=pm.quiet_check, health_fn=pm.platform_health,
            co_runner_cls=pm.MbCoRunner, sampler_cls=FrequencySampler, cpu_stat_fn=pm.per_cpu_stat,
            busy_fn=pm.busy_fractions, threads_fn=pm.sample_thread_scheduling, pgrep_fn=pgrep,
            quiet_wait_max_s=QUIET_WAIT_MAX_S, silence_s=SILENCE_S, go_wait_max_s=GO_WAIT_MAX_S, install_signals=True,
            co_runner_duration_s=DURATION_CAP_S):
    if condition not in ("C0", "BW"):
        raise ValueError("condition must be C0 or BW")
    if co_runner_duration_s not in DURATION_CAPS_S:
        raise ValueError(f"co-runner duration must be one of {DURATION_CAPS_S}")
    run_dir = Path(run_dir)
    run_dir.mkdir(parents=True, exist_ok=False, mode=0o700)
    result = {"schema": SCHEMA, "condition": condition, "run_dir": str(run_dir), "ready": False, "co_runner": None,
              "px4": {"pid": None, "threads": None}, "frequency_samples": [], "quiet_gate": None,
              "left": {"px4": None, "mb1": None}, "co_runner_duration_s": co_runner_duration_s}
    co = sampler = None
    stdin = os.fdopen(stdin_fd, "rb", buffering=0, closefd=False)
    last = [time.monotonic()]

    def read_line(timeout, enforce_silence):
        end = time.monotonic() + timeout
        while True:
            if select.select([stdin], [], [], max(0.0, min(1.0, end - time.monotonic())))[0]:
                line = stdin.readline()
                if not line:
                    raise Aborted("control channel closed")
                last[0] = time.monotonic()
                text = line.strip().decode(errors="replace")
                if text != "ALIVE":
                    return text
            if enforce_silence and time.monotonic() - last[0] > silence_s:
                raise Aborted(f"no word from the host for more than {silence_s:.0f} s")
            if time.monotonic() >= end:
                return None

    def interrupted(signum, frame):
        raise Aborted(f"signal {signum}")
    if install_signals:
        for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
            signal.signal(sig, interrupted)
    try:
        emit("STARTED")
        waited0 = time.monotonic()
        while True:  # the SoC must be quiet and cool BEFORE any PX4 or co-runner load exists
            q = quiet_fn(QUIET_WINDOW_S, QUIET_MAX_BUSY, QUIET_MAX_LOAD1)
            before = health_fn()
            t = temp_c(before.get("temp_c"))
            q["waited_s"] = time.monotonic() - waited0
            q["temp_c"], q["temp_max_c"] = t, TEMP_MAX_C
            result["quiet_gate"] = {**q, "quiet": bool(q["quiet"] and t is not None and t <= TEMP_MAX_C)}
            if result["quiet_gate"]["quiet"]:
                break
            if time.monotonic() - waited0 > quiet_wait_max_s:
                raise Aborted("the Pi did not become quiet and cool within the wait limit")
        result["before"] = before
        emit("QUIET", result["quiet_gate"])
        if condition == "BW":
            co = co_runner_cls(stage_dir, run_dir / "co_runner", CO_RUNNER["threads"], co_runner_duration_s,
                               CO_RUNNER["placement"], CO_RUNNER["mode"], CO_RUNNER["registry"])
            co.start()  # builds, self-tests against the reference-derived values, idles at MB_READY
        result["ready"] = True
        emit("READY", {"before": before, "co_runner_ready": bool(co and co.result.get("ready"))})
        last[0] = time.monotonic()
        line = read_line(go_wait_max_s, True)
        if line != "GO":
            raise Aborted(f"expected GO, got {line!r}")
        cpu_before = cpu_stat_fn()
        if co is not None:
            co.go()
        result["at_go"] = health_fn()  # temperature and per-core frequency at GO: a covariate for both conditions
        sampler = sampler_cls()
        sampler.start()
        pids = pgrep_fn("px4")
        result["px4"]["pid"] = int(pids[0]) if len(pids) == 1 else None
        if result["px4"]["pid"] is not None:
            result["px4"]["threads"] = threads_fn(result["px4"]["pid"])
        emit("GO_ACK", {"px4_pid": result["px4"]["pid"], "co_runner_started": bool(co and co.result.get("started"))})
        while True:
            line = read_line(60.0, True)
            if line == "STOP":
                break
            if line is not None:
                raise Aborted(f"unexpected control line {line!r}")
        result["busy_fraction_per_cpu"] = {str(k): v for k, v in busy_fn(cpu_before, cpu_stat_fn()).items()}
    except BaseException as error:  # noqa: BLE001 -- every path must stop what this session owns
        result["error"] = f"{type(error).__name__}: {error}"
    finally:
        if install_signals:
            for sig in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
                signal.signal(sig, signal.SIG_IGN)
        if sampler is not None:
            sampler.stop()
            result["frequency_samples"] = sampler.samples
        if co is not None:
            try:
                result["co_runner"] = co.stop() if co.proc is not None else co.result
            except BaseException as error:  # noqa: BLE001
                result["co_runner"] = co.result
                result["teardown_error"] = f"{type(error).__name__}: {error}"
        try:
            result["after"] = health_fn()
            result["left"] = {"px4": None, "mb1": bool(pgrep_fn("mb1"))}
        except BaseException as error:  # noqa: BLE001
            result["after_error"] = f"{type(error).__name__}: {error}"
        (run_dir / "platform_session.json").write_text(json.dumps(result, indent=1, sort_keys=True, default=str) + "\n")
    emit("RESULT", result)
    return 0 if "error" not in result and "teardown_error" not in result else 1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--condition", required=True, choices=("C0", "BW"))
    ap.add_argument("--run-dir", type=Path, required=True)
    ap.add_argument("--stage-dir", type=Path, required=True, help="directory holding the staged common_pil/membw files")
    ap.add_argument("--co-runner-duration-s", type=int, default=DURATION_CAP_S, choices=DURATION_CAPS_S,
                    help=f"MB1 duration cap (default {DURATION_CAP_S}; {L3_DURATION_CAP_S} only for the A2 L3 soak)")
    a = ap.parse_args(argv)
    return execute(a.condition, a.run_dir.resolve(), a.stage_dir.resolve(), co_runner_duration_s=a.co_runner_duration_s)


if __name__ == "__main__":
    sys.exit(main())
