"""Host-only arm/disarm soak of a PX4 SITL build (TASK-035 amendment A2 validation). Never touches the Pi.

Runs one `px4_sitl_nolockstep` build with the SIH quadcopter (non-lockstep, so the POSIX HRT thread and callout queue
are the same code path as the Pi's HITL build), pinned with `taskset` to the given CPUs, next to the TASK-034 `mb1`
memory-bandwidth co-runner on other CPUs. It cycles `commander arm -f` / `commander disarm -f`; every edge makes
mag_bias_estimator and gyro_calibration re-arm their own periodic HRT timer (the A1 M1 trigger). After every edge
it checks liveness: vehicle_angular_velocity and cpuload fresh, the commander loop advancing. On the first failure it
captures `pi_armed_runtime.thread_diagnostics` of the live process, then tears everything down.

    python3 -m common_pil.hrt_harness.sitl_soak --build BUILD_DIR --label w11 --instance 11 --cpus 5,6 \
        --co-cpus 7 --edges 400 --out soak_w11.json
"""
import argparse
import hashlib
import json
import os
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

from common_pil import pi_armed_runtime as par

REPO = Path(__file__).resolve().parents[2]
MB1_SRC = REPO / "common_pil/membw/mb1.c"


def edge_confirmed(status_text, want_armed):
    """True only if `commander status` reports exactly the requested state. par.arm_state() is True for Disarmed,
    False for Armed and None when the line is missing, so a missing line never confirms either edge."""
    state = par.arm_state(status_text)
    return state is not None and state == (not want_armed)


def cycles_advanced(before, after):
    """A perf reset is not evidence that the commander loop advanced."""
    return before is not None and after is not None and after > before


def pgrep_px4():
    """True if a px4 process exists, False if pgrep proved none (rc 1); any other result is an error."""
    rc = subprocess.run(["pgrep", "-x", "px4"], capture_output=True).returncode
    if rc not in (0, 1):
        raise RuntimeError(f"pgrep failed (rc {rc}); PX4 state unknown")
    return rc == 0


class Soak:
    def __init__(self, build, instance, cpus, workdir):
        self.build, self.instance, self.cpus, self.workdir = Path(build), str(instance), cpus, Path(workdir)
        self.proc = None

    def client(self, module, *args, timeout=5.0):
        p = subprocess.run([str(self.build / "bin" / f"px4-{module}"), "--instance", self.instance, *args],
                           capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout + p.stderr

    def start(self):
        env = dict(os.environ, PX4_SIM_MODEL="sihsim_quadx", PX4_SYS_AUTOSTART="10040")
        self.log = open(self.workdir / "px4.log", "w")
        self.proc = subprocess.Popen(["taskset", "-c", self.cpus, str(self.build / "bin/px4"), "-i", self.instance, "-d",
                                      "-w", str(self.workdir), "-s", str(self.build / "etc/init.d-posix/rcS"),
                                      str(self.build / "etc")], env=env, stdout=self.log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        deadline = time.monotonic() + 60
        while time.monotonic() < deadline:
            time.sleep(1.0)
            try:
                if par.arm_state(self.client("commander", "status")[1]) is True and self.liveness()["ok"]:
                    break
            except subprocess.TimeoutExpired:
                pass
        else:
            raise RuntimeError("SITL did not come up live and Disarmed")
        if self.client("mag_bias_estimator", "status")[0] != 0:
            self.client("mag_bias_estimator", "start")
        return {m: self.client(m, "status")[0] == 0 for m in ("mag_bias_estimator", "gyro_calibration")}

    def liveness(self):
        out = {}
        try:
            a = self.client("commander", "status")[1]
            out["angular_velocity_age_s"] = par.listener_sample(self.client("listener", "vehicle_angular_velocity",
                                                                             "-n", "1")[1], "timestamp_sample")[0]
            out["cpuload_age_s"] = par.listener_sample(self.client("listener", "cpuload", "-n", "1")[1], "load")[0]
            time.sleep(0.2)
            b = self.client("commander", "status")[1]
            out["commander_cycles"] = [par.commander_cycles(a), par.commander_cycles(b)]
            out["commander_alive"] = cycles_advanced(*out["commander_cycles"])
        except subprocess.TimeoutExpired as e:
            out["timeout"] = str(e)
        av, cl = out.get("angular_velocity_age_s"), out.get("cpuload_age_s")
        out["ok"] = (av is not None and av < 0.5 and cl is not None and cl < 1.5 and bool(out.get("commander_alive"))
                     and "timeout" not in out)
        return out

    def stop(self):
        if self.proc and self.proc.poll() is None:
            for sig, wait in ((signal.SIGINT, 5), (signal.SIGKILL, 5)):
                try:
                    os.killpg(self.proc.pid, sig)
                    self.proc.wait(timeout=wait)
                    break
                except (ProcessLookupError, subprocess.TimeoutExpired):
                    continue
        if getattr(self, "log", None):
            self.log.close()


class CoRunner:
    """mb1 --mode bw pinned to co_cpus, restarted until stopped (mb1 caps one run's duration)."""

    def __init__(self, co_cpus, workdir):
        self.bin = Path(workdir) / "mb1"
        subprocess.run(["gcc", "-O3", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pthread", str(MB1_SRC), "-o",
                        str(self.bin)], check=True)
        self.co_cpus, self.workdir, self.stop_ev, self.proc, self.runs = co_cpus, Path(workdir), threading.Event(), None, 0
        self.thread = threading.Thread(target=self._loop, daemon=True)

    def _loop(self):
        threads = len(self.co_cpus.split(","))
        while not self.stop_ev.is_set():
            self.runs += 1
            self.proc = subprocess.Popen(["taskset", "-c", self.co_cpus, str(self.bin), "--mode", "bw", "--threads",
                                          str(threads), "--duration-s", "300", "--no-go-wait", "--out",
                                          str(self.workdir / f"mb_events_{self.runs}.jsonl")],
                                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.proc.wait()

    def start(self):
        self.thread.start()

    def stop(self):
        self.stop_ev.set()
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            self.proc.wait(timeout=10)


def soak(build, label, instance, cpus, co_cpus, edges, hold_s, workdir):
    s, co = Soak(build, instance, cpus, workdir), CoRunner(co_cpus, workdir) if co_cpus else None
    report = {"label": label, "build": str(build), "px4_sha256": hashlib.sha256((Path(build) / "bin/px4").read_bytes()).hexdigest(),
              "cpus": cpus, "co_cpus": co_cpus, "edges_planned": edges, "hold_s": hold_s, "edges_done": 0,
              "verdict": None, "failure": None, "t_start_unix": time.time()}
    try:
        if pgrep_px4():
            raise RuntimeError("another PX4 process exists; refusing the host soak")
        if co:
            co.start()
        report["trigger_modules_running"] = s.start()
        if not all(report["trigger_modules_running"].values()):
            raise RuntimeError(f"trigger modules not running: {report['trigger_modules_running']}")
        armed = False
        report["edges_confirmed"] = 0
        for n in range(edges):
            want_armed = not armed
            rc, text = s.client("commander", "arm" if want_armed else "disarm", "-f")
            armed = want_armed
            # every edge must really happen: the commander must report the requested state within 3 s
            deadline, confirmed = time.monotonic() + 3.0, False
            while time.monotonic() < deadline and not confirmed:
                confirmed = edge_confirmed(s.client("commander", "status")[1], want_armed)
                if not confirmed:
                    time.sleep(0.05)
            if not confirmed:
                live = s.liveness()
                report["verdict"] = "STALL" if not live["ok"] else "EDGE_NOT_CONFIRMED"
                report["failure"] = {"edge": n + 1, "edge_kind": "arm" if armed else "disarm", "liveness": live,
                                     "command_rc": rc, "command_output": text[-400:]}
                report["thread_diagnostics"] = par.thread_diagnostics(s.proc.pid, command=lambda *a: s.client(*a))
                break
            report["edges_confirmed"] += 1
            time.sleep(hold_s)
            live = s.liveness()
            report["edges_done"] = n + 1
            if not live["ok"]:
                report["verdict"] = "STALL"
                report["failure"] = {"edge": n + 1, "edge_kind": "arm" if armed else "disarm", "liveness": live,
                                     "commander_status": s.client("commander", "status", timeout=5)[1][-800:]}
                report["thread_diagnostics"] = par.thread_diagnostics(s.proc.pid, command=lambda *a: s.client(*a))
                break
        else:
            report["verdict"] = "NO_STALL"
    except Exception as e:  # noqa: BLE001
        report["verdict"] = report["verdict"] or "HARNESS_ERROR"
        report["harness_error"] = f"{type(e).__name__}: {e}"
    finally:
        s.stop()
        if co:
            co.stop()
            report["co_runner_restarts"] = co.runs
        report["t_end_unix"] = time.time()
    return report


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build", required=True)
    ap.add_argument("--label", required=True)
    ap.add_argument("--instance", type=int, required=True)
    ap.add_argument("--cpus", required=True)
    ap.add_argument("--co-cpus", default="")
    ap.add_argument("--edges", type=int, default=400)
    ap.add_argument("--hold-s", type=float, default=0.6)
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    with tempfile.TemporaryDirectory(prefix=f"sitl_soak_{a.label}_") as work:
        rep = soak(a.build, a.label, a.instance, a.cpus, a.co_cpus, a.edges, a.hold_s, work)
        tail = (Path(work) / "px4.log").read_text(errors="replace")[-4000:] if (Path(work) / "px4.log").exists() else ""
        rep["px4_log_tail"] = tail
    Path(a.out).write_text(json.dumps(rep, indent=1))
    print(json.dumps({k: rep.get(k) for k in ("label", "verdict", "edges_done", "failure")}, default=str)[:2000])


if __name__ == "__main__":
    main()
