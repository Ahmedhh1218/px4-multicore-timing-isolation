"""Host-side orchestration of TASK-042 (design mx2-1): one attempt, and the stage loop around it (plan §8).

One attempt mirrors the reviewed `rq4-mx-1` flow (`armed_matrix.stage.run_attempt`: quiet Pi, staged tree = commit,
containment preflight, armed check with the token, MAVLINK_READY, GO, armed run, simultaneous STOP of both Pi sessions,
evidence copy, hash-linked attempt_result.json). Differences, all declared in the plan:
- the Pi platform session is `armed_mx2.pi_session2` (7 conditions, co-runners from the flat TASK-041 stage);
- the flight is `armed_mx2.live2` (hash-locked A2), whose phase events arrive on a dedicated pipe;
- a PulseRelay thread turns those events into the numbered PULSE_ON/PULSE_OFF handshake (P20/P40/P80 only), checks
  each acknowledgement (sequence, deadline, round trip <= 1.0 s, not after TRACK ended) and records everything;
  any violation is a host SAFETY STOP and the flight gets SIGINT (live2's graceful operator abort);
- a host-timing preflight probe before every attempt; a fixed 1.8 GHz clock for the window, restored afterwards.

Nothing here runs without a Pi; it is reviewed and exercised against fakes before any hardware use.

    python3 -m common_pil.armed_mx2.stage2 run --stage M0|M1|MX --root DIR [--armed-confirmed-by-operator]
"""
import argparse
import datetime
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from common_pil import armed_pi_stage as aps
from common_pil.armed_matrix import stage as rq4stage  # generic helpers only: stage_on_pi, runner_command, finish_both,
from common_pil.armed_mx2 import design2, evidence2, live2  # LineRunner, _scp (the pinned file is not modified)

REPO = design2.DESIGN_PATH.parents[2]
FLAT_STAGE = "/home/user1/px4-build/task041-stage"
STAGE_FILES = (*rq4stage.STAGE_FILES, "common_pil/armed_mx2/__init__.py", "common_pil/armed_mx2/pause.py",
               "common_pil/armed_mx2/pi_session2.py", "common_pil/memreg/__init__.py", "common_pil/memreg/pi_memreg.py",
               "common_pil/memreg/pi_quota.py")
LIVE_TIMEOUT_S, LIVE_GRACE_S = 400, 90
ACK_TIMEOUT_S, BUDGET_MARGIN_S, OFF_ACK_TIMEOUT_S = 1.0, 1.0, 2.0
PAUSE_CONDITIONS = ("P20", "P40", "P80")
PAUSE_CONDITIONS3 = ("P40", "P50", "P60", "P70", "P80", "P20X4")  # TASK-043 Experiment 6 (mx3-1)
TRAINS_FILE3 = "common_pil/armed_mx2/trains_mx3_v1.json"
STAGE_FILES3 = (*STAGE_FILES, "common_pil/armed_mx2/trains3.py", TRAINS_FILE3)
TRAINS_FILE4 = "common_pil/armed_mx2/trains_mx4_v1.json"
STAGE_FILES4 = (*STAGE_FILES, "common_pil/armed_mx2/trains3.py", "common_pil/armed_mx2/trains4.py", TRAINS_FILE4)
CONTROLLER_FILE3 = "common_pil/armed_mx2/controller_mx3_c2.json"  # plan 42: the frozen controller amendment mx3-1/c2
CONTROLLER_FILE4 = "common_pil/armed_mx2/controller_mx4_c4.json"  # plan 43: the frozen controller amendment mx4-1/c4
CONTROLLER_FILE5 = "common_pil/armed_mx2/controller_mx4_c5.json"  # plan 45: the frozen controller amendment mx4-1/c5
CONTROLLER_FILE6 = "common_pil/armed_mx2/controller_mx4_c6.json"  # plan 47: the frozen controller amendment mx4-1/c6
CONTROLLER_FILES = {"mx3-1": CONTROLLER_FILE3, "mx4-1": CONTROLLER_FILE6}  # the design's current amendment (plan 47)
# plans 45/47: c6's controller sources that are not in the common stage (pause5 compiles scan5.c on the Pi; pause6)
CONTROLLER_EXTRA_FILES = {"mx3-1": (), "mx4-1": ("common_pil/armed_mx2/pause5.py", "common_pil/armed_mx2/scan5.c",
                                                 "common_pil/armed_mx2/pause6.py", "common_pil/armed_mx2/c6_freeze.py")}
# TASK-043 design-specific pieces, by version (Experiment 4 keeps its own code path: version None)
TRAIN_DESIGNS = {"mx3-1": {"trains": TRAINS_FILE3, "files": STAGE_FILES3, "pause": PAUSE_CONDITIONS3,
                           "kind": "mx3_stage_summary"},
                 "mx4-1": {"trains": TRAINS_FILE4, "files": STAGE_FILES4,
                           "pause": tuple(f"{p}{d}" for p in ("P", "BWP") for d in (40, 50, 60, 70, 80)),
                           "kind": "mx4_stage_summary"}}


# TASK-043 Experiment 9 (design mx5-1, plan section 48): no trains and no controller; RT arms run the unchanged PX4 runner
# with its soft RLIMIT_RTPRIO raised to 99 by prlimit (PX4 inherits it and takes its upstream SCHED_FIFO path).
MX5 = {"files": STAGE_FILES, "kind": "mx5_stage_summary", "rt_arms": ("BWRT", "BWRTREG")}
RT_PREFIX = "prlimit --rtprio=99:99 -- "


def runner_command5(remote, mode, pi_run, params, rt):
    """The unchanged runner command (armed_matrix.stage.runner_command), prefixed by prlimit for an RT arm."""
    cmd = rq4stage.runner_command(remote, mode, pi_run, params)
    if not rt:
        return cmd
    if cmd[-1].count("&& exec ") != 1:
        raise RuntimeError("runner command layout changed: cannot place the RT prefix")
    return [*cmd[:-1], cmd[-1].replace("&& exec ", "&& exec " + RT_PREFIX, 1)]


def platform_command5(remote, condition, platform_dir, slot):
    return [*aps.SSH, aps.PI_HOST,
            f"cd ~/{remote} && exec python3 -m common_pil.armed_mx2.pi_session2 --condition {condition} "
            f"--run-dir {platform_dir} --stage-dir {FLAT_STAGE} --design mx5-1 --slot {slot}"]


def boot_state_source():
    """The self-contained script pi_boot_state sends to the Pi (plan 48.23: it must carry ISO_TOKENS too)."""
    import inspect
    from common_pil.armed_mx2 import pi_session2
    return ("from pathlib import Path\nimport json\n" + f"ISO_TOKENS = {pi_session2.ISO_TOKENS!r}\n"
            + inspect.getsource(pi_session2._read) + "\n" + inspect.getsource(pi_session2.boot_state_raw)
            + "\nprint(json.dumps(boot_state_raw()))\n")


def pi_boot_state():
    """Plan 48.6: the Pi's raw boot-state record, read with pi_session2's own functions (sent as source), for the IS
    pre-check; every attempt records and gates it again on its own."""
    src = boot_state_source()
    out = subprocess.run([*aps.SSH, aps.PI_HOST, "python3 -"], input=src, capture_output=True, text=True, timeout=30)
    if out.returncode != 0:
        raise RuntimeError(f"boot-state read failed: {out.stderr[-300:]}")
    return json.loads(out.stdout.strip().splitlines()[-1])


class LineRunner2(rq4stage.LineRunner):
    def expect_any(self, tags, timeout):
        """(tag, payload) for the first line starting with any of `tags` within `timeout` (other lines are logged)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            line = self._line(min(0.05, max(0.0, end - time.monotonic())))
            if line is None:
                continue
            if line == "":
                raise aps.StageError(f"Pi session ended while waiting for {tags}")
            self.log.write("<< " + line)
            self.log.flush()
            for tag in tags:
                if line.startswith(tag + " ") or line.strip() == tag:
                    rest = line[len(tag):].strip()
                    return tag, (json.loads(rest) if rest else None)
            if line.startswith("RESULT"):
                raise aps.StageError(f"Pi session finished early: {line[:300]}")
        return None, None


def ack_valid(tag, ack, seq, budget):
    """A PULSE_ACK is valid only if accepted, for this sequence number, with the budget that was sent and a finite
    deadline (review impl r3, B1)."""
    import math
    if tag != "PULSE_ACK" or not isinstance(ack, dict) or ack.get("accepted") is not True or ack.get("seq") != seq:
        return False
    dl, b = ack.get("deadline"), ack.get("budget_s")
    return (isinstance(dl, (int, float)) and not isinstance(dl, bool) and math.isfinite(dl)
            and isinstance(b, (int, float)) and not isinstance(b, bool) and math.isfinite(b)
            and abs(b - round(budget, 3)) <= 1e-3)


class PulseRelay(threading.Thread):
    """Reads live2's phase pipe; for pause conditions runs the numbered handshake with the Pi session."""

    def __init__(self, read_fd, platform, condition, end_s, on_safety_stop, clock=time.monotonic,
                 pause_conditions=PAUSE_CONDITIONS):
        super().__init__(daemon=True)
        self.f = os.fdopen(read_fd, "r")
        self.platform, self.condition, self.end_s = platform, condition, end_s
        self.pause_conditions = pause_conditions
        self.on_safety_stop, self.clock = on_safety_stop, clock
        self.record = {"phase_events": [], "pulse_on": None, "pulse_off": [], "safety_stop": None}
        self.seq = 0
        self.track_t = None
        self.track_over = False
        self.io_lock = threading.Lock()  # every send/expect pair; the final STOP takes it first (impl review r1, M7)
        self.io_closed = False
        self.track_off_host = None  # host time the OFF event was READ, set by the reader thread (impl review r2, B1)
        self._events = __import__("queue").Queue()
        self._reader = threading.Thread(target=self._read_phases, daemon=True)

    def _read_phases(self):
        """Reads the phase pipe independently of the handshake, so an OFF is timestamped the moment it arrives even
        while the handshake thread is waiting for an acknowledgement."""
        seen_track = False  # the reader's own view: independent of how far the handshake thread has got
        try:
            for line in self.f:
                ev = json.loads(line)
                ev["received_host"] = self.clock()
                if ev["event"] == "TRACK":
                    seen_track = True
                elif ev["event"] == "OFF" and seen_track and self.track_off_host is None:
                    self.track_off_host = ev["received_host"]
                self._events.put(ev)
        except Exception as e:  # noqa: BLE001
            self._events.put({"event": "READER_ERROR", "error": f"{type(e).__name__}: {e}"})
        finally:
            self._events.put(None)

    def close_io(self, timeout=5.0):
        """Called before the platform STOP: wait for any in-flight exchange, then forbid further relay I/O."""
        got = self.io_lock.acquire(timeout=timeout)
        self.io_closed = True
        if got:
            self.io_lock.release()
        return got

    def _safety(self, reason):
        if self.record["safety_stop"] is None:
            self.record["safety_stop"] = reason
            self.on_safety_stop(reason)

    def _send_off(self, why):
        with self.io_lock:
            if self.io_closed:
                self.record["pulse_off"].append({"why": why, "skipped": "relay I/O closed for the final STOP"})
                return
            self._send_off_locked(why)

    def _send_off_locked(self, why):
        self.seq += 1
        sent = self.clock()
        self.platform.send(f"PULSE_OFF {self.seq}")
        tag, ack = self.platform.expect_any(["PULSE_OFF_ACK"], OFF_ACK_TIMEOUT_S)
        rec = {"seq": self.seq, "why": why, "sent_host": sent, "ack": ack, "ack_host": self.clock() if tag else None}
        self.record["pulse_off"].append(rec)
        if tag is None or (ack or {}).get("seq") != self.seq or not ((ack or {}).get("ack") or {}).get("resumed_verified"):
            self._safety(f"PULSE_OFF {self.seq} not acknowledged with a verified resume")

    def run(self):
        self._reader.start()
        try:
            while True:
                ev = self._events.get()
                if ev is None:
                    break
                if ev["event"] == "READER_ERROR":
                    raise RuntimeError(ev["error"])
                self.record["phase_events"].append(ev)
                if self.condition not in self.pause_conditions:
                    continue
                if ev["event"] == "TRACK" and self.record["pulse_on"] is None:
                    self.track_t = ev["t_mono"]
                    if self.track_off_host is not None:  # TRACK already over by the time we got here
                        continue
                    budget = self.end_s - (self.clock() - self.track_t) - BUDGET_MARGIN_S
                    with self.io_lock:
                        if self.io_closed:
                            continue
                        self.seq += 1
                        sent = self.clock()
                        self.platform.send(f"PULSE_ON {self.seq} {budget:.3f}")
                        tag, ack = self.platform.expect_any(["PULSE_ACK", "PULSE_REFUSED"], ACK_TIMEOUT_S)
                        got = self.clock()
                    late = self.track_off_host is not None and (tag is None or self.track_off_host <= got)
                    rec = {"seq": self.seq, "budget_s": budget, "sent_host": sent, "ack_tag": tag, "ack": ack,
                           "ack_host": got if tag else None, "rtt_s": (got - sent) if tag else None,
                           "ack_after_track_end": late, "track_off_host": self.track_off_host}
                    self.record["pulse_on"] = rec
                    if late:
                        self._safety("PULSE_ACK arrived after TRACK had ended")
                        self._send_off("late ack")
                    elif not ack_valid(tag, ack, self.seq, budget) or rec["rtt_s"] > ACK_TIMEOUT_S:
                        self._safety(f"PULSE_ON not acknowledged correctly within {ACK_TIMEOUT_S} s: {tag} {ack}")
                        self._send_off("ack failure")
                elif ev["event"] == "OFF" and self.track_t is not None and not self.track_over:
                    self.track_over = True
                    self._send_off(ev.get("phase"))
        except Exception as e:  # noqa: BLE001
            self._safety(f"pulse relay failed: {type(e).__name__}: {e}")
        finally:
            if self.condition in self.pause_conditions and self.record["pulse_on"] is not None and not self.record["pulse_off"]:
                try:
                    self._send_off("relay finally")
                except Exception as e:  # noqa: BLE001
                    self._safety(f"final PULSE_OFF failed: {type(e).__name__}: {e}")


def platform_command2(remote, condition, platform_dir, mx3=None):
    """mx3: None (Experiment 4, unchanged) or {"slot", "trains_sha256"[, "design"]} for a TASK-043 train design
    (mx3-1 by default, or mx4-1)."""
    ver = None if mx3 is None else mx3.get("design", "mx3-1")
    extra = "" if mx3 is None else (f" --design {ver} --slot {mx3['slot']} --trains {TRAIN_DESIGNS[ver]['trains']} "
                                     f"--trains-sha256 {mx3['trains_sha256']}")
    if mx3 is not None and mx3.get("controller") is not None:  # plan 42
        extra += f" --controller {CONTROLLER_FILES[ver]} --controller-sha256 {mx3['controller']['sha256']}"
    return [*aps.SSH, aps.PI_HOST,
            f"cd ~/{remote} && exec python3 -m common_pil.armed_mx2.pi_session2 --condition {condition} "
            f"--run-dir {platform_dir} --stage-dir {FLAT_STAGE}{extra}"]


def run_live2(cmd, phase_w, holder, timeout_s=LIVE_TIMEOUT_S, grace_s=LIVE_GRACE_S):
    """Run live2; `holder['proc']` is set as soon as it starts, so a relay safety stop can SIGINT the running flight."""
    try:
        proc = subprocess.Popen(cmd, cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                pass_fds=(phase_w,))
    finally:
        os.close(phase_w)  # always: only live2 holds the write end; its exit (or a failed start) ends the relay
    holder["proc"] = proc  # only live2 holds the write end: its exit closes the pipe and ends the relay
    try:
        out, _ = proc.communicate(timeout=timeout_s)
        return proc.returncode, out, False
    except subprocess.TimeoutExpired:
        proc.send_signal(signal.SIGINT)
        try:
            out, _ = proc.communicate(timeout=grace_s)
        except subprocess.TimeoutExpired:
            proc.kill()
            out, _ = proc.communicate()
        return proc.returncode, out, True


def run_attempt(d, digest, spec, stage, row, attempt_n, root, *, armed_confirmed=False, controller=None,
                nav_guard=None, plant_floor=None):
    cfg = design2.stage_cfg(d, stage)
    mode = cfg["run_mode"]
    if mode == "armed" and not armed_confirmed:
        raise SystemExit("armed stages need --armed-confirmed-by-operator")
    live2.require_a2(spec)
    if aps.git("status", "--porcelain", "--", "common_pil"):
        raise SystemExit("uncommitted changes under common_pil/: refusing")
    commit = aps.git("rev-parse", "HEAD")
    utc = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    out = Path(root) / f"{row['slot']}-a{attempt_n}"
    out.mkdir(parents=True, exist_ok=False)
    cond = row["condition"]
    tdv = TRAIN_DESIGNS.get(d["design_version"])
    mx3 = tdv is not None  # any TASK-043 train design (mx3-1 or mx4-1)
    mx5 = d["design_version"] == "mx5-1"  # plan 48
    rt = mx5 and cond in MX5["rt_arms"]
    summary = {"kind": "mx2_stage_summary", "design_sha256": digest, "scenario_sha256": live2.A2_SHA256, "stage": stage,
               "slot": row["slot"], "block": row["block"], "condition": cond, "attempt": attempt_n, "mode": mode,
               "source_commit": commit, "gates": {}}
    if mx3:
        summary.update(kind=tdv["kind"], design_version=d["design_version"])
    if mx5:
        summary.update(kind=MX5["kind"], design_version="mx5-1", rt_runner=rt)
    if controller is not None:  # plan 42: verified by run_stage; bound into the summary, the staged files and the Pi call
        summary["controller"] = {"id": controller["id"], "sha256": controller["sha256"]}
    if nav_guard is not None:  # plan 46: verified by run_stage; live2 applies it and logs it in the flight log
        summary["nav_guard"] = dict(nav_guard)
    if plant_floor is not None:  # plan 48.18: verified by run_stage; live2 applies it and logs it in the flight log
        summary["plant_floor"] = dict(plant_floor)

    def save():
        (out / "stage_summary.json").write_text(json.dumps(summary, indent=1, sort_keys=True, default=str) + "\n")
    runner = platform = relay = None
    live_proc = {}
    pi_run = f"{aps.PI_RUNS}/{'task043' if (mx3 or mx5) else 'task042'}-{row['slot']}-a{attempt_n}-{utc}"
    platform_dir = f"{pi_run}-platform"
    try:
        skew = aps.clock_skew_s()
        summary["clock_skew_pi_minus_host_s"] = skew
        if abs(skew) > aps.MAX_CLOCK_SKEW_S:
            raise aps.StageError(f"Pi clock differs from the host by {skew:.1f} s")
        files = ((*tdv["files"], CONTROLLER_FILES[d["design_version"]], *CONTROLLER_EXTRA_FILES[d["design_version"]])
                 if controller is not None
                 else (tdv["files"] if mx3 else (MX5["files"] if mx5 else STAGE_FILES)))
        remote, hashes = rq4stage.stage_on_pi(commit, files)
        summary["gates"]["staged_tree_matches_commit"], summary["stage_hashes"] = True, hashes
        params = aps.stage_params(mode)
        summary["params_applied"] = params
        platform = LineRunner2(platform_command5(remote, cond, platform_dir, row["slot"]) if mx5 else
                               platform_command2(remote, cond, platform_dir,
                                                 {"slot": row["slot"], "trains_sha256": d["trains"]["file_sha256"],
                                                  "design": d["design_version"],
                                                  "controller": summary.get("controller")}
                                                 if mx3 else None), out / "pi_platform_console.txt")
        platform.expect("STARTED", 30)
        summary["quiet_gate"] = platform.expect("QUIET", 5400 + 180)
        summary["platform_ready"] = platform.expect("READY", 300)
        platform.start_keepalive()
        rcmd = runner_command5(remote, mode, pi_run, params, rt) if mx5 else rq4stage.runner_command(remote, mode, pi_run, params)
        if mx5:  # review r3: everything the host needs to rebuild the exact runner command
            summary.update(runner_command=rcmd[-1], runner_remote=remote, pi_run=pi_run)
        runner = LineRunner2(rcmd, out / "pi_runner_console.txt")
        summary["runner_started"] = True
        runner.expect("STARTED", 30)
        raw = runner.expect("EVIDENCE", 60)
        runner.start_keepalive()
        (out / "pi_evidence_raw.json").write_text(json.dumps(raw, indent=1, sort_keys=True) + "\n")
        evd = aps.rebuild_evidence(raw)
        report = aps.evaluate_for(mode, evd)
        ev_path, rep_path = out / "preflight_evidence_input.json", out / "preflight_report_input.json"
        ev_path.write_text(json.dumps(evd, indent=2, sort_keys=True) + "\n")
        rep_path.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
        summary["gates"]["containment_preflight_passed"] = bool(report["passed"])
        if not report["passed"]:
            raise aps.StageError("containment preflight failed")
        live = [sys.executable, "-m", "common_pil.armed_mx2.live2"]
        common = ["--mode", mode, "--preflight-evidence", str(ev_path), "--preflight-report", str(rep_path),
                  "--accept-inert-camera-trigger", *(["--nav-guard", nav_guard["version"]] if nav_guard else []),
                  *(["--plant-floor", plant_floor["version"]] if plant_floor else [])]
        chk = subprocess.run([*live, "check", *common], cwd=REPO, capture_output=True, text=True)
        (out / "live2_check.txt").write_text(chk.stdout + chk.stderr)
        token = None
        if mode == "armed":
            token = aps.token_from_armed_check(chk.returncode, chk.stdout)
            if token is None:
                raise aps.StageError("live2 check refused for a reason other than the missing token")
            chk = subprocess.run([*live, "check", *common, "--i-confirm-containment", token], cwd=REPO,
                                 capture_output=True, text=True)
            (out / "live2_check_with_token.txt").write_text(chk.stdout + chk.stderr)
        summary["gates"]["armed_live_check_passed"] = chk.returncode == 0
        if chk.returncode != 0:
            raise aps.StageError("live2 check refused")
        runner.send("MAVLINK")
        ready_mav = runner.expect("MAVLINK_READY", 40)
        (out / "pi_mavlink_streams.txt").write_text(ready_mav["streams_raw"])
        summary["gates"]["mavlink_ready"] = True
        summary["go_sent_host_monotonic"] = time.monotonic()
        platform.send("GO")
        summary["go_ack"] = platform.expect("GO_ACK", 60)
        summary["go_acked_host_monotonic"] = time.monotonic()
        r, w = os.pipe()

        summary["go_ack_rtt_s"] = summary["go_acked_host_monotonic"] - summary["go_sent_host_monotonic"]

        def safety(reason):
            summary["safety_stop"] = reason
            p = live_proc.get("proc")
            if p is not None and p.poll() is None:
                p.send_signal(signal.SIGINT)  # live2's graceful operator abort
        relay = PulseRelay(r, platform, cond, spec["reference"]["end_s"], safety,
                           pause_conditions=tdv["pause"] if mx3 else (() if mx5 else PAUSE_CONDITIONS))
        relay.start()
        extra = ["--i-confirm-containment", token] if mode == "armed" else []
        summary["armed_live_started_host_monotonic"] = time.monotonic()
        save()
        rc, text, timed_out = run_live2([*live, "run", *common, *extra, "--out-dir", str(out / "live"),
                                         "--phase-fd", str(w), "--repo-commit", commit], w, live_proc)
        (out / "live2_run.txt").write_text(text or "")
        if timed_out:
            summary["armed_live_timed_out"] = True
        else:
            summary["armed_live_exit_code"] = rc
    except BaseException as e:  # noqa: BLE001
        summary["error"] = f"{type(e).__name__}: {e}"
    finally:
        if relay is not None:
            relay.join(timeout=10)
            if relay.is_alive():
                summary["safety_stop"] = summary.get("safety_stop") or "pulse relay still running at teardown"
            if not relay.close_io():
                summary["safety_stop"] = summary.get("safety_stop") or "pulse relay held the channel at teardown"
            summary["handshake"] = relay.record
            if relay.record.get("safety_stop"):
                summary["safety_stop"] = summary.get("safety_stop") or relay.record["safety_stop"]
        pr, pres, errors = rq4stage.finish_both(runner, platform)
        if errors:
            summary["finish_errors"] = errors
        summary["pi_result"] = pr
        if platform is not None:
            (out / "platform").mkdir(exist_ok=True)
            if pres is not None:
                (out / "platform" / "platform_session.json").write_text(
                    json.dumps(pres, indent=1, sort_keys=True, default=str) + "\n")
            summary["co_runner_copied"] = rq4stage._scp(f"{aps.PI_HOST}:{platform_dir}/co_runner", out / "co_runner")
        if runner is not None:
            summary["pi_run_copied"] = rq4stage._scp(f"{aps.PI_HOST}:{pi_run}", out / "pi_run")
        save()
    return evidence2.write_attempt_result(out, spec, digest, stage, mode, row, attempt_n)


def run_stage(stage, root, *, armed_confirmed=False, allow_draft=False, log=print, version="mx2-2", controller=None,
              nav_guard=None, boot_session=None, boot_state_confirmed=False, boot_state_fn=None):
    """Window: flat stage sync, fixed clock set and verified; attempts until done or a Stop; stock settings restored.
    version: 'mx2-2' (Experiment 4, unchanged) or 'mx3-1' (TASK-043 Experiment 6: pilot3 gates and the block-ratio STOP)."""
    from common_pil import membw_matrix_runner as mmr, pi_primary_runtime as ppr
    d, digest, spec = design2.load_version(version, allow_draft=allow_draft)
    mx3 = version == "mx3-1"
    mx5 = version == "mx5-1"
    amend = None
    if stage == "IS" and not mx5:
        raise SystemExit("stage IS exists for design mx5-1 only (plan 48)")
    if mx5 and controller is not None:
        raise SystemExit("design mx5-1 has no controller amendment (plan 48)")
    if mx5 and stage == "IS":  # plan 48.6: one boot session per invocation, in design order, boot state checked first
        sessions = d["stages"]["IS"]["sessions"]
        sess = next((x for x in sessions if x["session"] == boot_session), None)
        if sess is None:
            raise SystemExit(f"stage IS needs --boot-session in {[x['session'] for x in sessions]}")
        if not boot_state_confirmed:
            raise SystemExit("stage IS needs --boot-state-confirmed-by-operator (the operator set the session's boot state)")
        from common_pil.armed_mx2 import evidence5
        got = evidence5.classify_boot_state((boot_state_fn or pi_boot_state)(), d)
        if got != sess["boot_state"]:
            raise SystemExit(f"the Pi's boot state is {got}; session {boot_session} needs {sess['boot_state']} (plan 48.6)")
    elif boot_session is not None:
        raise SystemExit("--boot-session applies to stage IS only")
    rows = design2.schedule(d, stage)
    run_rows = rows  # the rows this invocation may fill (mx5-1 IS: one boot session's blocks)
    if mx5 and stage == "IS":
        run_rows = [r for r in rows if r["block"] in sess["blocks"]]
    from common_pil.armed_mx2 import evidence3
    if version == "mx4-1" and controller != evidence3.MX4_AMENDMENT:  # plan 47: Experiment 8 runs only under mx4-1/c6
        raise SystemExit(f"design mx4-1 runs only under --controller {evidence3.MX4_AMENDMENT} (plan 47)")
    if controller is not None:  # plan 42/43: only the design's frozen amendment, never mixed within or across roots
        if evidence3.AMENDMENTS[controller]["design"] != version:
            raise SystemExit(f"--controller {controller} applies to design {evidence3.AMENDMENTS[controller]['design']} only")
        amend = evidence3.controller_amendment(name=controller)
    want = None if amend is None else {"id": amend["id"], "sha256": amend["sha256"]}
    if version == "mx4-1" and {k: (d.get("controller") or {}).get(k) for k in ("id", "sha256")} != want:
        raise SystemExit(f"the mx4-1 design names controller {d.get('controller')}, not the frozen {want}")
    guard = None
    if version in ("mx4-1", "mx5-1"):  # plan 46 (mx5-1: plan 48): only under the pinned nav guard g2
        guard = evidence3.CURRENT_NAV_GUARD[version]
        if nav_guard != guard["version"]:
            raise SystemExit(f"design {version} runs only under --nav-guard {guard['version']} (plans 46, 48)")
        from common_pil.armed_mx2 import live2 as _l2
        if _l2.nav_guard_ref() != guard:
            raise SystemExit(f"nav_guard2.py is not the pinned g2 {guard} (plan 46)")
        for s in (*{"M0": (), "M1": ("M0",), "MX": ("M0", "M1"), "IS": ("M0", "M1")}.get(stage, ()), None):
            r = Path(root) if s is None else Path(root).parent / s
            got = evidence3.nav_guard_ref(r) if r.exists() else "empty"
            if got not in (("empty", guard) if s is None else (guard,)):
                raise SystemExit(f"{r} was made with nav guard {got}, this run uses {guard}: refusing to mix")
    elif nav_guard is not None:
        raise SystemExit("--nav-guard applies to designs mx4-1 and mx5-1 only (plans 46, 48)")
    floor = None
    if version in evidence3.CURRENT_PLANT_FLOOR:  # plan 48.18: the design's pinned plant floor, never mixed
        floor = evidence3.CURRENT_PLANT_FLOOR[version]
        if d.get("plant_floor") != floor:
            raise SystemExit(f"the {version} design names plant floor {d.get('plant_floor')}, not the pinned {floor}")
        from common_pil.armed_mx2 import live2 as _l2f
        if _l2f.plant_floor_ref() != floor:
            raise SystemExit(f"plant_floor2.py is not the pinned f2 {floor} (plan 48.18)")
        for s in (*{"M0": (), "M1": ("M0",), "MX": ("M0", "M1"), "IS": ("M0", "M1", "MX")}.get(stage, ()), None):
            r = Path(root) if s is None else Path(root).parent / s
            got = evidence3.plant_floor_ref(r) if r.exists() else "empty"
            if got not in (("empty", floor) if s is None else (floor,)):
                raise SystemExit(f"{r} was made with plant floor {got}, this run uses {floor}: refusing to mix")
    if version in ("mx3-1", "mx4-1"):
        got = evidence3.controller_ref(root) if Path(root).exists() else "empty"
        if got not in ("empty", want):
            raise SystemExit(f"{root} was made with controller {got}, this run uses {want}: refusing to mix")
        for prior in {"M0": (), "M1": ("M0",), "MX": ("M0", "M1")}.get(stage, ()):
            got = evidence3.controller_ref(Path(root).parent / prior) if (Path(root).parent / prior).exists() else "empty"
            got = None if got == "empty" else got  # review r2: an empty prior compares as the plan-38 controller; its
            if got != want:                         # own pilot gate then refuses a missing stage
                raise SystemExit(f"{prior} was made with controller {got}, not {want}: refusing")
    if stage in ("M1", "MX", "IS"):  # stage order is enforced from replay-verified pilot evidence (plan §8; IS: plan 48)
        if mx3:
            from common_pil.armed_mx2 import pilot3 as pilot2
        elif version == "mx4-1":
            from common_pil.armed_mx2 import pilot4 as pilot2
        elif mx5:
            from common_pil.armed_mx2 import pilot5 as pilot2
        else:
            from common_pil.armed_mx2 import pilot2
        base = Path(root).parent
        m0 = pilot2.m0_report(base / "M0")
        if not m0["passed"]:
            raise SystemExit(f"{stage} refused: M0 has not passed ({m0})")
        if stage in ("MX", "IS"):
            m1 = pilot2.m1_report(base / "M1")
            if not m1["passed"]:
                raise SystemExit(f"MX refused: M1 has not passed ({json.dumps(m1.get('gates'), default=str)[:600]})")
        if mx5 and stage == "IS":  # plan 48.8 (review r1): the core-isolation sessions follow a complete, verified MX
            mx_rows = design2.schedule(d, "MX")
            vx = (lambda p, row, n: evidence2.verify_attempt(p, spec, digest, "MX", "armed", row, n))
            mx_by = design2.read_attempts(base / "MX", mx_rows, vx) if (base / "MX").is_dir() else {}
            if not mx_by or design2.next_action(mx_rows, mx_by, digest)[0] != "done":
                raise SystemExit("IS refused: MX is not complete (plan 48.8)")
            if evidence3.nav_guard_ref(base / "MX") != guard:
                raise SystemExit("IS refused: MX was not made under the pinned nav guard g2")
    Path(root).mkdir(parents=True, exist_ok=True)
    ppr.sync_mb_stage("mb-8")
    rc = 0
    try:
        log(f"fixed clock: {ppr.ensure_fixed_clock('mb-8')}")
        while True:
            mode = design2.stage_cfg(d, stage).get("run_mode", "armed")
            verify = (lambda p, row, n: evidence2.verify_attempt(p, spec, digest, stage, mode, row, n))
            by = design2.read_attempts(root, rows, verify)
            if mx3 and mode == "armed":  # plan 14.4: a block whose P80/P20X4 stopped-time ratio leaves 0.95-1.05 stops
                # the campaign (armed stages only: a dry run executes no pulses and records no stopped time, plan 36.4)
                from common_pil.armed_mx2 import evidence3
                ratio_stop, _ = evidence3.block_ratio_findings(rows, by)
                if ratio_stop:
                    raise design2.Stop("; ".join(ratio_stop))
            if mx5 and stage == "IS":  # plan 48.6: earlier sessions complete before this one
                earlier = [r for r in rows if r["block"] < min(x["block"] for x in run_rows)]
                if design2.next_action(earlier, by, digest)[0] != "done":
                    raise design2.Stop(f"IS session {boot_session}: an earlier session is not complete")
            act, arg = design2.next_action(run_rows, by, digest)
            if act == "done":
                log(f"ALL SLOTS FILLED for {stage}" + (f" session {boot_session}" if boot_session else ""))
                break
            row, n = arg
            mmr.wait_for_healthy_host(root, stage, row["slot"], n, d["host_timing_gate"])
            log(f"[{time.strftime('%H:%M:%S')}] START {row['slot']} attempt {n}")
            res = run_attempt(d, digest, spec, stage, row, n, root, armed_confirmed=armed_confirmed, controller=amend,
                              nav_guard=guard, plant_floor=floor)
            log(f"[{time.strftime('%H:%M:%S')}] {res['status']} {row['slot']} attempt {n} "
                f"{res['blockers'][:2] if res['blockers'] else ''}{res['stop_reasons'][:2] if res['stop_reasons'] else ''}")
            if res["status"] == "STOPPED":
                rc = 5
                break
    except design2.Stop as e:
        log(f"STOP: {e}")
        rc = 5
    finally:
        if not mmr.restore_pi_stock_settings(root, stage):
            log("STOP: the Pi's stock clock/PMU policy could not be restored and verified")
            rc = rc or 6
    return rc


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=("run",))
    ap.add_argument("--stage", required=True, choices=("F", "M0", "M1", "MX", "IS"))
    ap.add_argument("--allow-draft-design", action="store_true", help="F only: the design is frozen after F")
    ap.add_argument("--root", required=True)
    ap.add_argument("--armed-confirmed-by-operator", action="store_true")
    ap.add_argument("--design", choices=("mx2-2", "mx3-1", "mx4-1", "mx5-1"), default="mx2-2")
    ap.add_argument("--controller", choices=("c2", "c6"),
                    help="plan 42/47: the design's frozen controller amendment (c2 for mx3-1, c6 for mx4-1)")
    ap.add_argument("--nav-guard", choices=("g2",), help="plan 46: the nav guard (g2, required for mx4-1 and mx5-1)")
    ap.add_argument("--boot-session", type=int, help="plan 48.6: mx5-1 stage IS, the boot session to fill")
    ap.add_argument("--boot-state-confirmed-by-operator", action="store_true",
                    help="plan 48.6: the operator has set the session's boot state (the Pi's state is checked too)")
    a = ap.parse_args(argv)
    if a.allow_draft_design and a.stage != "F":
        ap.error("--allow-draft-design is only for the pre-freeze feasibility stage F")
    if a.design in ("mx3-1", "mx4-1", "mx5-1") and a.stage == "F":
        ap.error(f"{a.design} has no feasibility stage (A2b unchanged)")
    rc = run_stage(a.stage, a.root, armed_confirmed=a.armed_confirmed_by_operator, allow_draft=a.allow_draft_design,
                   version=a.design, controller=a.controller, nav_guard=a.nav_guard, boot_session=a.boot_session,
                   boot_state_confirmed=a.boot_state_confirmed_by_operator)
    if a.stage in ("M0", "M1"):
        if a.design == "mx3-1":
            from common_pil.armed_mx2 import pilot3 as pilot2
        elif a.design == "mx4-1":
            from common_pil.armed_mx2 import pilot4 as pilot2
        elif a.design == "mx5-1":
            from common_pil.armed_mx2 import pilot5 as pilot2
        else:
            from common_pil.armed_mx2 import pilot2
        rep = (pilot2.m0_report if a.stage == "M0" else pilot2.m1_report)(a.root)
        pilot2.write(rep, a.root)
        print(json.dumps({"pilot": a.stage, "passed": rep["passed"]}, indent=1))
        rc = rc or (0 if rep["passed"] else 8)
    if a.stage == "F":
        from common_pil.armed_mx2 import feasibility
        rep = feasibility.report(a.root)
        print(json.dumps({"feasibility_passed": rep["passed"], "failed": rep["failed"]}, indent=1))
        rc = rc or (0 if rep["passed"] else 7)
    return rc


if __name__ == "__main__":
    sys.exit(main())
