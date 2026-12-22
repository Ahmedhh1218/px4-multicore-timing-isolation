"""TASK-042 entry point: fly scenario A2 through the REVIEWED TASK-035 gates and run path (plan section 4).

It never goes through `armed_live._decide`/`main` (which load A1). It loads exactly the Experiment 4 scenario file (`armed_scenario_r3.json`, A2b), refuses it
unless its canonical SHA-256 is the frozen A2 hash, and then calls the pinned, unmodified `armed_live.verify_gates`
(arm guard, containment preflight, FROZEN-status check) and `armed_live.run_live` with that spec.

Phase observer (plan §5, review r2 B3): `run_live(session_hook=...)` is called once, before the session runs; the hook
only starts a daemon thread that READS `session.driver.phase` every 20 ms and never calls or wraps any session method.
Transitions are written as JSON lines to a dedicated file descriptor (`--phase-fd`, owned by stage2), never to stdout:
  {"event": "TRACK", "t_mono": ...}             entering TRACK (host CLOCK_MONOTONIC, the clock stage2 also reads)
  {"event": "OFF", "phase": "LAND", "t_mono": ...}  leaving TRACK (any other phase), or {"event": "OFF", "phase": "FINALLY"}
The OFF line is also written from this program's `finally`, so stage2 always learns that pulsing must end.

    python3 -m common_pil.armed_mx2.live2 check|run --mode dry-run|armed --preflight-evidence F --preflight-report F \\
        [--i-confirm-containment TOKEN] --out-dir DIR --phase-fd N [--repo-commit SHA]
"""
import argparse
import datetime
import json
import os
import signal
import sys
import threading
import time
from pathlib import Path

from common_pil import armed_live, armed_spec, targets

HERE = Path(__file__).resolve().parent
A2_PATH = HERE.parent / "armed_scenario_r3.json"  # A2b (A2 = r2 failed feasibility F; evidence/task042/F_A2)
A2_SHA256 = "c5e83f129174fc9cba7fd89fbb7172b6afe1d4590cd6075c8819516030d466e1"
A2_ID = "A2b-armed-virtual-takeoff-step-circle-land-v2"
POLL_S = 0.02


class ScenarioMismatch(RuntimeError):
    pass


def load_a2(path=A2_PATH, expected_sha256=A2_SHA256):
    """The frozen A2 scenario object, or ScenarioMismatch. There is no default to A1 anywhere in this package."""
    spec = armed_spec.load_armed_scenario(path)
    sha = armed_spec.armed_scenario_sha256(spec)
    if sha != expected_sha256 or spec["scenario"]["id"] != A2_ID:
        raise ScenarioMismatch(f"scenario {spec['scenario'].get('id')!r} sha {sha} is not the frozen A2 ({A2_SHA256})")
    return spec


def require_a2(spec):
    """Guard for every A2 wrapper: refuse a missing spec or any spec that is not the frozen A2."""
    if spec is None:
        raise ScenarioMismatch("an A2 wrapper was called without a scenario (no A1 fallback exists)")
    if armed_spec.armed_scenario_sha256(spec) != A2_SHA256:
        raise ScenarioMismatch("the scenario passed is not the frozen A2")
    return spec


class PhaseObserver(threading.Thread):
    """Read-only poller of session.driver.phase; writes TRACK/OFF transitions as JSON lines to `out`."""

    def __init__(self, session, out, clock=time.monotonic, poll_s=POLL_S, on_failure=None):
        super().__init__(daemon=True)
        self.session, self.out, self.clock, self.poll_s = session, out, clock, poll_s
        self.on_failure = on_failure
        self.halt = threading.Event()
        self.in_track = False
        self.events = []
        self.failure = None

    def _emit(self, obj):
        """Never blocks (review r7, M2): `out` is a non-blocking fd writer; a full or closed pipe is recorded as an
        observer failure and reported once through on_failure (live2 aborts the flight; stage2 and the Pi deadline
        end pulsing independently)."""
        self.events.append(obj)
        try:
            self.out.write(json.dumps(obj, sort_keys=True) + "\n")
            self.out.flush()
        except (BlockingIOError, BrokenPipeError, OSError, ValueError) as e:
            if self.failure is None:
                self.failure = f"{type(e).__name__}: {e}"
                if self.on_failure is not None:
                    self.on_failure(self.failure)

    def run(self):
        while not self.halt.is_set():
            driver = getattr(self.session, "driver", None)
            phase = getattr(driver, "phase", None) if driver is not None else None
            if phase == "TRACK" and not self.in_track:
                self.in_track = True
                self._emit({"event": "TRACK", "t_mono": self.clock()})
            elif phase != "TRACK" and self.in_track:
                self.in_track = False
                self._emit({"event": "OFF", "phase": phase, "t_mono": self.clock()})
            self.halt.wait(self.poll_s)

    def close(self):
        self.halt.set()
        self.join(timeout=2)
        if self.is_alive() and self.failure is None:
            self.failure = "observer thread did not stop"
        self._emit({"event": "OFF", "phase": "FINALLY", "t_mono": self.clock()})


def nav_guard_ref():
    """Plan 46: {version, sha256} of the g2 guard module as it runs."""
    import hashlib
    from common_pil.armed_mx2 import nav_guard2
    return {"version": nav_guard2.VERSION,
            "sha256": hashlib.sha256(Path(nav_guard2.__file__).read_bytes()).hexdigest()}


def plant_floor_ref():
    """Plan 48.18: {version, sha256} of the plant floor f2 module as it runs."""
    import hashlib
    from common_pil.armed_mx2 import plant_floor2
    return {"version": plant_floor2.VERSION,
            "sha256": hashlib.sha256(Path(plant_floor2.__file__).read_bytes()).hexdigest()}


def decide(args, spec, now_utc=None):
    require_a2(spec)
    return armed_live.verify_gates(
        mode=args.mode, platform="pi", spec=spec, evidence=_load_json(args.preflight_evidence),
        report=_load_json(args.preflight_report), confirm_token=getattr(args, "i_confirm_containment", None),
        accept_inert=("camera_trigger",) if args.accept_inert_camera_trigger else (), now_utc=now_utc)


def _load_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return None


def main(argv=None, transport_factory=armed_live.build_transport, now_utc=None, spec_loader=load_a2):
    from common_pil import armed_preflight as _ap
    _ap.require_armed_target()  # TASK-043: armed runs on the Pi only until ported
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=("check", "run"))
    ap.add_argument("--mode", default="dry-run", choices=armed_live.MODES)
    ap.add_argument("--preflight-evidence", required=True)
    ap.add_argument("--preflight-report", required=True)
    ap.add_argument("--accept-inert-camera-trigger", action="store_true")
    ap.add_argument("--i-confirm-containment", metavar="TOKEN")
    ap.add_argument("--out-dir")
    ap.add_argument("--phase-fd", type=int, help="file descriptor for phase events (run only)")
    ap.add_argument("--repo-commit")
    ap.add_argument("--pi-host", default=targets.CURRENT["target_ip"])  # pi4: 192.168.50.2
    ap.add_argument("--local-host", default=targets.CURRENT["host_ip"])  # pi4: 192.168.50.1
    ap.add_argument("--nav-guard", choices=("g2",),
                    help="plan 46: navigation-state guard g2 for the commanded LAND (default: rq4-live-1 unchanged)")
    ap.add_argument("--plant-floor", choices=("f2",),
                    help="plan 48.18: virtual-plant ground floor f2 (default: the TASK-027 plant unchanged)")
    args = ap.parse_args(argv)
    args.platform, args.serial_device, args.baud = "pi", None, 115200
    spec = spec_loader()
    decision = decide(args, spec, now_utc)
    report = {"live_version": armed_live.LIVE_VERSION, "entry": "armed_mx2.live2", "scenario_id": spec["scenario"]["id"],
              "scenario_sha256": A2_SHA256, "mode": decision.mode, "platform": decision.platform,
              "gates_passed": not decision.failures, "arm_permitted": decision.arm_permitted,
              "failures": list(decision.failures), "preflight_report_sha256": decision.report_sha256,
              "confirmation_token": decision.token if decision.preflight.get("passed") else None}
    if args.nav_guard:  # plan 46: named only when used, so rq4-live-1 reports are byte-identical in content
        report["nav_guard"] = nav_guard_ref()
    if args.plant_floor:  # plan 48.18: named only when used
        report["plant_floor"] = plant_floor_ref()
    print(json.dumps(report, indent=2, sort_keys=True))
    if decision.failures:
        return 2
    if args.action == "check":
        return 0
    if args.phase_fd is None or not args.out_dir:
        print("run needs --phase-fd and --out-dir", file=sys.stderr)
        return 2
    os.set_blocking(args.phase_fd, False)
    phase_out = os.fdopen(args.phase_fd, "w", buffering=1)
    stop, observers = {}, []

    def _sigint(_sig, _frm):
        stop["reason"] = "operator SIGINT"

    def observer_failed(reason):
        stop["reason"] = f"phase observer failed: {reason}"  # run_live's operator_abort ends the flight gracefully

    def hook(session):
        if args.nav_guard:  # plan 46: before the first tick; logged into the raw event stream
            from common_pil.armed_mx2 import nav_guard2
            nav_guard2.adopt(session.driver)
            ref = nav_guard_ref()
            session._log("operator_note", text=f"{nav_guard2.NOTE}; sha256={ref['sha256']}")
        if args.plant_floor:  # plan 48.18: before the first tick; logged into the raw event stream
            from common_pil.armed_mx2 import plant_floor2
            plant_floor2.adopt(session)
            ref = plant_floor_ref()
            session._log("operator_note", text=f"{plant_floor2.NOTE}; sha256={ref['sha256']}")
        obs = PhaseObserver(session, phase_out, on_failure=observer_failed)
        observers.append(obs)
        obs.start()

    previous = signal.signal(signal.SIGINT, _sigint)
    try:
        transport = transport_factory("pi", spec, args)
        run_id = "pi-" + decision.mode + "-" + datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        summary = armed_live.run_live(decision=decision, spec=spec, transport=transport, out_dir=args.out_dir,
                                      run_id=run_id, evidence=_load_json(args.preflight_evidence),
                                      operator_abort=lambda: stop.get("reason"), repo_commit=args.repo_commit,
                                      session_hook=hook)
    finally:
        signal.signal(signal.SIGINT, previous)
        for obs in observers:
            obs.close()
        try:
            if not observers:
                phase_out.write(json.dumps({"event": "OFF", "phase": "FINALLY", "t_mono": time.monotonic()}) + "\n")
            phase_out.close()
        except OSError:
            pass
    if args.nav_guard:
        summary["nav_guard"] = nav_guard_ref()
    if args.plant_floor:
        summary["plant_floor"] = plant_floor_ref()
    summary["phase_events"] = observers[0].events if observers else []
    summary["phase_observer_failure"] = observers[0].failure if observers else "observer never started"
    print(json.dumps(summary, indent=2, sort_keys=True, default=str))
    code = armed_live.exit_code(summary)
    if summary.get("armed_at_end"):
        print("WARNING: the vehicle may still be ARMED: disarm on the target console before anything else.", file=sys.stderr)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
