#!/usr/bin/env python3
"""Live-target entrypoint for the TASK-035 armed virtual-plant scenario (protocol section 6.2).

Two modes, one mechanism:

* ``dry-run`` (Stage 0, the default): containment preflight must pass; the scenario runs up to the
  point where it would arm, and the arm command is WITHHELD by the transport guard. No arm frame can
  leave the host in this mode, whatever the scenario driver does.
* ``armed`` (Stage 1): additionally requires the scenario file to be FROZEN (Stage 0 done), the armed
  parameter additions read back in the preflight, and ``--i-confirm-containment <token>`` where the
  token is derived from the SHA-256 of the exact preflight report (``check`` prints it). Only then may
  the guard pass an arm frame, and at most ``MAX_ARM_FRAMES`` of them.

Gates are verified BEFORE any transport object is built or opened. The preflight report is never
trusted as a file: the evidence is re-evaluated here against the build identity pinned in the repo
(Pi: the W1 profile binary SHA-256; STM32: ``armed_preflight.DEFAULT_EXPECTED``), and the report on
disk must be canonically identical to that re-evaluation. Evidence older than ``PREFLIGHT_MAX_AGE_S``
is refused.

``ArmGuardTransport`` is the single choke point every outbound byte passes through (the plant's HIL
stream and the command identity alike). It decodes each write and allows only an explicit allowlist:
plant (1,1) HIL_SENSOR/HIL_GPS/HEARTBEAT; command identity (255,190) HEARTBEAT,
SET_POSITION_TARGET_LOCAL_NED and COMMAND_LONG takeoff/land/set-mode (never with the armed base-mode
bit)/disarm (param1 exactly 0, force allowed) and arm (param1 exactly 1, param2 exactly 0, only with
an arm-permitting gate decision, bounded count). Everything else -- COMMAND_INT, SET_MODE,
MISSION_START, motor/actuator tests, MANUAL_CONTROL, forced arm, unparseable bytes, trailing partial
frames, unknown sources -- is refused and the scenario is aborted.

Target-side lifecycle (starting/stopping the PX4 MAVLink instance, applying/resetting the armed
parameter additions, final ``commander status``) stays with the operator runbook (protocol 6.3/6.4);
this entrypoint owns the host side: gates, transport, bounded scenario, raw log, manifest, and closing
the transport only after the log is on disk.

Host tests: common_pil/test_armed_live.py (FakeArmedPx4 over the in-memory transport; loopback UDP on
ephemeral ports only).
"""
import argparse
import dataclasses
import datetime
import json
import math
import os
import signal
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

from pymavlink.dialects.v20 import common as mavlink2  # noqa: E402

from common_pil import armed_manifest, armed_preflight, armed_spec, targets  # noqa: E402
from common_pil.armed_events import write_armed_log  # noqa: E402
from common_pil.armed_events import load_armed_log  # noqa: E402
from common_pil.armed_session import ArmedPlantSession  # noqa: E402
from common_pil.spec import canonical_sha256  # noqa: E402
from common_pil.transport import Transport, TransportError  # noqa: E402

LIVE_VERSION = "rq4-live-1"
MODES = ("dry-run", "armed")
PLATFORMS = ("stm32", "pi")
PREFLIGHT_MAX_AGE_S = 900.0
FUTURE_SKEW_S = 60.0
FROZEN_STATUS = "FROZEN"
MAX_ARM_FRAMES = 4  # ScenarioDriver._service_cmd sends a command at most 4 times
STM32_CDC_VID_PID = "0525:a4a7"
PI_BUILD_PROFILES = REPO / "common_pil" / "pi_build_profiles.json"
FORBIDDEN_UDP_TEST_PORTS = (14560, 14561)  # reserved for the live Pi link; never used by tests

PLANT_SOURCE = (1, 1)
PLANT_MESSAGES = frozenset({"HIL_SENSOR", "HIL_GPS", "HEARTBEAT"})
COMMAND_MESSAGES = frozenset({"HEARTBEAT", "SET_POSITION_TARGET_LOCAL_NED", "COMMAND_LONG"})
CMD_NAV_LAND, CMD_NAV_TAKEOFF, CMD_DO_SET_MODE, CMD_ARM_DISARM = 21, 22, 176, 400
FORCE_MAGIC = 21196
MODE_FLAG_SAFETY_ARMED = 128

# Only decisions minted by verify_gates() are honoured: a copy (dataclasses.replace) or a hand-built
# GateDecision is not in this registry and is refused by the guard and by run_live.
_ISSUED = {}


class GateError(RuntimeError):
    pass


@dataclasses.dataclass(frozen=True)
class GateDecision:
    mode: str
    platform: str
    arm_permitted: bool
    failures: tuple
    report_sha256: str
    preflight: dict = dataclasses.field(repr=False)
    expected_identity: dict = dataclasses.field(repr=False)
    accept_inert: tuple = ()

    @property
    def token(self):
        return confirmation_token(self.preflight) if self.preflight.get("passed") else None


def confirmation_token(report):
    return "CONTAIN-" + canonical_sha256(report)[:16]


def pinned_expectation(platform):
    """Build identity the live run is bound to. Not overridable from the command line."""
    if platform == "pi":
        lad = armed_preflight.target_ladder()
        if lad["name"] != "pi4":  # TASK-043 plan 41.70: a board's own W1H, only after its L4 freeze (else fail closed)
            return {"git_hash": armed_preflight.DEFAULT_EXPECTED["pi"]["git_hash"],
                    "binary_sha256": lad["elf"] if lad["armed_frozen"] else armed_preflight.PI_PLACEHOLDER_SHA256}
        profile = json.loads(PI_BUILD_PROFILES.read_text(encoding="utf-8"))["profiles"][armed_preflight.PI_PROFILE]
        return {"git_hash": armed_preflight.DEFAULT_EXPECTED["pi"]["git_hash"],
                "binary_sha256": profile["binary_sha256"]}
    if platform == "stm32":
        return dict(armed_preflight.DEFAULT_EXPECTED["stm32"])
    raise GateError(f"unknown platform {platform!r}")


def _parse_utc(text):
    try:
        t = datetime.datetime.fromisoformat(str(text))
    except (TypeError, ValueError):
        return None
    return t if t.tzinfo is not None else None


def l3_identity_problems():
    """The L3 dry-run identity must be backed by its committed, passed read-only ELF check (L2 attempt 2; TASK-043
    plan 41.70: on a board, that board's own pinned L2 record of its own W1H)."""
    lad = armed_preflight.target_ladder()
    if not lad["l2_record"]:
        return [f"no L2 record is pinned for target {lad['name']!r}"]
    rec = _load_json(REPO / lad["l2_record"])
    if not isinstance(rec, dict):
        return [f"L3 ELF check record missing: {lad['l2_record']}"]
    problems = []
    if rec.get("kind") != "task035_pi_elf_readonly_check" or rec.get("passed") is not True:
        problems.append("L3 ELF check record did not pass")
    if rec.get("binary_sha256") != lad["elf"]:
        problems.append("L3 ELF check record is for another binary")
    if lad["name"] != "pi4" and not armed_preflight.armed_readiness(lad["name"])["l2"]:
        problems.append("the board's L2 record is not pinned by hash in armed_targets.json")
    return problems


def verify_gates(*, mode, platform, spec, evidence, report, confirm_token=None, accept_inert=(),
                 now_utc=None, max_age_s=PREFLIGHT_MAX_AGE_S, l3_dry_run_identity=False):
    """Evaluate every gate; never raises for a failed gate, returns a decision listing ALL failures.

    ``l3_dry_run_identity`` (TASK-035 A2 ladder L3 only): bind to the L2-verified W1H ELF instead of the registry pin
    (a placeholder through L3; the same ELF from the L4 freeze candidate on). Refused in any mode but dry-run, where no
    arm frame can pass the guard."""
    failures = []
    accept_inert = tuple(sorted(set(accept_inert or ())))
    allowances = None
    if mode not in MODES:
        failures.append(f"mode must be one of {MODES}")
    if platform not in PLATFORMS:
        failures.append(f"platform must be one of {PLATFORMS}")
        expected = {}
    elif l3_dry_run_identity:
        if mode != "dry-run" or platform != "pi":
            failures.append("the L3 identity is for Pi dry-run only")
        failures.extend(l3_identity_problems())
        expected = armed_preflight.l3_expectation()
        allowances = armed_preflight.l3_allowances()
    else:
        expected = pinned_expectation(platform)
        if platform == "pi" and allowances is None:  # TASK-043 plan 41.70: a board's own allowance (pi4: None, as before)
            allowances = armed_preflight.armed_allowances()
    try:
        armed_spec.validate_armed_scenario(spec)
    except Exception as e:  # noqa: BLE001 -- any invalid spec is a failed gate
        failures.append(f"scenario invalid: {e}")
    if not isinstance(evidence, dict):
        failures.append("no preflight evidence")
        evidence = {}
    if evidence.get("platform") != platform:
        failures.append(f"evidence platform {evidence.get('platform')!r} != {platform!r}")
    fresh = armed_preflight.evaluate(evidence, expected, require_armed_params=(mode == "armed"),
                                     accept_inert=accept_inert, allowances=allowances)
    if not fresh["passed"]:
        bad = [c["id"] for c in fresh["checks"] if c["gating"] and not c["passed"]]
        failures.append(f"containment preflight did not pass on re-evaluation: {bad}")
    if not isinstance(report, dict) or canonical_sha256(report) != canonical_sha256(fresh):
        failures.append("preflight report on disk is not identical to the re-evaluation of the evidence "
                        "against the pinned build identity (stale, edited, other flags, or other build)")
    collected = _parse_utc(evidence.get("collected_at_utc"))
    now = now_utc or datetime.datetime.now(datetime.timezone.utc)
    if collected is None:
        failures.append("evidence has no timezone-aware collected_at_utc")
    else:
        age = (now - collected).total_seconds()
        if age > max_age_s or age < -FUTURE_SKEW_S:
            failures.append(f"preflight evidence age {age:.0f} s outside [-{FUTURE_SKEW_S:.0f}, {max_age_s:.0f}] s")
    if mode == "armed":
        if not isinstance(spec, dict) or spec.get("status") != FROZEN_STATUS:
            failures.append(f"armed mode needs a FROZEN scenario (status {spec.get('status') if isinstance(spec, dict) else None!r}); "
                            "run the Stage 0 dry run first")
        want = confirmation_token(fresh)
        if not fresh["passed"] or confirm_token != want:
            failures.append("--i-confirm-containment token missing or does not match this exact passed report")
    failures = tuple(failures)
    decision = GateDecision(mode=mode, platform=platform,
                            arm_permitted=(mode == "armed" and not failures and not l3_dry_run_identity),
                            failures=failures, report_sha256=canonical_sha256(fresh), preflight=fresh,
                            expected_identity=expected, accept_inert=accept_inert)
    _ISSUED[id(decision)] = decision
    return decision


def _issued(decision):
    return isinstance(decision, GateDecision) and _ISSUED.get(id(decision)) is decision


# ---------------------------------------------------------------------------------------------- guard
class ArmGuardTransport(Transport):
    """Allowlist filter on every outbound write. Refused writes raise TransportError and never reach the wire."""

    def __init__(self, inner, decision, on_block=None):
        if not _issued(decision):
            raise GateError("ArmGuardTransport needs a GateDecision from verify_gates()")
        self._inner = inner
        self._decision = decision
        self.on_block = on_block
        self.kind, self.path_class = inner.kind, inner.path_class
        self.arm_frames_sent = 0
        self.blocked = []  # (reason) per refused write

    def _arm_allowed(self):
        d = self._decision
        return (_issued(d) and d.mode == "armed" and d.arm_permitted and not d.failures
                and bool(d.preflight.get("passed")) and self.arm_frames_sent < MAX_ARM_FRAMES)

    def classify(self, data):
        """Return (allowed, reason, arm_frames_in_write). Any internal error is a refusal (fail closed)."""
        try:
            return self._classify(data)
        except Exception as e:  # noqa: BLE001
            return False, f"guard could not classify the write: {type(e).__name__}", 0

    def _classify(self, data):
        if not isinstance(data, (bytes, bytearray)) or not data:
            return False, "empty or non-bytes write", 0
        parser = mavlink2.MAVLink(None, srcSystem=0, srcComponent=0)
        parser.robust_parsing = False
        try:
            msgs = parser.parse_buffer(bytearray(data)) or []
        except Exception as e:  # noqa: BLE001 -- anything we cannot decode is refused
            return False, f"undecodable bytes: {type(e).__name__}", 0
        if not msgs or sum(len(m.get_msgbuf()) for m in msgs) != len(data):
            return False, "write is not a whole number of decodable MAVLink frames", 0
        arms = 0
        for m in msgs:
            kind = m.get_type()
            src = (m.get_srcSystem(), m.get_srcComponent())
            if src == PLANT_SOURCE:
                if kind not in PLANT_MESSAGES:
                    return False, f"{kind} from plant identity {src} not allowlisted", 0
                continue
            if src != self._command_source:
                return False, f"unknown source identity {src}", 0
            if kind not in COMMAND_MESSAGES:
                return False, f"{kind} from command identity not allowlisted", 0
            if kind != "COMMAND_LONG":
                continue
            c, p1, p2 = int(m.command), float(m.param1), float(m.param2)
            if c in (CMD_NAV_TAKEOFF, CMD_NAV_LAND):
                continue
            if c == CMD_DO_SET_MODE:
                if not math.isfinite(p1) or int(p1) & MODE_FLAG_SAFETY_ARMED:
                    return False, "DO_SET_MODE with the armed base-mode bit (or non-finite)", 0
                continue
            if c == CMD_ARM_DISARM:
                if p1 == 0.0:  # disarm, forced or not; NaN compares unequal and falls through
                    continue
                if p1 == 1.0 and p2 == 0.0:
                    arms += 1
                    continue
                if p1 == 1.0 and math.isfinite(p2) and int(p2) == FORCE_MAGIC:
                    return False, "forced arm is never allowed", 0
                return False, f"ARM_DISARM with ambiguous param1={p1} param2={p2}", 0
            return False, f"COMMAND_LONG {c} not allowlisted", 0
        if arms:
            if not self._arm_allowed() or self.arm_frames_sent + arms > MAX_ARM_FRAMES:
                why = (f"arm frame withheld: gate mode={self._decision.mode}, "
                       f"arm_permitted={self._decision.arm_permitted}, sent={self.arm_frames_sent}")
                return False, why, 0
        return True, "ok", arms

    _command_source = (255, 190)

    def set_command_source(self, system, component):
        self._command_source = (int(system), int(component))

    def open(self):
        self._inner.open()

    def close(self):
        self._inner.close()

    def read_available(self):
        return self._inner.read_available()

    def write(self, data):
        ok, reason, arms = self.classify(data)
        if not ok:
            self.blocked.append(reason)
            if self.on_block is not None:
                self.on_block(reason)
            raise TransportError(f"arm-guard refused write: {reason}")
        self._inner.write(data)
        self.arm_frames_sent += arms

    def describe(self):
        d = dict(self._inner.describe())
        d["arm_guard"] = {"version": LIVE_VERSION, "mode": self._decision.mode,
                          "arm_permitted": self._decision.arm_permitted,
                          "preflight_report_sha256": self._decision.report_sha256}
        return d


# ---------------------------------------------------------------------------------------------- run
def run_live(*, decision, spec, transport, out_dir, run_id, evidence, clock=None, sleep=None,
             operator_abort=None, provenance="measured", evidence_tier="V3", repo_commit=None,
             session_hook=None):
    """Run the scenario behind the guard. Raises GateError (before touching ``transport``) if gates failed."""
    if not _issued(decision):
        raise GateError("run_live needs a GateDecision from verify_gates()")
    if decision.failures:
        raise GateError("gates failed: " + "; ".join(decision.failures))
    if not decision.preflight.get("passed"):
        raise GateError("containment preflight not passed")
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=False)  # never overwrite a previous run
    (out / "preflight_evidence.json").write_text(json.dumps(evidence, indent=2, sort_keys=True) + "\n")
    (out / "preflight_report.json").write_text(json.dumps(decision.preflight, indent=2, sort_keys=True) + "\n")

    guard = ArmGuardTransport(transport, decision)
    cmd = spec["commands"]
    guard.set_command_source(cmd["source_system"], cmd["source_component"])
    session_box = {}

    def on_block(reason):
        s = session_box.get("s")
        if s is not None:
            s._log("operator_note", text=f"arm-guard: {reason}")
            s.request_abort(f"arm-guard: {reason}" if decision.mode == "armed"
                            else f"dry-run: arm withheld by gate ({reason})")

    guard.on_block = on_block
    guard.open()
    session = None
    error = None
    try:
        session = ArmedPlantSession(guard, spec, platform=decision.platform, clock=clock, sleep=sleep,
                                    operator_abort=operator_abort)
        session_box["s"] = session
        session._log("operator_note", text=f"{LIVE_VERSION} mode={decision.mode} "
                     f"preflight_report_sha256={decision.report_sha256}")
        if session_hook is not None:
            session_hook(session)
        session.run()
    except BaseException as e:  # noqa: BLE001 -- the log is written before re-raising
        error = e
        if session is not None:
            session._log("operator_note", text=f"run interrupted: {type(e).__name__}: {e}")
    finally:
        try:
            summary = _finish_run(decision, spec, session, guard, out, run_id, provenance, evidence_tier,
                                  repo_commit, evidence, error)
        finally:
            guard.close()  # only after the raw log and manifest are on disk (or writing them failed)
    if error is not None:
        raise error
    return summary


def _last(events, kind):
    return next((e for e in reversed(events) if e["kind"] == kind), None)


def _finish_run(decision, spec, session, guard, out, run_id, provenance, evidence_tier, repo_commit,
                evidence, error):
    summary = {"live_version": LIVE_VERSION, "run_id": run_id, "mode": decision.mode,
               "platform": decision.platform, "preflight_report_sha256": decision.report_sha256,
               "arm_frames_sent": guard.arm_frames_sent, "guard_blocked": list(guard.blocked),
               "error": None if error is None else f"{type(error).__name__}: {error}"}
    if session is None:
        summary["outcome"] = "not_started"
        (out / "run_summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n")
        return summary
    log_path = out / "events.jsonl.gz"
    write_armed_log(str(log_path), session.header(), session.events)
    end = _last(session.events, "scenario_end")
    tel = session.tel
    summary.update({"log": log_path.name, "outcome": end["outcome"] if end else "invalid",
                    "armed_at_end": bool(end["armed_at_end"]) if end else bool(tel.armed or tel.actuator_armed),
                    "phases": [e["name"] for e in session.events if e["kind"] == "phase"]})
    if decision.mode == "dry-run":
        acks = [(e["command"], e["result"]) for e in session.events if e["kind"] == "command_ack"]
        summary["stage0_observations"] = {
            "settle_gate_satisfied": "TAKEOFF_CMD" in summary["phases"],
            "takeoff_accepted": (CMD_NAV_TAKEOFF, 0) in acks,
            "arm_withheld": guard.arm_frames_sent == 0 and any("arm frame withheld" in b for b in guard.blocked),
            "vehicle_reported_armed": any(e["kind"] == "vehicle_state" and e["armed"] for e in session.events),
        }
    else:
        params = evidence.get("params") or {}
        observed = {k: armed_preflight.parse_param(params.get(k) or "", k)
                    for k in sorted({*armed_preflight.FROZEN_PARAMS, *armed_preflight.ARMED_PARAMS})}
        try:
            log = load_armed_log(str(log_path))
            m = armed_manifest.build_armed_manifest(
                run_id=run_id, log=log, spec=spec, provenance=provenance, evidence_tier=evidence_tier,
                platform=decision.platform,
                px4={"base_commit": spec["platforms"].get(decision.platform, {}).get("px4_base_commit"),
                     "pinned_identity": decision.expected_identity},
                transport=guard.describe(),
                containment={"passed": True, "preflight_sha256": decision.report_sha256,
                             "preflight_version": decision.preflight.get("preflight_version"),
                             "evidence_sha256": decision.preflight.get("evidence_sha256"),
                             "inert_allowances_applied": sorted(decision.preflight.get("inert_allowances_applied") or {}),
                             "unprovable_from_software": decision.preflight.get("unprovable_from_software")},
                params_observed=observed, repo_commit=repo_commit,
                notes=f"{LIVE_VERSION}; arm frames sent {guard.arm_frames_sent}; guard refusals {len(guard.blocked)}",
                source_artifacts=[log_path.name, "preflight_evidence.json", "preflight_report.json"],
                replay_command=f"python3 -m common_pil.armed_replay {log_path.name} --check-manifest manifest.json")
            problems = armed_manifest.validate_armed_manifest(m)
            (out / "manifest.json").write_text(armed_manifest.dumps(m))
            summary.update({"manifest": "manifest.json", "manifest_problems": problems})
        except Exception as e:  # noqa: BLE001 -- the raw log is already safe on disk
            summary["manifest_error"] = f"{type(e).__name__}: {e}"
    (out / "run_summary.json").write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n")
    return summary


def exit_code(summary):
    """0 only for the intended end state of the mode; 3 whenever the vehicle may still be armed."""
    if summary.get("armed_at_end"):
        return 3
    if summary.get("error") or summary.get("outcome") == "not_started":
        return 1
    if summary["mode"] == "dry-run":
        obs = summary.get("stage0_observations") or {}
        good = (obs.get("settle_gate_satisfied") and obs.get("takeoff_accepted") and obs.get("arm_withheld")
                and not obs.get("vehicle_reported_armed"))
        return 0 if good else 1
    return 0 if summary.get("outcome") == "completed" and not summary.get("manifest_problems") \
        and not summary.get("manifest_error") else 1


# ---------------------------------------------------------------------------------------------- live wiring
def usb_vid_pid_of_tty(dev_path, sysfs_root="/sys"):
    """VID:PID of the USB device owning a tty, via sysfs (read-only; never opens the device)."""
    name = Path(os.path.realpath(dev_path)).name
    node = Path(os.path.realpath(Path(sysfs_root) / "class" / "tty" / name / "device"))
    root = Path(os.path.realpath(sysfs_root))
    while node != node.parent and str(node).startswith(str(root)):
        vid, pid = node / "idVendor", node / "idProduct"
        if vid.is_file() and pid.is_file():
            return f"{vid.read_text().strip().lower()}:{pid.read_text().strip().lower()}"
        node = node.parent
    return None


def build_transport(platform, spec, args, sysfs_root="/sys"):
    """Construct (never open) the live transport. Called only after gates pass."""
    from common_pil.transport import SerialTransport, UdpTransport
    if platform == "pi":
        p = spec["platforms"]["pi"]
        return UdpTransport(args.pi_host, p["target_port"], "direct_lan", args.local_host, p["host_port"])
    if platform == "stm32":
        if not args.serial_device:
            raise GateError("--serial-device is required for stm32")
        got = usb_vid_pid_of_tty(args.serial_device, sysfs_root)
        if got != STM32_CDC_VID_PID:
            raise GateError(f"{args.serial_device} is owned by USB {got}, not the STM32 CDC-ACM {STM32_CDC_VID_PID}")
        return SerialTransport(args.serial_device, args.baud)
    raise GateError(f"unknown platform {platform!r}")


def _load_json(path):
    try:
        return json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, ValueError, TypeError):
        return None


def _decide(args, now_utc=None):
    spec = armed_spec.load_armed_scenario()  # always the repo's canonical file: no alternative scenario path
    return spec, verify_gates(
        mode=args.mode, platform=args.platform, spec=spec, evidence=_load_json(args.preflight_evidence),
        report=_load_json(args.preflight_report), confirm_token=getattr(args, "i_confirm_containment", None),
        accept_inert=("camera_trigger",) if args.accept_inert_camera_trigger else (), now_utc=now_utc)


def main(argv=None, transport_factory=build_transport, now_utc=None):
    from common_pil import armed_preflight as _ap
    _ap.require_armed_target()  # TASK-043: armed runs on the Pi only until ported
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=("check", "run"),
                    help="check: verify gates and print the confirmation token, open nothing; run: gates, then run")
    ap.add_argument("--platform", required=True, choices=PLATFORMS)
    ap.add_argument("--mode", default="dry-run", choices=MODES)
    ap.add_argument("--preflight-evidence", required=True)
    ap.add_argument("--preflight-report", required=True)
    ap.add_argument("--accept-inert-camera-trigger", action="store_true")
    ap.add_argument("--i-confirm-containment", metavar="TOKEN",
                    help="armed mode only: the token `check` prints for this exact passed preflight report")
    ap.add_argument("--out-dir")
    ap.add_argument("--repo-commit")
    ap.add_argument("--pi-host", default=targets.CURRENT["target_ip"])  # pi4: 192.168.50.2
    ap.add_argument("--local-host", default=targets.CURRENT["host_ip"])  # pi4: 192.168.50.1
    ap.add_argument("--serial-device")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args(argv)

    spec, decision = _decide(args, now_utc)
    report = {"live_version": LIVE_VERSION, "mode": decision.mode, "platform": decision.platform,
              "gates_passed": not decision.failures, "arm_permitted": decision.arm_permitted,
              "failures": list(decision.failures), "preflight_report_sha256": decision.report_sha256,
              "confirmation_token": decision.token if decision.preflight.get("passed") else None}
    print(json.dumps(report, indent=2, sort_keys=True))
    if decision.failures:
        return 2
    if args.action == "check":
        return 0

    stop = {}

    def _sigint(_sig, _frm):
        stop["reason"] = "operator SIGINT"

    previous = signal.signal(signal.SIGINT, _sigint)
    try:
        transport = transport_factory(decision.platform, spec, args)
        run_id = f"{decision.platform}-{decision.mode}-" + datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        out_dir = args.out_dir or str(REPO / "evidence" / "runs" / "task035" / run_id)
        summary = run_live(decision=decision, spec=spec, transport=transport, out_dir=out_dir, run_id=run_id,
                           evidence=_load_json(args.preflight_evidence), operator_abort=lambda: stop.get("reason"),
                           repo_commit=args.repo_commit)
    finally:
        signal.signal(signal.SIGINT, previous)
    print(json.dumps(summary, indent=2, sort_keys=True))
    code = exit_code(summary)
    if summary.get("armed_at_end"):
        print("WARNING: the vehicle may still be ARMED: disarm on the target console before anything else.",
              file=sys.stderr)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
