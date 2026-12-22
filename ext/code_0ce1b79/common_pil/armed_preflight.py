"""Runtime containment preflight for armed virtual-plant runs (TASK-035).

Question answered before any arm command: *can any physical actuator output
be driven by the running build?* The evaluator is a pure function over
collected command output, so it is unit-testable with fake outputs and fails
closed: a check passes only when the collected text positively proves the
statement; a missing, unconfirmed or unparseable output is a failure.

What this can and cannot prove (see docs/TASK-035_ARMED_VIRTUAL_PLANT_PROTOCOL.md,
"Containment"): it proves what the *running firmware* exposes (identity of the
build, no physical output driver commands, the simulated output backend present,
SYS_HITL=1, Disarmed). It cannot prove the physical wiring of the board; that
rests on the source-level pin-map argument and one operator confirmation.
"""
import argparse
import datetime
import json
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

from common_pil.spec import canonical_sha256  # noqa: E402

PREFLIGHT_VERSION = "rq4-preflight-3"

# Physical output / actuator-adjacent commands that must not exist in a HITL image.
# pwm_out and dshot are the stock PX4 output drivers started by rcS when SYS_HITL is 0;
# px4io drives the IO co-processor; pca9685_pwm_out and linux_pwm_out are the Linux board
# PWM drivers; tone_alarm and camera_trigger can drive timer/GPIO pins.
FORBIDDEN_DRIVERS = ("pwm_out", "dshot", "px4io", "pca9685_pwm_out", "linux_pwm_out", "tone_alarm",
                     "camera_trigger")
ARMED_PARAMS = {"THR_MDL_FAC": 1.0, "COM_OBL_RC_ACT": 4.0}
FROZEN_PARAMS = {"SYS_HITL": 1.0, "SYS_AUTOSTART": 1001.0, "EKF2_MULTI_IMU": 1.0, "EKF2_PREDICT_US": 40000.0,
                 "IMU_GYRO_RATEMAX": 800.0, "SENS_IMU_MODE": 0.0}
# Identity pinned from the last recorded flash/build evidence; the operator must re-confirm it against the
# newest flash record before a live run (evidence/TASK-028_STM32_CORRECTED_BUILD_FLASH.json, TASK-034 records).
DEFAULT_EXPECTED = {
    "stm32": {"git_hash": "d6f12ad1c4f70ad3230afd7d86e971421e02fef4", "build_datetime": "Sep 19 2026 22:48:16",
              "build_variant": "baseline"},
    "pi": {"git_hash": "d6f12ad1c4f70ad3230afd7d86e971421e02fef4", "binary_sha256": None},
}
NSH_NOT_FOUND = "{name}: command not found"

# Exact W1 Pi ELF identity (common_pil/pi_build_profiles.json "W1", evidence/TASK-028_PI_STORAGE_ISOLATION.json).
# Historical: the A1 attempts ran it. Since amendment A2 no TASK-035 path accepts it.
PI_W1_BINARY_SHA256 = "a4148dbcdcd15962b978b39aed45a7ec20aac1f3f2826e05064b0e309dbedc0c"

# TASK-035 amendment A2: the ONE place the armed stages name their Pi build. Every TASK-035 identity check (the Pi
# runner's ELF check, armed_live's pinned expectation, this preflight) reads this registry profile. W1H = W1 plus
# patch 0012 (POSIX HRT callout-queue fix). Its registry SHA-256 is the Pi-native W1H ELF of ladder L1-L2 (set at the
# A2 freeze; before it the value was an all-zero placeholder that failed every real binary closed).
PI_PROFILE = "W1H"
PI_BUILD_PROFILES = Path(__file__).with_name("pi_build_profiles.json")
PI_PLACEHOLDER_SHA256 = "0" * 64


def pi_profile(name=PI_PROFILE):
    return json.loads(PI_BUILD_PROFILES.read_text(encoding="utf-8"))["profiles"][name]


PI_BINARY_SHA256 = pi_profile()["binary_sha256"]
# The camera_trigger inert allowance needs its OWN proof per ELF: a committed read-only binary check of that exact
# ELF (as evidence/task035/pi_w1_binary_check_2026-09-24.json did for W1). Set this only from such a record; the
# test suite refuses a non-placeholder value without one.
PI_CAMERA_TRIGGER_INERT_ELF_SHA256 = "5ee0e11a4df267aa6d87709e99f63fbaaed2089afdc664ca9b67577af5f0fcf1"   # the W1H ELF (A2 freeze)
PI_CAMERA_TRIGGER_INERT_ELF_CHECK = "evidence/task035/a2_l1l2_attempt2_2026-09-28/task035-w1h-a2-elfcheck.json"

# TASK-035 A2 ladder L3 ONLY (the Disarmed dry-run soak on the Pi, before the L4 freeze inserts this ELF into the pins
# above). The W1H ELF built and verified in L1-L2 attempt 2 and its read-only ELF check. Accepted solely by DRY-RUN
# gates (armed_live.verify_gates(l3_dry_run_identity=True) refuses any other mode, and a dry-run decision never lets
# an arm frame through the guard). The registry, PI_BINARY_SHA256 and the armed allowance above were placeholders
# through L3; the L4 candidate sets them to this same ELF, and they are usable only after the A2 re-freeze.
L3_W1H_ELF_SHA256 = "5ee0e11a4df267aa6d87709e99f63fbaaed2089afdc664ca9b67577af5f0fcf1"
L3_W1H_ELF_CHECK = "evidence/task035/a2_l1l2_attempt2_2026-09-28/task035-w1h-a2-elfcheck.json"


def l3_expectation():
    return {"git_hash": DEFAULT_EXPECTED["pi"]["git_hash"], "binary_sha256": target_ladder()["elf"]}

# Evidence-pinned, OPT-IN exceptions to the forbidden-driver rule. An allowance is never applied by default:
# the caller must name it in ``accept_inert`` (CLI: --accept-inert-camera-trigger) and every condition below
# must be proven by the collected evidence, otherwise the forbidden-driver check fails exactly as before.
# It is tied to one exact binary SHA-256; any other build (including a rebuild of the same source) fails closed.
# See docs/TASK-035_ARMED_VIRTUAL_PLANT_PROTOCOL.md section 2.2 for the full argument and its evidence class.
INERT_ALLOWANCES = {
    "camera_trigger": {
        "platform": "pi",
        "binary_sha256": PI_CAMERA_TRIGGER_INERT_ELF_SHA256,
        "binary_check_record": PI_CAMERA_TRIGGER_INERT_ELF_CHECK,
        "source_commit": "d6f12ad1c4f70ad3230afd7d86e971421e02fef4",
        "evidence_class": ("source-and-config inference plus a read-only inspection of this exact ELF: "
                           "boards/scumaker/pilotpi/default.px4board sets CONFIG_DRIVERS_CAMERA_TRIGGER=y and the W1 "
                           "overlay (SHA-256 2151940120a8e2a7...) does not unset it; the committed pi_elf_check record "
                           "(binary_check_record, ladder L2) finds only the base CameraInterface class, none of the "
                           "GPIO/PWM/Seagull interface classes, no forbidden output entry points, pwm_out_sim present "
                           "and W1's boardconfig"),
        "basis": [
            "camera_trigger.cpp:278-292: GPIO / GENERIC_PWM / SEAGULL_MAP2_PWM interface construction is compiled "
            "only #ifdef __PX4_NUTTX; on POSIX only the no-I/O MAVLink CameraInterface can be constructed",
            "interfaces/src/gpio.cpp, pwm.cpp, seagull_map2.cpp and their headers are wholly #ifdef __PX4_NUTTX",
            "interfaces/src/camera_interface.h: base-class trigger/power/keep-alive methods are empty",
            "W1 patches 0008/0010/0011 touch only mavlink_receiver, EKF2/EKF2Selector and VehicleIMU; W1H patch 0012 "
            "touches only platforms/posix/src/px4/common/drv_hrt.cpp",
            "rcS (init.d and init.d-posix) starts camera_trigger only if TRIG_MODE > 0 (default 0)",
        ],
        "runtime_conditions": "TRIG_MODE reads back 0 and `camera_trigger status` answers 'not running' (rc 1)",
    },
}


def l3_allowances():
    """INERT_ALLOWANCES with camera_trigger proven for the L3 ELF by its committed read-only check (L2 attempt 2)."""
    import copy
    a = copy.deepcopy(INERT_ALLOWANCES)
    lad = target_ladder()  # TASK-043 plan 41.70: the current target's L2-verified W1H (pi4: the constants above)
    a["camera_trigger"]["binary_sha256"] = lad["elf"]
    a["camera_trigger"]["binary_check_record"] = lad["l2_record"]
    return a


def armed_allowances():
    """TASK-043 plan 41.70: the inert allowances an ARMED-path gate applies on the current target. pi4: None (the
    caller's default, INERT_ALLOWANCES, exactly as before). A board: camera_trigger bound to that board's own W1H ELF and
    L2 record once its L4 freeze is proven, else to the all-zero placeholder (fails closed, as the Pi's did before its
    A2 freeze)."""
    lad = target_ladder()
    if lad["name"] == "pi4":
        return None
    import copy
    a = copy.deepcopy(INERT_ALLOWANCES)
    a["camera_trigger"]["binary_sha256"] = lad["elf"] if lad["armed_frozen"] else PI_PLACEHOLDER_SHA256
    a["camera_trigger"]["binary_check_record"] = lad["l2_record"]
    return a


def _check(cid, passed, evidence, basis, gating=True):
    return {"id": cid, "passed": bool(passed), "gating": gating, "evidence": evidence[:300], "basis": basis}


def parse_param(text, name):
    """Value of `name` in `param show`/`param status` output, or None. Accepts 'NAME [a,b] : 1' and 'NAME: curr value: 1'."""
    for line in text.splitlines():
        m = re.search(rf"(?<![A-Z0-9_]){re.escape(name)}(?![A-Z0-9_])[^:\n]*:\s*(?:curr value:\s*)?(-?\d+(?:\.\d+)?(?:[eE][-+]?\d+)?)", line)
        if m:
            return float(m.group(1))
    return None


def _need(evidence, key):
    v = evidence.get(key)
    return v if isinstance(v, str) and v.strip() else None


def _inert_allowance_ok(name, evidence, exp, allowances=None):
    """(ok, reason) for one opt-in allowance; every condition must be positively proven by the evidence."""
    a = (INERT_ALLOWANCES if allowances is None else allowances).get(name)
    if a is None:
        return False, f"no allowance named {name!r}"
    if evidence.get("platform") != a["platform"]:
        return False, f"allowance is for platform {a['platform']!r} only"
    got = evidence.get("binary_sha256")
    if not (got == a["binary_sha256"] == exp.get("binary_sha256")):
        return False, "binary SHA-256 is not the exact pinned build the allowance was proven for"
    params = evidence.get("params") if isinstance(evidence.get("params"), dict) else {}
    trig = parse_param(params.get("TRIG_MODE") or "", "TRIG_MODE")
    if trig != 0.0:
        return False, f"TRIG_MODE={trig} (must read back 0)"
    probe = (evidence.get("inert_probes") or {}).get(name)
    if not (isinstance(probe, dict) and probe.get("rc") == 1 and isinstance(probe.get("text"), str)
            and "not running" in probe["text"]):
        return False, f"`{name} status` did not prove the module is not running"
    return True, "exact pinned binary, TRIG_MODE=0, module not running"


def evaluate(evidence, expected=None, require_armed_params=False, accept_inert=(), allowances=None):
    """Evaluate collected evidence. Returns the result dict; ``result['passed']`` is the go/no-go.

    evidence keys: platform ('stm32'|'pi'), ver_all, pwm_out_sim_status, commander_status, mavlink_status,
    params {name: text of `param show name`}, probes {driver: text of `<driver> status`} (stm32),
    alias_modules [names], binary_sha256 and inert_probes {module: {rc, text}} (pi),
    unconfirmed [commands whose prompt was not confirmed].
    ``accept_inert``: names from INERT_ALLOWANCES the operator explicitly opts into (default: none).
    """
    platform = evidence.get("platform")
    exp = {**DEFAULT_EXPECTED.get(platform, {}), **(expected or {})}
    accept_inert = tuple(sorted(set(accept_inert or ())))
    checks = []
    applied = []
    if accept_inert:
        table = INERT_ALLOWANCES if allowances is None else allowances
        unknown = [n for n in accept_inert if n not in table or table[n]["platform"] != platform]
        checks.append(_check("inert_allowances_applicable", not unknown, f"requested {list(accept_inert)}; "
                             f"unknown or wrong platform: {unknown}",
                             "every requested allowance exists in INERT_ALLOWANCES for this platform"))
    unconfirmed = evidence.get("unconfirmed") or []
    checks.append(_check("all_commands_completed", not unconfirmed, f"unconfirmed: {unconfirmed}",
                         "every console command returned to its prompt within its deadline"))
    if platform not in ("stm32", "pi"):
        checks.append(_check("platform_known", False, repr(platform), "platform must be 'stm32' or 'pi'"))
        return _finish(evidence, checks)

    ver = _need(evidence, "ver_all")
    ident_ok = ver is not None and bool(exp.get("git_hash")) and exp["git_hash"] in ver
    if platform == "stm32":
        ident_ok = ident_ok and bool(exp.get("build_datetime")) and exp["build_datetime"] in (ver or "")
        ident_ok = ident_ok and (not exp.get("build_variant") or exp["build_variant"] in (ver or "").lower())
    else:
        want = exp.get("binary_sha256")
        ident_ok = ident_ok and bool(want) and evidence.get("binary_sha256") == want
    checks.append(_check("build_identity", ident_ok, (ver or "no `ver all` output").replace("\n", " | ")[:200],
                         f"`ver all` (and binary SHA-256 on the Pi) must match the pinned build identity {sorted(exp)}"))

    sim = _need(evidence, "pwm_out_sim_status") or ""
    funcs = all(re.search(rf"func:\s*{n}\b", sim) for n in range(101, 105))
    checks.append(_check("simulated_actuator_backend_present", "Param prefix: HIL_ACT" in sim and funcs,
                         sim.replace("\n", " | ")[:200],
                         "`pwm_out_sim status` shows HIL_ACT with motor functions 101..104 (run_armed_hil_bench.py gate)"))

    if platform == "stm32":
        probes = evidence.get("probes") or {}
        bad = [d for d in FORBIDDEN_DRIVERS
               if NSH_NOT_FOUND.format(name=d) not in (probes.get(d) or "")]
        checks.append(_check("no_physical_output_driver_commands", not bad,
                             f"drivers not proven absent: {bad}" if bad else f"all {len(FORBIDDEN_DRIVERS)} absent",
                             "each forbidden driver command answers exactly '<name>: command not found' (NSH)"))
    else:
        aliases = evidence.get("alias_modules") or []
        proves_list = "pwm_out_sim" in aliases and "commander" in aliases
        present = [d for d in FORBIDDEN_DRIVERS if d in aliases]
        notes = []
        for d in list(present):
            if d in accept_inert:
                ok, why = _inert_allowance_ok(d, evidence, exp, allowances)
                notes.append(f"{d}: {'allowance applied' if ok else 'allowance NOT satisfied'} ({why})")
                if ok:
                    present.remove(d)
                    applied.append(d)
        checks.append(_check("no_physical_output_driver_commands", proves_list and not present,
                             f"present: {present}; list usable: {proves_list}; allowances: {notes or 'none'}",
                             "module list of the exact build (px4-alias.sh) contains pwm_out_sim and commander "
                             "(proves the list was read) and none of the forbidden drivers, except an explicitly "
                             "requested INERT_ALLOWANCES entry whose every condition the evidence proves"))

    params_ev = evidence.get("params") if isinstance(evidence.get("params"), dict) else {}
    hitl = parse_param(params_ev.get("SYS_HITL") or "", "SYS_HITL")
    checks.append(_check("sys_hitl_is_1", hitl == 1.0, f"SYS_HITL={hitl}",
                         "rcS starts pwm_out_sim instead of dshot/pwm_out only when SYS_HITL > 0 (ROMFS rcS:466-479)"))

    cs = _need(evidence, "commander_status") or ""
    checks.append(_check("vehicle_disarmed_no_failsafe", "Disarmed" in cs and "in failsafe: no" in cs,
                         cs.replace("\n", " | ")[:200], "`commander status` reports Disarmed and no failsafe"))
    ms = evidence.get("mavlink_status")
    checks.append(_check("no_preexisting_mavlink_instance", isinstance(ms, str) and "instance #" not in ms,
                         (ms or "no output")[:120], "no MAVLink instance before the lifecycle starts one"))

    if require_armed_params:
        params = params_ev
        got = {k: parse_param(params.get(k) or "", k) for k in ARMED_PARAMS}
        checks.append(_check("armed_param_additions_applied", got == ARMED_PARAMS, f"observed {got}",
                             "THR_MDL_FAC=1 and COM_OBL_RC_ACT=4 read back after `param set`"))
        frozen = {k: parse_param(params.get(k) or "", k) for k in FROZEN_PARAMS}
        checks.append(_check("frozen_params_read_back", frozen == FROZEN_PARAMS, f"observed {frozen}",
                             "the W1 frozen parameters read back unchanged"))
    return _finish(evidence, checks, applied, allowances)


def _finish(evidence, checks, applied=(), allowances=None):
    return {"preflight_version": PREFLIGHT_VERSION, "platform": evidence.get("platform"),
            "passed": all(c["passed"] for c in checks if c["gating"]), "checks": checks,
            "evidence_sha256": canonical_sha256(evidence),
            "inert_allowances_applied": {n: (INERT_ALLOWANCES if allowances is None else allowances)[n] for n in applied},
            "unprovable_from_software": [
                "physical wiring of any header pin (STM32) or attached HAT (Pi)",
                "that the flashed image is the built one beyond the reported git hash / build date / binary hash"]}


# ---------------------------------------------------------------- collectors (used live only)
def utc_now_iso():
    return datetime.datetime.now(datetime.timezone.utc).isoformat(timespec="seconds")


def collect_stm32(dispatch, deadline_s=3.0, now_utc=utc_now_iso):
    """Collect evidence through the USART1 NSH console. ``dispatch(cmd, deadline)`` returns (text, elapsed, confirmed)."""
    ev = {"platform": "stm32", "probes": {}, "params": {}, "unconfirmed": [], "collected_at_utc": now_utc()}

    def run(cmd, deadline=deadline_s):
        text, _elapsed, confirmed = dispatch(cmd, deadline)
        if not confirmed:
            ev["unconfirmed"].append(cmd)
        return text

    ev["ver_all"] = run("ver all")
    ev["pwm_out_sim_status"] = run("pwm_out_sim status")
    for d in FORBIDDEN_DRIVERS:
        ev["probes"][d] = run(f"{d} status", 2.0)
    for name in sorted({*FROZEN_PARAMS, *ARMED_PARAMS}):
        ev["params"][name] = run(f"param show {name}")
    ev["commander_status"] = run("commander status")
    ev["mavlink_status"] = run("mavlink status")
    return ev


PI_EXTRA_PARAMS = ("TRIG_MODE", "TRIG_INTERFACE")  # recorded for the camera_trigger allowance only


def collect_pi(run_module, alias_file, binary_sha256, now_utc=utc_now_iso):
    """Collect evidence from the Pi. ``run_module(module, *args)`` runs a px4-<module> client against the instance and
    returns (returncode, text); ``alias_file`` is the text of build/bin/px4-alias.sh."""
    ev = {"platform": "pi", "params": {}, "unconfirmed": [], "binary_sha256": binary_sha256,
          "alias_modules": sorted(set(re.findall(r"alias\s+([A-Za-z0-9_]+)=", alias_file))),
          "inert_probes": {}, "collected_at_utc": now_utc()}

    def run(module, *args):
        rc, text = run_module(module, *args)
        if rc not in (0, None):
            ev["unconfirmed"].append(f"{module} {' '.join(args)} rc={rc}")
        return text

    ev["ver_all"] = run("ver", "all")
    ev["pwm_out_sim_status"] = run("pwm_out_sim", "status")
    for name in sorted({*FROZEN_PARAMS, *ARMED_PARAMS, *PI_EXTRA_PARAMS}):
        ev["params"][name] = run("param", "show", name)
    ev["commander_status"] = run("commander", "status")
    # rq4-preflight-3: on POSIX `mavlink status` with no instance prints nothing and returns 1
    # (mavlink_main.cpp:393-415 `return (iterations == 0)`, the client exits with the server's return value).
    # That exact answer completes the command; any other non-zero rc, or rc 1 with an instance listed, does not.
    rc, text = run_module("mavlink", "status")
    ev["mavlink_status_probe"] = {"rc": rc, "text": text}
    ev["mavlink_status"] = text
    if not (rc in (0, None) or (rc == 1 and "instance #" not in (text or ""))):
        ev["unconfirmed"].append(f"mavlink status rc={rc}")
    for name in INERT_ALLOWANCES:
        if name in ev["alias_modules"]:
            # Expected answer when not running is rc 1 + "not running": recorded raw, judged only by evaluate().
            rc, text = run_module(name, "status")
            ev["inert_probes"][name] = {"rc": rc, "text": text}
    return ev


def main(argv=None):
    ap = argparse.ArgumentParser(description="Evaluate collected containment evidence (fails closed).")
    ap.add_argument("evidence", help="JSON file written by collect_stm32/collect_pi")
    ap.add_argument("--expect-git-hash")
    ap.add_argument("--expect-build-datetime")
    ap.add_argument("--expect-binary-sha256")
    ap.add_argument("--require-armed-params", action="store_true")
    ap.add_argument("--accept-inert-camera-trigger", action="store_true",
                    help="opt into the evidence-pinned camera_trigger allowance (Pi W1 binary only; see "
                         "INERT_ALLOWANCES). Off by default: camera_trigger in the alias list fails closed.")
    ap.add_argument("--out")
    args = ap.parse_args(argv)
    ev = json.loads(Path(args.evidence).read_text(encoding="utf-8"))
    exp = {k: v for k, v in (("git_hash", args.expect_git_hash), ("build_datetime", args.expect_build_datetime),
                             ("binary_sha256", args.expect_binary_sha256)) if v}
    res = evaluate(ev, exp, args.require_armed_params,
                   accept_inert=("camera_trigger",) if args.accept_inert_camera_trigger else ())
    text = json.dumps(res, indent=2, sort_keys=True) + "\n"
    if args.out:
        Path(args.out).write_text(text, encoding="utf-8")
    print(text)
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())


ARMED_TARGETS_PATH = Path(__file__).resolve().parent / "platform" / "armed_targets.json"
ARMED_STEPS = ("l3", "armed")


def armed_target_entry(name, path=ARMED_TARGETS_PATH):
    reg = json.loads(Path(path).read_text())
    if reg.get("armed_targets_version") != "task043-armed-targets-1":
        raise SystemExit("unsupported armed-target registry")
    try:
        return reg["targets"][name]
    except KeyError:
        raise SystemExit(f"target {name!r} has no armed-path entry") from None


def armed_readiness(name, path=ARMED_TARGETS_PATH, repo=None):
    """Plan 41 R3: which ladder steps of target `name` are proven by pinned, committed, passing records of its own W1H
    ELF. Returns {"l2": bool, "l3": bool, "l4": bool, "problems": [...]}; never raises for a missing record."""
    import hashlib
    repo = Path(repo) if repo else Path(__file__).resolve().parents[1]
    e = armed_target_entry(name, path)
    out, probs = {"l2": False, "l3": False, "l4": bool(e.get("l4_frozen"))}, []
    for step, ok_key, ok_val in (("l2", "passed", True), ("l3", "verdict", "PASSED")):
        rec, pin = e.get(f"{step}_record"), e.get(f"{step}_record_sha256")
        if not rec or not pin:
            probs.append(f"{step}: no pinned record")
            continue
        f = repo / rec
        if not f.is_file() or hashlib.sha256(f.read_bytes()).hexdigest() != pin:
            probs.append(f"{step}: record missing or its hash differs from the pin")
            continue
        doc = json.loads(f.read_text())
        elf = doc.get("binary_sha256") if step == "l2" else doc.get("elf_sha256")
        if doc.get(ok_key) != ok_val or elf != e["w1h_elf_sha256"]:
            probs.append(f"{step}: record did not pass for this target's W1H ELF")
            continue
        if step == "l3" and name != "pi4":  # review r1 (plan 41.71): a board's L3 ran under its own hash-pinned pin
            rp, rps = e.get("l3_runtime_pin"), e.get("l3_runtime_pin_sha256")
            pf = repo / str(rp or "")
            if not rp or not rps or not pf.is_file() or hashlib.sha256(pf.read_bytes()).hexdigest() != rps \
                    or doc.get("runtime_pin_sha256") != rps:
                probs.append("l3: the runtime pin is missing, altered, or not the one the L3 record ran under")
                continue
        out[step] = True
    if out["l4"] and not (out["l2"] and out["l3"]):
        probs.append("l4_frozen without passing L2 and L3 records")
        out["l4"] = False
    out["problems"] = probs
    return out


def target_ladder(name=None):
    """TASK-043 plan 41.70: the W1H identity the host-side armed path binds on target `name` (default: the current
    one). pi4: the Pi's own constants, unchanged (L3_W1H_ELF_SHA256, L3_W1H_ELF_CHECK; its ladder is frozen). A board:
    its armed_targets.json entry; armed_frozen only if armed_readiness proves L2, L3 and L4 from committed records."""
    from common_pil import targets
    name = name or targets.CURRENT["name"]
    if name == "pi4":
        return {"name": "pi4", "elf": L3_W1H_ELF_SHA256, "l2_record": L3_W1H_ELF_CHECK, "armed_frozen": True}
    e = armed_target_entry(name)
    return {"name": name, "elf": e["w1h_elf_sha256"], "l2_record": e.get("l2_record"),
            "armed_frozen": bool(armed_readiness(name)["l4"])}


def require_armed_target(step="armed"):
    """TASK-043: the armed path runs on a target only as far as that target's own A2 ladder is proven (plan 41 R3).
    step "l3": the Disarmed L3 soak, which needs a passing pinned L2 record of the target's W1H ELF; step "armed":
    M0/M1/MX and every armed entry point, which need L2, L3 and the target's L4 freeze. The Pi's ladder is complete,
    so the Pi is unaffected. Fail closed."""
    from common_pil import targets
    if step not in ARMED_STEPS:
        raise SystemExit(f"unknown armed step {step!r}")
    name = targets.CURRENT["name"]
    if name == "pi4":
        return
    r = armed_readiness(name)
    need = ("l2",) if step == "l3" else ("l2", "l3", "l4")
    missing = [k for k in need if not r[k]]
    if missing:
        raise SystemExit(f"the armed path is not ported to target {name!r} for step {step!r}: missing {missing} "
                         f"({r['problems']}); plan section 41, R3 prerequisites")
