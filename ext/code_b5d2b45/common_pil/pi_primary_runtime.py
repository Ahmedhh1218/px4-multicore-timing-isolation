#!/usr/bin/env python3
"""Run one frozen TASK-028 primary repetition on the Raspberry Pi.

The host opens the direct-Ethernet UDP endpoint before starting exactly one
owned PX4 process through the already-tested ``pi_runtime.py`` lifecycle
helper.  SSH is control-plane only; every measured MAVLink byte travels over
the dedicated 192.168.50.0/24 Ethernet link.  Raw host evidence is persisted
before STOP is sent, and a run is primary-eligible only after the remote PX4
process exits cleanly and no target process remains.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import select
import subprocess
import sys
import time

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

from common_pil import experiment  # noqa: E402
from common_pil.membw import experiment as mb_experiment  # noqa: E402
from common_pil.membw import metrics as mb_metrics  # noqa: E402
from common_pil.membw import registry as mb_registry  # noqa: E402
from common_pil.co_runner import metrics as cr_metrics  # noqa: E402
from common_pil.events import load_event_log, write_event_log  # noqa: E402
from common_pil.manifest import build_manifest, dumps  # noqa: E402
from common_pil.manifest_rules import validate_manifest  # noqa: E402
from common_pil.pi_runtime import profile_config  # noqa: E402
from common_pil.session import PlantSession  # noqa: E402,F401
from common_pil import hostclock  # noqa: E402
from common_pil.transport import UdpTransport  # noqa: E402
from common_pil import targets  # noqa: E402

CONTRACT = "cw-1.2.0"
WORKLOAD = "W1-bootstrap-corrected"
BASE_COMMIT = "d6f12ad1c4f70ad3230afd7d86e971421e02fef4"
# The target (TASK043_TARGET, default pi4 = the former literals user1@192.168.50.2, .50.2, .50.1).
TARGET = targets.CURRENT
# One measurement window = one id for the board's service baseline (task043-quiet): the launching script's
# $TASK043_WINDOW_ID, else one id for this process (a runner process is one window).
WINDOW_ID = os.environ.get("TASK043_WINDOW_ID") or f"w{time.strftime('%Y%m%dT%H%M%S', time.gmtime())}-{os.getpid()}"


def window_prepare_command():
    prep = TARGET.get("window_prepare")
    return prep.format(window_id=WINDOW_ID) if prep else None
PI_HOST = TARGET["ssh"]
PI_IP = TARGET["target_ip"]
HOST_IP = TARGET["host_ip"]
HOST_PORT = 14560
TARGET_PORT = 14561
REMOTE_STAGE = "/home/user1/px4-build/task028-stage"
REMOTE_BUILD = "/home/user1/px4-build/task028-w1/build/scumaker_pilotpi_arm64"
REMOTE_RUN_ROOT = "/home/user1/px4-build/task028-runs"
BUILD_REFERENCE = "evidence/TASK-028_PI_W1_BUILD.json"
MB_STAGE = "/home/user1/px4-build/task034-stage"  # TASK-034 helpers; earlier stages stay untouched
MB_STAGE_FILES = ("common_pil/pi_runtime.py", "common_pil/positive_control.py", "common_pil/pi_build_profiles.json", "stm32_pil_harness/mavlink_profile.py",
                  "common_pil/membw/pi_membw.py", "common_pil/membw/mb1.c", "common_pil/membw/mb1_spec.json",
                  "common_pil/membw/mb_placements.json", "common_pil/membw/mb_placements_v2.json")
MB5_STAGE = "/home/user1/px4-build/task041-stage"  # TASK-041 (design mb-5); the TASK-034 stage stays untouched
MB5_STAGE_FILES = MB_STAGE_FILES + ("common_pil/memreg/pi_memreg.py", "common_pil/memreg/memreg.c",
                                    "common_pil/memreg/memreg_spec.json", "common_pil/memreg/apps_spec.json",
                                    "common_pil/memreg/img_workload.py", "common_pil/memreg/pmuprobe.c")
# TASK-041 Experiment 3b (design mb-6) shares the mb-5 stage (the apps spec pins it) and adds the quota co-runner.
MB6_STAGE_FILES = MB5_STAGE_FILES + ("common_pil/memreg/pi_quota.py",)
# TASK-043 Experiment 7 (design mb-10): its own stage, with the RT module and the watchdog source.
MB9_STAGE = "/home/user1/px4-build/task043-mb9-stage"  # TASK-043 Experiment 5 (design mb-9): mb1b and its reference
MB9_STAGE_FILES = MB6_STAGE_FILES + ("common_pil/membw/pi_burst.py", "common_pil/membw/mb1_burst.c",
                                     "common_pil/membw/mb1b_reference.json")
MB11_STAGE = "/home/user1/px4-build/task043-mb11-stage"  # TASK-043 Experiment 10 (design mb-11): MemGuard
MB11_STAGE_FILES = MB9_STAGE_FILES + ("common_pil/memguard/pi_memguard.py", "common_pil/memguard/mgcount.c")
MB10_STAGE = "/home/user1/px4-build/task043-stage"
MB10_STAGE_FILES = MB6_STAGE_FILES + ("common_pil/rt/pi_rt.py", "common_pil/rt/task043_rtwd.c")
CLOCK_HELPER = "sudo -n /usr/local/sbin/task041-clock"
PERF_HELPER = "sudo -n /usr/local/sbin/task041-perf"
SHARED_STAGE = "/home/user1/px4-build/task029-stage"  # TASK-029 helpers; the TASK-028 stage stays untouched
SHARED_CONFIGURATIONS = {"B_ref": ("none", False), "B0": ("none", True), "B1": ("isolated", True)}
STAGE_FILES = ("common_pil/pi_runtime.py", "common_pil/pi_build_profiles.json",
               "stm32_pil_harness/mavlink_profile.py", "common_pil/co_runner/pi_corunner.py",
               "common_pil/co_runner/cr1.c", "common_pil/co_runner/cr1_spec.json",
               "common_pil/co_runner/placements.json")


def parse_direct_route(route_text):
    """Interface name of a dedicated on-link route to the Pi with the host's own source address.

    The WSL interface name changes when Windows re-enumerates USB/Ethernet adapters, so it is
    discovered and recorded per run rather than hardcoded; a gateway hop is never accepted.
    """
    import re
    m = re.match(rf"^{re.escape(PI_IP)} dev (\S+) src {re.escape(HOST_IP)}\b", route_text.strip())
    if not m or " via " in route_text:
        raise RuntimeError(f"dedicated direct-LAN route not proven: {route_text.strip()}")
    return m.group(1)


def _sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def parse_target_result(output):
    """Return the final JSON object printed by pi_runtime, or raise."""
    candidates = []
    for line in output.splitlines():
        line = line.strip()
        if line.startswith("{") and line.endswith("}"):
            try:
                candidates.append(json.loads(line))
            except json.JSONDecodeError:
                pass
    if not candidates:
        raise ValueError("target lifecycle emitted no final JSON result")
    return candidates[-1]


def require_target_success(result, returncode):
    errors = []
    if returncode != 0:
        errors.append(f"SSH/target lifecycle return code {returncode}")
    if not result.get("ready"):
        errors.append("target never reached READY")
    if not result.get("clean_exit"):
        errors.append("target teardown was not proven clean")
    if result.get("arming_attempted") is not False:
        errors.append("target did not explicitly record arming_attempted=false")
    if result.get("error") or result.get("teardown_error"):
        errors.append("target lifecycle reported an error")
    if result.get("co_runner_workers") and not (result.get("co_runner") or {}).get("clean_exit"):
        errors.append("co-runner teardown was not proven clean")
    if errors:
        raise RuntimeError("; ".join(errors))


def _ssh(*args, timeout=10, check=True):
    return subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                           PI_HOST, *args], text=True, capture_output=True,
                          timeout=timeout, check=check)


def _wait_ready(proc, log_lines, timeout_s=45):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            rest = proc.stdout.read() if proc.stdout else ""
            log_lines.extend(rest.splitlines(True))
            raise RuntimeError("target lifecycle exited before READY")
        ready, _, _ = select.select([proc.stdout], [], [], min(.25, deadline - time.monotonic()))
        if not ready:
            continue
        line = proc.stdout.readline()
        if not line:
            continue
        log_lines.append(line)
        if line.strip() == "READY":
            return
    raise TimeoutError("target lifecycle READY deadline exceeded")


def sync_stage():
    """Copy the reviewed helpers into the TASK-029 stage (task-local, no global install)."""
    files = [REPO / f for f in STAGE_FILES]
    if not all(f.is_file() for f in files):
        raise RuntimeError("a Pi stage helper is missing")
    _ssh(f"mkdir -p {SHARED_STAGE}", timeout=10)
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", *map(str, files), f"{PI_HOST}:{SHARED_STAGE}/"],
                   check=True, timeout=30)


def mb_run_args(shared):
    """(remote stage dir, extra supervisor arguments) for one MB1 slot; the design version selects the placement registry."""
    extra = (f" --co-runner-kind {shared['co_runner_kind']} --co-runner-workers {shared['threads']}"
             f" --placement {shared['placement']} --placement-registry {mb_registry.placements_filename(shared['matrix_id'])}"
             f" --perf-window")
    if shared["matrix_id"] in ("mb-4", "mb-5", "mb-6") and shared["condition"] == "PC3":
        # A process pause is only ever allowed in the pilot stage of mb-4/mb-5 that declares PC3; never in a primary stage.
        stage = mb_registry.matrix(shared["matrix_id"])["stages"].get(shared.get("stage"))
        if not (stage and stage["role"] == "pilot" and "PC3" in stage["conditions"] and shared.get("role") == "pilot"):
            raise ValueError("PC3 may only run in the pilot stage of design mb-4 or mb-5")
        extra += " --positive-control-pause-ms 20"
    if shared["matrix_id"] in mb_experiment.CLOCK_DESIGNS:
        extra += " --px4-pmu-probe"  # TASK-041 mechanism probe in every mb-5 run, C0 included
    budget = mb_registry.regulator_budget(shared["matrix_id"], shared["condition"])
    if budget is not None:  # mb-5 regulated condition: the co-runner runs under memreg with this budget
        if not shared["co_runner_kind"].endswith("reg"):
            raise ValueError("a regulated condition must run a regulated co-runner kind (mb1_bwreg, app_vidreg, app_imgreg)")
        extra += f" --reg-budget {int(budget)}"
    elif shared["co_runner_kind"].endswith("reg"):
        raise ValueError("an unregulated condition must not run a regulated co-runner kind")
    quota = mb_registry.cpu_quota(shared["matrix_id"], shared["condition"])
    if quota is not None:  # mb-6 CPU-quota condition: the co-runner runs in the task041q cgroup with this cpu.max
        if not shared["co_runner_kind"].endswith("q"):
            raise ValueError("a CPU-quota condition must run a quota co-runner kind (mb1_bwq, app_vidq, app_imgq)")
        extra += f" --quota-us {int(quota['quota_us'])} --quota-period-us {int(quota['period_us'])}"
    elif shared["co_runner_kind"].endswith("q"):
        raise ValueError("a condition without a CPU quota must not run a quota co-runner kind")
    mg = mb_registry.memguard_budget(shared["matrix_id"], shared["condition"])
    if mg is not None:  # TASK-043 mb-11: the co-runner runs under the MemGuard module at this budget
        if shared["co_runner_kind"] not in ("mb1_mg", "mb1b_mg"):
            raise ValueError("a MemGuard condition must run a MemGuard co-runner kind (mb1_mg, mb1b_mg)")
        extra += f" --mg-budget {int(mg)}"
    elif shared["co_runner_kind"] in ("mb1_mg", "mb1b_mg"):
        raise ValueError("a condition without a MemGuard budget must not run a MemGuard co-runner kind")
    if shared["matrix_id"] in mb_registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: observer and telemetry in every run
        extra += " --l2-observe"
    if shared["matrix_id"] in mb_registry.ENV_IDENTITY_DESIGNS:  # plan 41.64 (mb-11i): environment identity every run
        extra += " --env-identity"
    if shared["co_runner_kind"].startswith("mb1b_burst") or shared["co_runner_kind"] == "mb1b_mg":
        # TASK-043 mb-9 / mb-11: the block seed of every burst condition
        if shared["matrix_id"] not in mb_registry.BURST_DESIGNS:
            raise ValueError("a burst co-runner kind belongs to a burst design (mb-9) only")
        from common_pil.membw import burst_metrics
        extra += f" --burst-seed {burst_metrics.block_seed(shared['stage'], shared['block'], shared['matrix_id'])}"
    sched = mb_registry.px4_sched(shared["matrix_id"], shared["condition"])
    if sched is not None:  # TASK-043 mb-10: scheduling arm and the safety watchdog in every run
        extra += f" --px4-sched {sched}"
    return mb_stage_for(shared["matrix_id"]), extra


def mb_stage_for(matrix_id):
    """Pi stage directory and staged files of a design: mb-5 has its own stage so the TASK-034 stage is never rewritten."""
    if matrix_id in mb_registry.RT_DESIGNS:
        return MB10_STAGE
    if matrix_id in mb_registry.MEMGUARD_DESIGNS:
        return MB11_STAGE
    if matrix_id in mb_registry.BURST_DESIGNS:
        return MB9_STAGE
    return MB5_STAGE if matrix_id in ("mb-5",) + mb_registry.QUOTA_DESIGNS else MB_STAGE


def mb_stage_files(matrix_id):
    if matrix_id in mb_registry.RT_DESIGNS:
        return MB10_STAGE_FILES
    if matrix_id in mb_registry.MEMGUARD_DESIGNS:  # plan 41.64: env-identity designs also stage pi_rt.py
        return MB11_STAGE_FILES + (("common_pil/rt/pi_rt.py",) if matrix_id in mb_registry.ENV_IDENTITY_DESIGNS else ())
    if matrix_id in mb_registry.BURST_DESIGNS:
        return MB9_STAGE_FILES
    return MB6_STAGE_FILES if matrix_id in mb_registry.QUOTA_DESIGNS else MB5_STAGE_FILES if matrix_id == "mb-5" else MB_STAGE_FILES


def ensure_fixed_clock(matrix_id):
    """mb-5 preflight: set and read back the fixed clock policy and PMU access through the narrow root helpers.

    Fail-closed: any mismatch raises before the attempt reaches the target, so no measured attempt is used."""
    cp = mb_registry.matrix(matrix_id)["clock_policy"]
    prep = window_prepare_command()  # i.MX: stop the image's desktop/idle services first (pi4: none, unchanged)
    _ssh((f"{prep} && " if prep else "") + f"{CLOCK_HELPER} {cp['governor']} && {PERF_HELPER} 0", timeout=15)
    out = _ssh("cat /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_governor; "
               "cat /sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq; cat /proc/sys/kernel/perf_event_paranoid",
               timeout=10).stdout.split()
    govs, freqs, paranoid = out[:4], out[4:8], out[8:]
    ok = (govs == [cp["governor"]] * 4 and freqs == [str(cp["expected_cpu_freq_khz"])] * 4 and paranoid == ["0"])
    record = {"governors": govs, "cpu_freq_khz": freqs, "perf_event_paranoid": paranoid, "ok": ok}
    if not ok:
        raise RuntimeError(f"fixed-clock preflight failed: {record}")
    return record


def sync_mb_stage(matrix_id=None):
    # plan 41.11: a target's source_overrides (board regulator / PMU-probe sources and regulator spec) are staged under
    # the original file name; the Pi has none, so its copy command is unchanged
    rels = list(mb_stage_files(matrix_id))
    plain = [REPO / f for f in rels if targets.source(f, TARGET["name"]) == f]
    swapped = [(REPO / targets.source(f, TARGET["name"]), Path(f).name) for f in rels if targets.source(f, TARGET["name"]) != f]
    stage = mb_stage_for(matrix_id)
    if not all(f.is_file() for f in plain) or not all(src.is_file() for src, _ in swapped):
        raise RuntimeError("a Pi stage helper is missing")
    _ssh(f"mkdir -p {stage}", timeout=10)
    subprocess.run(["scp", "-q", "-o", "BatchMode=yes", *map(str, plain), f"{PI_HOST}:{stage}/"], check=True, timeout=30)
    for src, name in swapped:
        subprocess.run(["scp", "-q", "-o", "BatchMode=yes", str(src), f"{PI_HOST}:{stage}/{name}"], check=True, timeout=30)


def wait_until_quiet(max_wait_s, window_s=20, stage=MB_STAGE):
    """Block until the Pi's own idle check passes (background services such as unattended-upgrades finish)."""
    deadline = time.monotonic() + max_wait_s
    attempts = 0
    while True:
        done = _ssh(f"cd {stage} && python3 pi_membw.py quiet --window {window_s}", timeout=window_s + 30, check=False)
        attempts += 1
        try:
            gate = json.loads(done.stdout.strip().splitlines()[-1])
        except (ValueError, IndexError):
            gate = {"quiet": False, "error": "no gate output"}
        gate["attempts"] = attempts
        if gate.get("quiet"):
            return gate
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Pi never became quiet within {max_wait_s} s (last: {gate})")
        time.sleep(30)


def wait_for_cooldown(max_temp_c, max_wait_s):
    """Block until the Pi SoC is at or below max_temp_c; return the evidence."""
    deadline = time.monotonic() + max_wait_s
    while True:
        out = _ssh("vcgencmd measure_temp; vcgencmd get_throttled", timeout=10, check=False).stdout.splitlines()
        temp = experiment.parse_temp_c(out[0].split("=", 1)[-1]) if out else None
        throttled = experiment.parse_throttled(out[1].split("=", 1)[-1]) if len(out) > 1 else None
        active = throttled is None or bool(throttled & experiment.THROTTLE_NOW_MASK)
        if temp is not None and temp <= max_temp_c and not active:
            return {"temp_c": temp, "throttled": hex(throttled), "waited": True}
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Pi not ready within {max_wait_s} s (temp {temp}, throttled {throttled})")
        time.sleep(15)


def mb_experiment_block(out_dir, shared, hygiene):
    """cw-1.4.0 experiment block from persisted evidence only."""
    out_dir = Path(out_dir)
    target = json.loads((out_dir / "target" / "result.json").read_text())
    cmds = json.loads((out_dir / "target" / "commands.json").read_text())
    perf_text = next((r["combined_output"] for r in reversed(cmds) if r["module"] == "perf" and not r["args"]), "")
    log = pi_result = None
    artifacts = []
    app = shared["co_runner_kind"][4:7] if shared["co_runner_kind"].startswith("app_") else None
    app_log_path = None
    if shared["threads"] and app:  # TASK-041 realistic workload: its own throughput log instead of the MB1 log
        cr_dir = out_dir / "co_runner"
        app_log_path = cr_dir / {"vid": "vid_progress.txt", "img": "img_events.jsonl"}[app]
        pi_result = json.loads((cr_dir / "co_runner_result.json").read_text())
        artifacts = [{"name": f"co_runner/{app_log_path.name}", "sha256": _sha256(app_log_path),
                      "role": f"raw {app.upper()} throughput log"}] + \
            ([{"name": "co_runner/vid_samples.jsonl", "sha256": _sha256(cr_dir / "vid_samples.jsonl"),
               "role": "VID progress sampled on the supervisor clock"}] if app == "vid" else []) + [

                     {"name": "co_runner/co_runner_result.json", "sha256": _sha256(cr_dir / "co_runner_result.json"),
                      "role": f"{app.upper()} lifecycle, identity and placement record"}]
    elif shared["threads"] and (shared["co_runner_kind"].startswith("mb1b_burst") or shared["co_runner_kind"] == "mb1b_mg"):
        # TASK-043 mb-9 (and mb-11's mb1b under MemGuard): mb-events-2 log
        from common_pil.membw import burst_metrics
        cr_dir = out_dir / "co_runner"
        log = burst_metrics.load_log(cr_dir / "mb_events.jsonl")
        pi_result = json.loads((cr_dir / "co_runner_result.json").read_text())
        artifacts = [{"name": "co_runner/mb_events.jsonl", "sha256": log.sha256, "role": "raw mb1b per-second log"},
                     {"name": "co_runner/co_runner_result.json", "sha256": _sha256(cr_dir / "co_runner_result.json"),
                      "role": "mb1b lifecycle and placement record"}]
    elif shared["threads"]:
        cr_dir = out_dir / "co_runner"
        log = mb_metrics.load_log(cr_dir / "mb_events.jsonl")
        pi_result = json.loads((cr_dir / "co_runner_result.json").read_text())
        artifacts = [{"name": "co_runner/mb_events.jsonl", "sha256": log.sha256, "role": "raw MB1 per-second log"},
                     {"name": "co_runner/co_runner_result.json", "sha256": _sha256(cr_dir / "co_runner_result.json"),
                      "role": "MB1 lifecycle and placement record"}]
    reg_log = None
    if mb_registry.regulator_budget(shared["matrix_id"], shared["condition"]) is not None:
        from common_pil.memreg import metrics as reg_metrics
        reg_path = out_dir / "co_runner" / "memreg_log.csv"
        if reg_path.is_file():
            reg_log = reg_metrics.load_log(reg_path)
            artifacts.append({"name": "co_runner/memreg_log.csv", "sha256": reg_log.sha256,
                              "role": "raw memreg per-period regulation log"})
    return mb_experiment.build_experiment_block(
        condition=shared["condition"], role=shared["role"], block=shared["block"], run_order=shared["run_order"],
        target_result=target, pi_result=pi_result, log=log, artifacts=artifacts,
        quiet_gate=(hygiene or {}).get("quiet_gate"), perf_text=perf_text,
        matrix_id=shared["matrix_id"], stage=shared["stage"], commands=cmds, reg_log=reg_log, app_log_path=app_log_path,
        pmu_log_path=out_dir / "pmu" / "px4_pmu.txt", events_path=out_dir / "events.jsonl",
        rt_wd_log_path=out_dir / "rt" / "rtwd.jsonl" if shared["matrix_id"] in mb_registry.RT_DESIGNS else None,
        l2obs_dir=out_dir / "l2obs" if shared["matrix_id"] in mb_registry.MEMGUARD_DESIGNS else None)


def shared_experiment_block(out_dir, shared, target_result):
    """The manifest `experiment` block from persisted co-runner evidence."""
    co = None
    if shared["workers"]:
        cr_dir = Path(out_dir) / "co_runner"
        log = cr_metrics.load_log(cr_dir / "cr_events.jsonl")
        pi_result = json.loads((cr_dir / "co_runner_result.json").read_text())
        artifacts = [{"name": "co_runner/cr_events.jsonl", "sha256": log.sha256, "role": "raw co-runner job log"},
                     {"name": "co_runner/co_runner_result.json", "sha256": _sha256(cr_dir / "co_runner_result.json"),
                      "role": "co-runner lifecycle, placement and platform-health record"}]
        co = experiment.build_co_runner_block(
            configuration=shared["configuration"], demand_level=shared["demand_level"], log=log,
            pi_result=pi_result, px4_result=target_result, artifacts=artifacts)
    return {"matrix_id": experiment.load_matrix()["matrix_version"], "configuration": shared["configuration"],
            "demand_level": shared["demand_level"], "role": shared["role"], "co_runner": co}


def build_primary_manifest(out_dir, repetition, profile, shared=None, route_dev="unknown", hygiene=None):
    """Build and validate a manifest from already-persisted run evidence."""
    out_dir = Path(out_dir)
    log = load_event_log(out_dir / "events.jsonl")
    copied = []
    for name in ("result.json", "commands.json", "px4.log"):
        path = out_dir / "target" / name
        if not path.is_file():
            raise RuntimeError(f"missing target lifecycle evidence: {path}")
        copied.append({"name": f"target/{name}", "sha256": _sha256(path),
                       "role": "owned Pi target lifecycle evidence"})
    experiment_block = contract = None
    planned = 3
    if shared and shared.get("kind") == "mb1":
        contract = mb_registry.contract_for(shared["matrix_id"])
        planned = shared["planned_blocks"]
        experiment_block = mb_experiment_block(out_dir, shared, hygiene)
        if shared["threads"]:
            # Exactly the co-runner files the experiment block declares (for mb-1..mb-4: mb_events.jsonl and
            # co_runner_result.json, as before; for mb-5 also the regulator log or a realistic workload's own log).
            for art in experiment_block["co_runner"]["source_artifacts"]:
                copied.append({"name": art["name"], "sha256": _sha256(out_dir / art["name"]),
                               "role": "MB1 co-runner evidence" if art["name"] in ("co_runner/mb_events.jsonl",
                                                                                   "co_runner/co_runner_result.json")
                               else art["role"]})
        wd_log = out_dir / "rt" / "rtwd.jsonl"
        if shared["matrix_id"] in mb_registry.RT_DESIGNS and wd_log.is_file():  # TASK-043: bind the watchdog log
            copied.append({"name": "rt/rtwd.jsonl", "sha256": _sha256(wd_log), "role": "raw safety-watchdog log"})
            wd_bin = out_dir / "rt" / "task043_rtwd"
            if wd_bin.is_file():
                copied.append({"name": "rt/task043_rtwd", "sha256": _sha256(wd_bin), "role": "executed safety-watchdog binary"})
        bracket = out_dir / hostclock.BRACKET_FILE
        if shared["matrix_id"] in hostclock.HOSTCLOCK_DESIGNS and bracket.is_file():  # plan 49.14: bind the bracket
            copied.append({"name": hostclock.BRACKET_FILE, "sha256": _sha256(bracket),
                           "role": "host-clock rate bracket samples (TASK-043 plan 49.14)"})
        if shared["matrix_id"] in mb_registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: bind the observer's raw logs
            for name in ("mgcount.txt", "telemetry.jsonl", "observer_result.json"):
                if (out_dir / "l2obs" / name).is_file():
                    copied.append({"name": f"l2obs/{name}", "sha256": _sha256(out_dir / "l2obs" / name),
                                   "role": "L2-refill observer / telemetry evidence (TASK-043 mb-11)"})
        pmu_log = out_dir / "pmu" / "px4_pmu.txt"
        if shared["matrix_id"] in mb_experiment.CLOCK_DESIGNS and pmu_log.is_file():
            copied.append({"name": "pmu/px4_pmu.txt", "sha256": _sha256(pmu_log),
                           "role": "PX4 cores 0-1 PMU probe log (TASK-041, exploratory)"})
    elif shared:
        contract = experiment.CONTRACT
        experiment_block = shared_experiment_block(out_dir, shared,
                                                   json.loads((out_dir / "target" / "result.json").read_text()))
    sources = [{"name": "events.jsonl", "sha256": log.source_sha256,
                "role": "raw common-workload event log"}, *copied]
    manifest = build_manifest(
        run_id=out_dir.name, log=log, provenance="measured", evidence_tier="V3",
        platform={"id": TARGET["platform_id"], "os": TARGET["os"], "description": TARGET["platform_description"]},
        px4={"base_commit": BASE_COMMIT, "common_patch_set": profile["common_patch_set"],
             "platform_patch_set": [], "build_variant": "scumaker_pilotpi_arm64",
             "instrumentation": "none", "lockstep": False,
             "compiler_flags_recorded": "task028 W1 arm64 build",
             "build_id": profile["binary_sha256"][:16],
             "build_evidence": {"base_checkout_clean": True,
                                "patch_membership_verified": True,
                                "artifact_sha256": profile["binary_sha256"],
                                "reference": TARGET["build_reference"]}},
        workload_id=WORKLOAD,
        transport={"kind": "udp", "path_class": "direct_lan", "bring_up_only": False,
                   "network_evidence": {
                       "pi_to_host_reachability_verified": True,
                       "reference": f"per-run dedicated-route preflight: {PI_IP} dev {route_dev} src {HOST_IP}, no gateway"}},
        repetition=(repetition, planned), source_artifacts=sources,
        notes="Fresh unarmed corrected-contract Pi repetition; SSH used only for lifecycle control, not measured traffic.",
        workload_params=profile["params"], contract_version=contract or CONTRACT, experiment=experiment_block)
    errors = validate_manifest(manifest)
    if errors:
        raise RuntimeError(f"manifest validation failed: {errors}")
    return manifest


def _write_preflight_marker(out_dir):
    """The first evidence a fresh attempt directory gets, before any hygiene wait, network call or PX4/MB1 start.

    Deliberately minimal: `measurement_persisted_before_teardown: false` and no `primary_comparative`, so an interruption
    here is read by common_pil/membw/slots.py exactly like any other pre-measurement abort -- it does not use the measured-
    attempt budget and is never mistaken for an accepted run. Overwritten in full as the run progresses (see the later
    `result_path.write_text` calls in this function).
    """
    (Path(out_dir) / "run_result.json").write_text(json.dumps(
        {"phase": "preflight", "measurement_persisted_before_teardown": False, "primary_comparative": None},
        indent=2, sort_keys=True) + "\n")


def run_one(out_dir, repetition, duration_s=300.0, shared=None):
    """Run one Pi repetition. `shared` (TASK-029) adds the co-runner/placement configuration:
    {"configuration": B_ref|B0|B1, "demand_level": D4|D8|None, "role": ..., "workers": int, "placement": ...}."""
    out_dir = Path(out_dir)
    stage = REMOTE_STAGE
    extra = ""
    hygiene = None
    mb = bool(shared and shared.get("kind") == "mb1")
    if mb and shared.get("matrix_id") in mb_registry.MEMGUARD_DESIGNS:
        # TASK-043 mb-11 freeze review r1: every entry point (matrix runner, membw_run CLI) refuses an unfrozen,
        # unbound or un-canaried design before any directory, SSH or Pi action (plan 49.11)
        from common_pil import membw_matrix_runner as _mbr
        why = _mbr.memguard_design_unrunnable(shared["matrix_id"])
        if why:
            raise RuntimeError(f"{why}; no run is allowed")
    if mb:
        if mb_registry.target(shared["matrix_id"]) != TARGET["name"]:  # TASK-043: a design runs only on its own platform
            raise ValueError(f"design {shared['matrix_id']} is a {mb_registry.target(shared['matrix_id'])} design; "
                             f"the selected target is {TARGET['name']} (TASK043_TARGET)")
        stage, extra = mb_run_args(shared)
    elif shared:
        placement, colocated = SHARED_CONFIGURATIONS[shared["configuration"]]
        level_workers = experiment.cr_spec()["demand_levels"][shared["demand_level"]]["workers"] if colocated else 0
        if (shared["placement"], shared["workers"]) != (placement, level_workers):
            raise ValueError("shared configuration disagrees with the frozen matrix definition")
        stage = SHARED_STAGE
        extra = f" --co-runner-workers {shared['workers']} --placement {shared['placement']}"
    if out_dir.exists():
        raise FileExistsError(f"refusing existing run directory: {out_dir}")
    if (repetition < 1 if mb else repetition not in (1, 2, 3)) or duration_s not in (60.0, 300.0):
        raise ValueError("Pi runs require a valid repetition and a bounded 60/300-second duration")
    out_dir.mkdir(parents=True)
    _write_preflight_marker(out_dir)  # forward fix: every attempt directory has a readable run_result.json from the instant
    # it exists, so an interruption anywhere before the real result is first written (cooldown/quiet-gate wait, preflight
    # pgrep checks, route lookup) is unambiguously classified `aborted` by common_pil/membw/slots.py, without needing a
    # per-directory exception. See evidence/handoffs/2026-09-22_task034_pilot4_resume_blocked_claude.md.
    if mb:
        rules = mb_experiment.load_matrix(shared["matrix_id"])["run_hygiene"]
        if window_prepare_command():  # i.MX: services stopped before the cooldown and quiet gates (pi4: none)
            _ssh(window_prepare_command(), timeout=60)
        sync_mb_stage(shared["matrix_id"])
        cool = wait_for_cooldown(rules["pi_pre_run_temp_max_c"], rules["pi_cooldown_wait_max_s"])
        hygiene = {"cooldown": cool, "quiet_gate": wait_until_quiet(rules["quiet_wait_max_s"], rules["quiet_window_s"],
                                                                    mb_stage_for(shared["matrix_id"]))}
        if shared["matrix_id"] in mb_experiment.CLOCK_DESIGNS:
            hygiene["clock_preflight"] = ensure_fixed_clock(shared["matrix_id"])
        if shared["matrix_id"] in mb_registry.RT_DESIGNS:  # TASK-043: the limits.d entry must be in effect for ssh sessions
            hard = _ssh("ulimit -Hr", timeout=8).stdout.strip()
            hygiene["rtprio_hard_limit"] = hard
            if hard != "99":
                raise RuntimeError(f"Pi hard RLIMIT_RTPRIO is {hard!r}, not 99: the task043 limits.d entry is not in effect")
    elif shared:
        rules = experiment.load_matrix()["run_hygiene"]
        sync_stage()
        hygiene = wait_for_cooldown(rules["pi_pre_run_temp_max_c"], rules["pi_cooldown_wait_max_s"])

    profile = profile_config("W1")
    probe = _ssh("pgrep -x px4 >/dev/null; test $? -eq 1", timeout=8, check=False)
    if probe.returncode != 0:
        raise RuntimeError("Pi preflight could not prove that no PX4 process exists")
    if mb and shared["matrix_id"] in mb_registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: never start over a loaded module
        probe = _ssh("test ! -d /sys/module/memguard_basic", timeout=8, check=False)
        if probe.returncode != 0:
            raise RuntimeError("Pi preflight: the MemGuard module is loaded before the run (stale state: STOP, reboot)")
    for name in ("cr1", "mb1", "mb1b", "memreg", "ffmpeg", "pmuprobe", "task043_rtwd", "mgcount"):  # review r2, finding 21: every owned kind (mb1b: TASK-043 mb-9; mgcount: mb-11)
        probe = _ssh(f"pgrep -x {name} >/dev/null; test $? -eq 1", timeout=8, check=False)
        if probe.returncode != 0:
            raise RuntimeError(f"Pi preflight could not prove that no stale co-runner ({name}) process exists")
    if mb and shared["matrix_id"] in mb_registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: no surviving telemetry process
        probe = _ssh("pgrep -f '[p]i_memguard[.]py telemetry' >/dev/null; test $? -eq 1", timeout=8, check=False)
        if probe.returncode != 0:
            raise RuntimeError("Pi preflight could not prove that no stale MemGuard telemetry process exists")
    probe = _ssh("pgrep -f '[i]mg_workload[.]py' >/dev/null; test $? -eq 1", timeout=8, check=False)
    if probe.returncode != 0:
        raise RuntimeError("Pi preflight could not prove that no stale IMG workload process exists")
    route = subprocess.run(["ip", "route", "get", PI_IP], text=True, capture_output=True,
                           timeout=5, check=True).stdout
    route_dev = parse_direct_route(route)

    remote_run = f"{REMOTE_RUN_ROOT}/primary-{int(time.time())}-r{repetition}-{os.getpid()}"
    command = (
        f"cd {stage} && exec python3 pi_runtime.py "
        f"--build {REMOTE_BUILD} --run {remote_run} --peer {HOST_IP} "
        f"--port {TARGET_PORT} --remote-port {HOST_PORT} --duration {int(duration_s)} --profile W1{extra}"
    )
    transport = UdpTransport(PI_IP, TARGET_PORT, "direct_lan", HOST_IP, HOST_PORT)
    # Design mb-3 (cw-1.5.0) records the reorder-tolerant, digest-aware sequence evidence (cw-events-3); every other run keeps
    # the frozen tracker exactly.
    sequence_mode = "diagnostic" if mb and mb_registry.contract_for(shared["matrix_id"]) == "cw-1.5.0" else "frozen"
    # TASK-043 plan 49.12: host-clock designs (mb-11) pace and stamp the plant with CLOCK_MONOTONIC_RAW; others unchanged
    hc_mid = shared.get("matrix_id") if mb else None
    session = hostclock.plant_session(hc_mid, transport, hil_hz=100.0, gps_hz=5.0, heartbeat_hz=1.0,
                                      rx_poll_period_s=0.001, log_physics=False,
                                      increment_outbound_seq=True, sequence_mode=sequence_mode)
    result = {"contract_version": CONTRACT, "workload_id": WORKLOAD,
              "repetition": repetition, "duration_s": duration_s,
              "remote_run": remote_run, "measurement_persisted_before_teardown": False,
              "teardown_complete": False, "direct_route_dev": route_dev}
    if shared:
        result.update(shared=shared, hygiene=hygiene)
    if hc_mid in hostclock.HOSTCLOCK_DESIGNS:
        result["host_clock"] = {"clock": hostclock.CLOCK_ID_RAW, "version": hostclock.HOSTCLOCK_VERSION,
                                "stop_grace_s": hostclock.STOP_GRACE_S}
    result_path = out_dir / "run_result.json"
    result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    target_lines = []
    proc = None
    measurement_error = None
    target_error = None
    bracket_pre = None
    if hc_mid in hostclock.HOSTCLOCK_DESIGNS:  # plan 49.14 review r1: rate bracket, sample before the target starts
        bracket_pre = hostclock.bracket_sample(PI_HOST)
    transport.open()  # host-first: socket exists before target startup
    try:
        proc = subprocess.Popen(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5",
                                 PI_HOST, command], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, bufsize=1,
                                start_new_session=True)
        _wait_ready(proc, target_lines)
        result["target_ready"] = True
        try:
            events = session.run(duration_s)
        except BaseException as exc:  # persist partial evidence before teardown
            measurement_error = f"{type(exc).__name__}: {exc}"
            events = session.events
        event_path = out_dir / "events.jsonl"
        write_event_log(event_path, session.header(), events)
        result.update(events_sha256=_sha256(event_path), event_count=len(events),
                      late_ticks=session.late_ticks, measurement_error=measurement_error,
                      measurement_persisted_before_teardown=True)
        result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    finally:
        transport.close()
        if proc is not None:
            if hc_mid in hostclock.HOSTCLOCK_DESIGNS:  # plan 49.12: every mb-11 run, C0 included (Pi-side observers)
                time.sleep(hostclock.STOP_GRACE_S)
            elif shared and shared["workers"]:
                time.sleep(experiment.CO_RUNNER_STOP_GRACE_S)  # co-runner must outlive the measured window
            try:
                output, _ = proc.communicate("STOP\n", timeout=60)
                target_lines.append(output)
            except BaseException as exc:
                target_error = f"{type(exc).__name__}: {exc}"
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait(timeout=5)
        (out_dir / "target_control.log").write_text("".join(target_lines))

    if measurement_error or target_error or proc is None:
        raise RuntimeError(f"run failed: measurement={measurement_error!r}, target={target_error!r}")
    target_result = parse_target_result("".join(target_lines))
    require_target_success(target_result, proc.returncode)
    result["target_result"] = target_result
    result["teardown_complete"] = True
    post = _ssh("pgrep -x px4 >/dev/null; test $? -eq 1", timeout=8, check=False)
    result["no_target_process_after_teardown"] = post.returncode == 0
    if not result["no_target_process_after_teardown"]:
        raise RuntimeError("Pi PX4 process remained after teardown")
    if hc_mid in hostclock.HOSTCLOCK_DESIGNS:  # plan 49.14 review r1: rate bracket, sample after the teardown
        hostclock.write_bracket(out_dir / hostclock.BRACKET_FILE, bracket_pre, hostclock.bracket_sample(PI_HOST))
    result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")

    target_dir = out_dir / "target"
    target_dir.mkdir()
    for name in ("result.json", "commands.json", "px4.log"):
        dest = target_dir / name
        completed = subprocess.run(["scp", "-q", f"{PI_HOST}:{remote_run}/{name}", str(dest)],
                                   timeout=15, check=False)
        if completed.returncode != 0:
            break
    if len(list(target_dir.glob("*"))) != 3:
        raise RuntimeError("failed to retrieve complete target lifecycle evidence")
    if mb and shared["matrix_id"] in mb_registry.RT_DESIGNS:  # TASK-043: the raw safety-watchdog log
        (out_dir / "rt").mkdir()
        subprocess.run(["scp", "-q", f"{PI_HOST}:{remote_run}/rtwd.jsonl", str(out_dir / "rt" / "rtwd.jsonl")],
                       timeout=30, check=False)
        subprocess.run(["scp", "-q", f"{PI_HOST}:{remote_run}/task043_rtwd", str(out_dir / "rt" / "task043_rtwd")],
                       timeout=30, check=False)
    if mb and shared["matrix_id"] in mb_registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: observer logs (every run)
        (out_dir / "l2obs").mkdir()
        for name in ("mgcount.txt", "telemetry.jsonl", "observer_result.json"):
            subprocess.run(["scp", "-q", f"{PI_HOST}:{remote_run}/l2obs/{name}", str(out_dir / "l2obs" / name)],
                           timeout=30, check=False)
    if mb and shared["matrix_id"] in mb_experiment.CLOCK_DESIGNS:  # TASK-041: the PX4 PMU probe log (exploratory)
        (out_dir / "pmu").mkdir()
        subprocess.run(["scp", "-q", f"{PI_HOST}:{remote_run}/px4_pmu.txt", str(out_dir / "pmu" / "px4_pmu.txt")],
                       timeout=30, check=False)
    if shared and shared["workers"]:
        cr_dir = out_dir / "co_runner"
        cr_dir.mkdir()
        app = shared.get("co_runner_kind", "")[4:7] if shared.get("co_runner_kind", "").startswith("app_") else None
        names = [{"vid": "vid_progress.txt", "img": "img_events.jsonl"}[app] if app else
                 ("mb_events.jsonl" if mb else "cr_events.jsonl"), "co_runner_result.json"]
        if app == "vid":
            names.append("vid_samples.jsonl")  # supervisor-clock progress samples (review r1, finding 7)
        if mb and mb_registry.regulator_budget(shared["matrix_id"], shared["condition"]) is not None:
            names.append("memreg_log.csv")  # TASK-041: the regulator's raw per-period log
        for name in names:
            done = subprocess.run(["scp", "-q", f"{PI_HOST}:{remote_run}/co_runner/{name}", str(cr_dir / name)],
                                  timeout=60, check=False)
            if done.returncode != 0:
                raise RuntimeError("failed to retrieve co-runner evidence")

    if duration_s != 300.0:
        result["primary_comparative"] = False
        result["eligibility_blockers"] = ["diagnostic duration differs from frozen 300-second scenario"]
        result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
        return result

    manifest = build_primary_manifest(out_dir, repetition, profile, shared, route_dev, hygiene)
    (out_dir / "manifest.json").write_text(dumps(manifest))
    result["manifest_sha256"] = _sha256(out_dir / "manifest.json")
    result["primary_comparative"] = manifest["comparison_eligibility"]["primary_comparative"]
    result["eligibility_blockers"] = manifest["comparison_eligibility"]["blockers"]
    result_path.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--repetition", type=int, choices=(1, 2, 3), required=True)
    parser.add_argument("--duration-s", type=float, choices=(60.0, 300.0), default=300.0)
    parser.add_argument("--configuration", choices=tuple(SHARED_CONFIGURATIONS),
                        help="TASK-029 configuration; omit for a plain TASK-028 (cw-1.2.0) run")
    parser.add_argument("--demand-level", choices=("D4", "D8"))
    parser.add_argument("--role", choices=("control", "primary", "supplementary", "diagnostic"), default="primary")
    args = parser.parse_args()
    shared = None
    if args.configuration:
        placement, colocated = SHARED_CONFIGURATIONS[args.configuration]
        if colocated != bool(args.demand_level):
            parser.error("B0/B1 need --demand-level; B_ref must not have one")
        workers = experiment.cr_spec()["demand_levels"][args.demand_level]["workers"] if colocated else 0
        shared = {"configuration": args.configuration, "demand_level": args.demand_level, "role": args.role,
                  "workers": workers, "placement": placement}
    print(json.dumps(run_one(args.out_dir, args.repetition, args.duration_s, shared), indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
