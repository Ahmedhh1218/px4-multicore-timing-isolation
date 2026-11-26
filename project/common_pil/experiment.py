"""Shared/heterogeneous-compute experiment layer on top of cw-1.2.0 (TASK-029).

cw-1.3.0 keeps every flight-side definition of cw-1.2.0 (scenario, plant,
workload, gates, metrics) and adds one required `experiment` block naming the
configuration (A, B_ref, B0, B1, C) and, when a co-runner is present, its
identity, placement, lifecycle, correctness and accounting. A cw-1.2.0
manifest is read as the equivalent co-runner-free configuration.
"""
import hashlib
import json
import math
from pathlib import Path

from common_pil.co_runner import metrics as crm
from common_pil.co_runner.reference import load_spec

HERE = Path(__file__).resolve().parent
CO_RUNNER_DIR = HERE / "co_runner"
MATRIX_PATH = HERE / "shared_matrix.json"
CONTRACT = "cw-1.3.0"
FLIGHT_FAMILY = ("cw-1.2.0", "cw-1.3.0", "cw-1.4.0", "cw-1.5.0")
CONFIGURATIONS = ("A", "B_ref", "B0", "B1", "C")
FLIGHT_PLATFORM = {"A": "stm32h750_nuttx", "C": "stm32h750_nuttx",
                   "B_ref": "raspberry_pi4_linux", "B0": "raspberry_pi4_linux", "B1": "raspberry_pi4_linux"}
CO_RUNNER_PLACEMENT = {"B0": "none", "B1": "isolated", "C": "solo"}
COLOCATED = {"B0": True, "B1": True, "C": False}
# CR1 T0 is GO + 100 ms and STOP is polled, so the co-runner is kept alive this long after the
# measured session ends; otherwise its analysis window could end a few ms short of the scenario window.
CO_RUNNER_STOP_GRACE_S = 2.0
THROTTLE_NOW_MASK = 0xF  # under-voltage, freq-capped, throttled, soft temp limit: active now


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_matrix():
    return json.loads(MATRIX_PATH.read_text(encoding="utf-8"))


def cr_spec():
    return load_spec()


def cr_spec_sha256():
    return _sha(CO_RUNNER_DIR / "cr1_spec.json")


def placements():
    return json.loads((CO_RUNNER_DIR / "placements.json").read_text(encoding="utf-8"))


def placements_sha256():
    return _sha(CO_RUNNER_DIR / "placements.json")


def matrix_sha256():
    return _sha(MATRIX_PATH)


def experiment_of(m):
    """The experiment block, derived for legacy (co-runner-free) manifests."""
    if "experiment" in m:
        return m["experiment"]
    config = "A" if m["platform"]["id"] == "stm32h750_nuttx" else "B_ref"
    return {"configuration": config, "co_runner": None, "derived_from_legacy_contract": True}


def parse_cpu_list(text):
    out = set()
    for part in str(text).split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo, hi = part.split("-", 1)
            out.update(range(int(lo), int(hi) + 1))
        else:
            out.add(int(part))
    return out


def parse_throttled(text):
    try:
        return int(str(text), 16)
    except (TypeError, ValueError):
        return None


def parse_temp_c(text):
    try:
        return float(str(text).split("'")[0])
    except (TypeError, ValueError):
        return None


def build_co_runner_block(*, configuration, demand_level, log, pi_result, px4_result, artifacts, verify_processes=None):
    """Assemble the manifest co-runner block from persisted evidence only."""
    spec = cr_spec()
    if demand_level not in spec["demand_levels"]:
        raise ValueError(f"unknown demand level {demand_level!r}")
    placement_id = CO_RUNNER_PLACEMENT[configuration]
    plc = placements()["placements"][placement_id]
    build = pi_result["build"]
    health_b, health_a = pi_result.get("health_before") or {}, pi_result.get("health_after") or {}
    px4_sched = (px4_result or {}).get("px4_scheduling_with_co_runner")
    return {
        "id": spec["co_runner_id"], "spec_version": spec["spec_version"], "spec_sha256": cr_spec_sha256(),
        "source_sha256": build["source_sha256"], "binary_sha256": build["binary_sha256"],
        "compiler": build["compiler"], "compiler_flags": " ".join(build["flags"]),
        "demand_level": demand_level, "workers": log.header["workers"],
        "host_platform_id": "raspberry_pi4_linux", "colocated_with_flight_stack": COLOCATED[configuration],
        "placement": {
            "id": placement_id, "registry_sha256": placements_sha256(),
            "px4_cpus_expected": plc["px4_cpus"], "co_runner_cpus_expected": plc["co_runner_cpus"],
            "co_runner_nice_expected": plc["co_runner_nice"],
            "co_runner_observed": {k: log.header.get(k) for k in ("affinity", "policy", "nice", "online_cpus")},
            "px4_threads_observed": px4_sched},
        "lifecycle": {"selftest_pass": bool(pi_result.get("selftest_pass")),
                      "clean_exit": bool(pi_result.get("clean_exit")),
                      "returncode": pi_result.get("returncode"),
                      "teardown_error": pi_result.get("teardown_error")},
        "platform_health": {"throttled_before": health_b.get("throttled"), "throttled_after": health_a.get("throttled"),
                            "temp_c_before": parse_temp_c(health_b.get("temp_c")),
                            "temp_c_after": parse_temp_c(health_a.get("temp_c")),
                            "soc_busy_fraction": pi_result.get("soc_busy_fraction"),
                            "governor": health_b.get("governor"),
                            "cpu_freq_khz_before": health_b.get("cpu_freq_khz"),
                            "cpu_freq_khz_after": health_a.get("cpu_freq_khz"),
                            "cpu_freq_khz_samples_during": pi_result.get("freq_samples_khz", [])},
        "correctness": crm.verify_correctness(log, spec, processes=verify_processes),
        "metrics": crm.extract_metrics(log, spec),
        "log_sha256": log.sha256,
        "source_artifacts": artifacts,
    }


def frozen_identity():
    """What a run of the frozen co-runner must report, taken from the committed files, never from a manifest."""
    from common_pil.co_runner import pi_corunner
    return {"source_sha256": _sha(CO_RUNNER_DIR / "cr1.c"),
            "compiler_flags": " ".join(pi_corunner.BUILD_FLAGS),
            "reference_impl_sha256": _sha(CO_RUNNER_DIR / "reference.py")}


def co_runner_blockers(co):
    """Validity rules for the co-runner side of one run (empty list = valid).

    Every threshold and expectation comes from the committed spec/registry, not from the manifest under test,
    so a hand-edited manifest cannot loosen its own rules.
    """
    b = []
    spec = cr_spec()
    ident = frozen_identity()
    life = co["lifecycle"]
    if not life["selftest_pass"]:
        b.append("co-runner self-test did not match the frozen golden digests")
    if not life["clean_exit"] or life.get("teardown_error") or life.get("returncode") != 0:
        b.append("co-runner lifecycle was not proven clean (exit status, teardown)")
    c = co["correctness"]
    samp = spec["correctness"]["verification_sample"]
    if c["sampling"] != {"every_k": samp["every_k"], "first_jobs": samp["first_jobs"]} \
            or c["min_verified_jobs"] != samp["min_verified_jobs"]:
        b.append("correctness sampling or minimum differs from the frozen spec")
    if c["mismatches"]:
        b.append(f"co-runner produced {c['mismatches']} digest(s) differing from the independent reference")
    if c["verified_jobs"] < samp["min_verified_jobs"]:
        b.append(f"only {c['verified_jobs']} co-runner jobs independently verified (< {samp['min_verified_jobs']})")
    if c["reference_impl_sha256"] != ident["reference_impl_sha256"]:
        b.append("independent reference differs from the committed reference.py")
    if co["source_sha256"] != ident["source_sha256"]:
        b.append("co-runner source differs from the committed cr1.c")
    if co["compiler_flags"] != ident["compiler_flags"]:
        b.append("co-runner build flags differ from the frozen flags")
    win = co["metrics"]["window"]
    want_win = spec["analysis_window"]
    if (win["warmup_s"], win["measure_s"]) != (want_win["warmup_s"], want_win["measure_s"]):
        b.append("co-runner analysis window differs from the frozen spec")
    if not win["covered"] or win["log_end_s"] < win["warmup_s"] + win["measure_s"]:
        b.append("co-runner was not active over the whole analysis window")
    acc = co["metrics"]["accounting"]
    if acc["completed"] == 0:
        b.append("co-runner completed no jobs in the window (idle or dead is a validity failure)")
    if any(w["completed"] == 0 for w in co["metrics"]["per_worker"]):
        b.append("a declared co-runner stream completed no jobs (stream missing or dead)")
    plc = co["placement"]
    reg = placements()["placements"][plc["id"]]
    if (plc["px4_cpus_expected"], plc["co_runner_cpus_expected"], plc["co_runner_nice_expected"]) != (
            reg["px4_cpus"], reg["co_runner_cpus"], reg["co_runner_nice"]):
        b.append("manifest placement expectations differ from placements.json")
    obs = plc["co_runner_observed"]
    online = obs.get("online_cpus")
    all_cpus = set(range(online)) if isinstance(online, int) else None
    want = parse_cpu_list(reg["co_runner_cpus"]) if reg["co_runner_cpus"] else all_cpus
    if want is None or set(obs.get("affinity") or []) != want:
        b.append(f"co-runner affinity {obs.get('affinity')} differs from the declared placement")
    if obs.get("nice") != reg["co_runner_nice"] or obs.get("policy") != reg["co_runner_policy"]:
        b.append("co-runner nice/policy differs from the declared placement")
    if co["colocated_with_flight_stack"]:
        sched = plc["px4_threads_observed"]
        px4_want = parse_cpu_list(reg["px4_cpus"]) if reg["px4_cpus"] else all_cpus
        if not sched or not sched.get("groups"):
            b.append("PX4 thread scheduling was not observed under the co-runner")
        elif px4_want is None or any(parse_cpu_list(g["cpus_allowed"]) != px4_want for g in sched["groups"]):
            b.append("PX4 threads are not confined as the declared placement requires")
    h = co["platform_health"]
    before, after = parse_throttled(h.get("throttled_before")), parse_throttled(h.get("throttled_after"))
    if before is None or after is None:
        b.append("Pi throttle state unavailable before or after the run")
    elif (after & ~before) or (after & THROTTLE_NOW_MASK) or (before & THROTTLE_NOW_MASK):
        b.append(f"Pi throttling/under-voltage flags changed or active (before {before:#x}, after {after:#x})")
    if co["spec_sha256"] != cr_spec_sha256():
        b.append("co-runner spec hash differs from the frozen cr1_spec.json")
    if co["workers"] != spec["demand_levels"][co["demand_level"]]["workers"]:
        b.append("co-runner worker count differs from its demand level")
    return b


def experiment_errors(m):
    """Structural-semantic consistency of the experiment block (cw-1.3.0)."""
    errs = []
    exp = m.get("experiment")
    if m["contract_version"] != CONTRACT:
        if exp is not None and m["contract_version"] not in ("cw-1.4.0", "cw-1.5.0"):
            errs.append("experiment block is only defined for cw-1.3.0, cw-1.4.0 and cw-1.5.0")
        return errs
    if exp is None:
        return ["cw-1.3.0 requires an experiment block"]
    cfg = exp["configuration"]
    if exp["matrix_id"] != load_matrix()["matrix_version"]:
        errs.append("experiment.matrix_id is not the frozen matrix")
    if m["platform"]["id"] != FLIGHT_PLATFORM[cfg]:
        errs.append(f"configuration {cfg} requires flight platform {FLIGHT_PLATFORM[cfg]}")
    co = exp.get("co_runner")
    if cfg in ("A", "B_ref"):
        if co is not None or exp.get("demand_level") is not None:
            errs.append(f"configuration {cfg} must not carry a co-runner or demand level")
        return errs
    if co is None:
        return errs + [f"configuration {cfg} requires a co-runner block"]
    if exp.get("demand_level") != co["demand_level"]:
        errs.append("experiment.demand_level differs from co_runner.demand_level")
    if co["placement"]["id"] != CO_RUNNER_PLACEMENT[cfg]:
        errs.append(f"configuration {cfg} requires placement {CO_RUNNER_PLACEMENT[cfg]}")
    if co["colocated_with_flight_stack"] != COLOCATED[cfg]:
        errs.append(f"configuration {cfg} requires colocated={COLOCATED[cfg]}")
    if co["placement"]["registry_sha256"] != placements_sha256():
        errs.append("placement registry hash differs from placements.json")
    if co["spec_version"] != cr_spec()["spec_version"] or co["id"] != cr_spec()["co_runner_id"]:
        errs.append("co-runner id/spec_version differs from the frozen spec")
    acc, pw = co["metrics"]["accounting"], co["metrics"]["per_worker"]
    if acc["released"] != acc["completed"] + acc["dropped"]:
        errs.append("co-runner accounting: released != completed + dropped")
    if (acc["released"], acc["completed"], acc["dropped"], acc["deadline_misses"]) != tuple(
            sum(p[k] for p in pw) for k in ("released", "completed", "dropped", "deadline_misses")):
        errs.append("co-runner accounting differs from the per-worker sums")
    if len(pw) != co["workers"]:
        errs.append("co-runner per_worker entries differ from the worker count")
    if acc["deadline_misses"] > acc["completed"]:
        errs.append("co-runner accounting: more deadline misses than completed jobs")
    if acc["released"]:
        want_fraction = acc["completed"] / acc["released"]
        want_miss = (acc["deadline_misses"] + acc["dropped"]) / acc["released"]
        if abs(acc["completion_fraction"] - want_fraction) > 1e-9 \
                or abs(acc["deadline_miss_fraction_of_released"] - want_miss) > 1e-9:
            errs.append("co-runner accounting fractions differ from the integer counts")
    win = co["metrics"]["window"]
    if win["covered"] != (win["log_end_s"] >= win["warmup_s"] + win["measure_s"]):
        errs.append("co-runner window.covered contradicts log_end_s")
    if co["metrics"]["metrics_version"] != crm.CR_METRICS_VERSION:
        errs.append("co-runner metrics_version unsupported")
    for name in ("response_time_ms", "execution_time_ms", "start_lateness_ms", "cpu_time_ms", "runnable_wait_ms"):
        d = co["metrics"].get(name)
        if d is not None:
            vals = [d[k] for k in ("min", "p50", "p95", "p99", "p99_9", "max")]
            if any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in vals) or vals != sorted(vals):
                errs.append(f"co-runner {name}: percentiles malformed or unordered")
    return errs


def eligibility_blockers_for_experiment(m):
    exp = m.get("experiment")
    if m["contract_version"] != CONTRACT or exp is None or exp.get("co_runner") is None:
        return []
    return ["co-runner: " + x for x in co_runner_blockers(exp["co_runner"])]
