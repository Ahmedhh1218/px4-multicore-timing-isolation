"""Semantic rules for common-workload manifests (cw-1.1.0 and cw-1.2.0).

JSON Schema (schemas/common_workload_manifest.schema.json) checks shape.
Everything here is what a schema cannot express: claim hygiene, provenance
vs evidence-tier consistency, eligibility for primary comparison, and
consistency of numbers. Used by scripts/validate_common_workload_manifest.py,
the builder and the comparator, so the rules exist exactly once.
"""
import re
import math
import json
from pathlib import Path
from functools import lru_cache

WINDOW_EPS_S = 1e-6  # plan 44.11: floating-point tolerance of the window-bound identity (1 microsecond)


def window_bounds_consistent(w):
    """effective_start_s == warmup_s and effective_end_s == min(warmup_s + measure_s, log_duration_s), to WINDOW_EPS_S.
    Plan 44.11: the bounds are computed as (t_ref + x) - t_ref in floating point; at a large monotonic t_ref the round
    trip differs from x by a few ulp (2.9e-11 s at t_ref ~2.6e5 s), which an exact comparison wrongly rejected."""
    expected_end = min(w["warmup_s"] + w["measure_s"], w["log_duration_s"])
    return abs(w["effective_start_s"] - w["warmup_s"]) <= WINDOW_EPS_S \
        and abs(w["effective_end_s"] - expected_end) <= WINDOW_EPS_S

from common_pil import spec as specmod
from common_pil.metrics import evaluate_gates, nominal_estimator_ready, METRICS_VERSION, METRICS_VERSION_3
from common_pil import experiment
from common_pil.membw import experiment as mb_experiment

LEGACY_CONTRACT_VERSION = "cw-1.1.0"
CONTRACT_VERSION = "cw-1.2.0"
SHARED_CONTRACT_VERSION = "cw-1.3.0"  # TASK-029: cw-1.2.0 flight side plus the experiment block
MEMBW_CONTRACT_VERSION = "cw-1.4.0"  # TASK-034: cw-1.2.0 flight side plus the memory-bandwidth experiment block
SEQUENCE_CONTRACT_VERSION = "cw-1.5.0"  # TASK-034 design mb-3: cw-1.4.0 plus reorder-tolerant sequence integrity (cw-events-3, cw-metrics-1.2.0)
SUPPORTED_CONTRACT_VERSIONS = (LEGACY_CONTRACT_VERSION, CONTRACT_VERSION, SHARED_CONTRACT_VERSION, MEMBW_CONTRACT_VERSION,
                               SEQUENCE_CONTRACT_VERSION)
# contract -> (metrics_version, log schema) it may carry; sequence integrity is defined only for cw-1.5.0 and is mandatory there
METRICS_FOR_CONTRACT = {SEQUENCE_CONTRACT_VERSION: (METRICS_VERSION_3, "cw-events-3")}

REQUIRED_NOT_MEASURED = {"sensor_to_actuator_latency"}
REQUIRED_CLAIMS_NOT_MADE = {
    "sensor_to_actuator_latency", "control_quality", "free_flight", "physical_actuation",
}
# Any metric key naming a sensor/actuator latency is refused: without a
# source-verified correlation mechanism such a number would be a guess.
_FORBIDDEN_KEY = re.compile(r"(sensor.*actuator|actuator.*sensor|round.?trip|end.?to.?end|control.?loop).*latency|latency.*(sensor|actuator)", re.I)
DIRECT_PATHS = ("direct_serial", "direct_lan")
DIST_ORDER = ("min", "p50", "p95", "p99", "p99_9", "max")


@lru_cache(maxsize=1)
def _schema_validator():
    import jsonschema
    path = Path(__file__).resolve().parent.parent / "schemas/common_workload_manifest.schema.json"
    return jsonschema.Draft7Validator(json.loads(path.read_text(encoding="utf-8")))


def validate_manifest(m):
    errors = [f"schema: {'/'.join(map(str, e.path)) or '<root>'}: {e.message}"
              for e in _schema_validator().iter_errors(m)]
    return errors or validate_semantics(m)


def _walk(obj, path=""):
    if isinstance(obj, dict):
        for k, v in obj.items():
            yield f"{path}/{k}", k, v
            yield from _walk(v, f"{path}/{k}")
    elif isinstance(obj, list):
        for i, v in enumerate(obj):
            yield from _walk(v, f"{path}[{i}]")


def sequence_integrity_blockers(m):
    """cw-1.5.0: the sequence-integrity rules of design mb-3 (common_pil/membw/mb_matrix_v3.json `sequence_integrity`).

    Fail-closed: a missing block, an unclosed log or any counter that is not exactly zero blocks the run. Reordered late
    arrivals and shared values of distinct messages are benign only when explained by the two-sender race and when the
    manifest carries target evidence of a single MAVLink instance (checked in the experiment platform rules).
    """
    si = m["metrics"]["host_observed"].get("sequence_integrity")
    if not isinstance(si, dict):
        return ["sequence integrity block is missing (cw-1.5.0 requires cw-events-3 instrumentation)"]
    if si.get("closed") is not True:
        return ["sequence tracker was not closed: pending gaps may have been dropped"]
    if si.get("tracker") != {"tracker": "rt-1", "horizon_s": 0.5}:
        return [f"sequence tracker identity {si.get('tracker')!r} is not the declared rt-1 / 0.5 s"]
    w = si["in_window"]
    b = []
    for key, text in (("byte_identical_duplicates", "byte-identical duplicate datagram(s)"),
                      ("unresolved_backward", "unresolved backward sequence value(s)"),
                      ("unexplained_by_two_sender_race", "sequence event(s) not explained by the two-sender race")):
        if w[key]:
            b.append(f"{w[key]} {text} in the window")
    if w["lost_values"] or si["outside_window_not_gated"]["lost_values"]:
        b.append(f"lost MAVLink sequence values ({w['lost_values']} in window, {si['outside_window_not_gated']['lost_values']} outside)")
    for key in ("byte_identical_duplicates", "unresolved_backward", "unexplained_by_two_sender_race"):
        if si["outside_window_not_gated"][key]:
            b.append(f"{si['outside_window_not_gated'][key]} {key} outside the window (a whole-log rule)")
    tgt = m["metrics"]["target_reported"].get("target_actuator_output_interval", {})
    if tgt.get("duplicate_target_timestamps", 0):
        b.append("duplicate target time_usec stamps among actuator frames")
    if tgt.get("unexplained_inversions", 1):   # absent = not computed = blocked
        b.append("target time_usec steps backwards more often than late-arriving actuator frames explain")
    return b


def eligibility_blockers(m):
    """Reasons this single run cannot be a *primary* comparative result."""
    b = []
    if m["data_provenance"] != "measured":
        b.append(f"data_provenance={m['data_provenance']} (only freshly measured runs are primary)")
    if m["evidence_tier"] not in ("V3", "V4"):
        b.append(f"evidence_tier={m['evidence_tier']} (primary results need V3 or V4)")
    t = m["transport"]
    if t["path_class"] not in DIRECT_PATHS:
        b.append(f"transport.path_class={t['path_class']} (primary timing results need a direct path; "
                 "ssh_tunnel/loopback are bring-up or test only)")
    elif t["path_class"] == "direct_lan":
        ne = t.get("network_evidence") or {}
        if not ne.get("pi_to_host_reachability_verified"):
            b.append("direct_lan without network_evidence.pi_to_host_reachability_verified")
    if m["px4"]["lockstep"]:
        b.append("px4.lockstep=true (lockstep time is not wall-clock timing)")
    if m["workload"]["front_end"] != "mavlink_receiver_hitl":
        b.append(f"workload.front_end={m['workload']['front_end']} (primary path is mavlink_receiver_hitl)")
    if t.get("bring_up_only"):
        b.append("transport.bring_up_only=true")
    if m.get("contract_version") == SEQUENCE_CONTRACT_VERSION:
        b.extend(sequence_integrity_blockers(m))
    elif m["metrics"]["host_observed"].get("inbound_frame_loss", {}).get("sequence_anomalies", 0):
        b.append("inbound sequence anomalies make ordering or target continuity ambiguous")
    if m["px4"]["instrumentation"] != "none":
        b.append(f"px4.instrumentation={m['px4']['instrumentation']} (diagnostic hooks add target load)")
    if not m["plant"].get("implementation_sha256"):
        b.append("plant implementation identity unavailable")
    if not nominal_estimator_ready(m["metrics"]):
        b.append("nominal estimator convergence/telemetry coverage insufficient")
    build = m["px4"].get("build_evidence") or {}
    if not (build.get("base_checkout_clean") and build.get("patch_membership_verified")
            and re.fullmatch(r"[0-9a-f]{64}", build.get("artifact_sha256", ""))
            and build.get("reference")):
        b.append("px4.build_evidence missing clean-base, verified patches and exact artifact hash")
    if not m["gates"].get("all_pass"):
        b.append("protocol validity gates did not all pass")
    if m["metrics"]["window"]["truncated"]:
        b.append("metric window truncated")
    b.extend(experiment.eligibility_blockers_for_experiment(m))
    b.extend(mb_experiment.eligibility_blockers_for_experiment(m))
    sc = m["scenario"]
    if not sc.get("window_matches_spec", False):
        b.append("analysis window differs from the frozen scenario spec")
    return b


def _check_dist(name, d, errs):
    if not isinstance(d, dict) or "p50" not in d:  # only distribution summaries; exceedance dicts also have "count"
        return
    if type(d.get("count")) is not int or d["count"] < 1:
        errs.append(f"{name}: distribution without a positive count")
    vals = [d[k] for k in DIST_ORDER if k in d]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in vals):
        errs.append(f"{name}: percentiles must be finite numbers")
        return
    if any(b < a for a, b in zip(vals, vals[1:])):
        errs.append(f"{name}: percentiles not ordered {DIST_ORDER}: {vals}")


def validate_semantics(m):
    errs = []
    if m.get("contract_version") not in SUPPORTED_CONTRACT_VERSIONS:
        return ["unsupported contract_version"]
    want_metrics, want_log = METRICS_FOR_CONTRACT.get(m["contract_version"], (METRICS_VERSION, None))
    if m["metrics"]["metrics_version"] != want_metrics:
        errs.append("unsupported metrics.metrics_version")
    if want_log is not None and m["metrics"].get("log_schema") != want_log:
        errs.append(f"{m['contract_version']} requires log_schema {want_log}")
    if want_log is None and m["metrics"].get("log_schema") == "cw-events-3":
        errs.append("cw-events-3 logs are only defined for cw-1.5.0")
    for path, key, val in _walk(m):
        if isinstance(val, float) and not math.isfinite(val):
            errs.append(f"{path}: nonfinite number")
    if errs:
        return errs
    for path, key, val in _walk(m.get("metrics", {})):
        if _FORBIDDEN_KEY.search(key):
            errs.append(f"metrics{path}: forbidden latency metric name {key!r} (no verified correlation mechanism)")
        if isinstance(val, dict):
            _check_dist(f"metrics{path}", val, errs)
    nm = {x["metric"] for x in m.get("not_measured", [])}
    for req in sorted(REQUIRED_NOT_MEASURED - nm):
        errs.append(f"not_measured must list {req}")
    for req in sorted(REQUIRED_CLAIMS_NOT_MADE - set(m.get("claims_not_made", []))):
        errs.append(f"claims_not_made must include {req}")

    errs.extend(experiment.experiment_errors(m))
    errs.extend(mb_experiment.experiment_errors(m))
    prov, tier = m["data_provenance"], m["evidence_tier"]
    if prov == "measured" and tier not in ("V3", "V4"):
        errs.append("measured runs on the target must be tier V3 or V4")
    if prov in ("replayed_preserved_evidence", "synthetic_test_fixture"):
        if tier != "V1":
            errs.append(f"{prov} must be evidence_tier V1 (host replay/test), not {tier}")
        if prov == "replayed_preserved_evidence" and not m.get("source_evidence"):
            errs.append("replayed_preserved_evidence requires source_evidence (origin tier, reference, sha256)")
        if prov == "synthetic_test_fixture" and not m["platform"]["id"].startswith("synthetic"):
            errs.append("synthetic_test_fixture must use a platform.id starting with 'synthetic'")
    if m["comparison_eligibility"]["primary_comparative"] and prov != "measured":
        errs.append("primary_comparative may not be true for non-measured provenance")

    t = m["transport"]
    if t["path_class"] == "ssh_tunnel" and not t.get("bring_up_only"):
        errs.append("ssh_tunnel transports must be flagged bring_up_only")
    blockers = eligibility_blockers(m)
    declared = m["comparison_eligibility"]
    if declared["primary_comparative"] != (not blockers):
        errs.append(f"comparison_eligibility.primary_comparative={declared['primary_comparative']} "
                    f"contradicts recomputed blockers {blockers}")
    if set(declared.get("blockers", [])) != set(blockers):
        errs.append("comparison_eligibility.blockers differ from the recomputed list")

    sc = m["scenario"]
    sp = specmod.load_scenario_for_contract(m["contract_version"])
    expected_sc = sp["scenario"]
    for stream, key in (("sensor", "hil_sensor_hz"), ("gps", "hil_gps_hz"),
                        ("heartbeat", "heartbeat_hz")):
        if m["metrics"]["plant_validity"]["input_streams"][stream]["configured_hz"] != expected_sc[key]:
            errs.append(f"input stream {stream} configured_hz differs from frozen spec")
    for k in ("id", "armed", "duration_s"):
        if sc[k] != expected_sc[k]:
            errs.append(f"scenario.{k} differs from the frozen spec")
    wl = m["workload"]
    expected_wl = sp["workloads"].get(wl["id"])
    if expected_wl is None:
        errs.append("workload.id is not in the frozen spec")
    else:
        if wl["spec_sha256"] != specmod.workload_sha256(sp, wl["id"]):
            errs.append("workload.spec_sha256 differs from the frozen spec")
        if wl["params"] != expected_wl["params"]:
            errs.append("workload.params differ from the frozen spec")
        if m["px4"]["base_commit"] != expected_wl["px4_base_commit"]:
            errs.append("px4.base_commit differs from workload spec")
        if set(m["px4"]["common_patch_set"]) != set(expected_wl["common_patch_set"]):
            errs.append("px4.common_patch_set differs from workload spec")
    try:
        recomputed = evaluate_gates(m["metrics"], sp["gates"])
        if m["gates"] != recomputed:
            errs.append("gates differ from recomputed metric validity gates")
        w = m["metrics"]["window"]
        if (sc["warmup_s"], sc["measure_s"]) != (w["warmup_s"], w["measure_s"]):
            errs.append("scenario window differs from metrics.window")
        if not window_bounds_consistent(w):
            errs.append("metrics.window effective bounds are inconsistent")
        if w["truncated"] != (w["log_duration_s"] < w["warmup_s"] + w["measure_s"] - 0.5):
            errs.append("metrics.window.truncated contradicts log_duration_s")
    except (KeyError, TypeError, ValueError):
        errs.append("gates/window cannot be recomputed: missing or malformed metrics")
    t = m["transport"]
    if t["kind"] == "serial" and t["path_class"] != "direct_serial":
        errs.append("transport: serial requires direct_serial")
    if t["kind"] != "serial" and t["path_class"] == "direct_serial":
        errs.append("transport: direct_serial requires serial")
    if t["kind"] == "memory" and t["path_class"] != "loopback":
        errs.append("transport: memory requires loopback")
    if t["path_class"] == "direct_lan" and t.get("remote_is_loopback"):
        errs.append("transport: direct_lan cannot have a loopback remote")
    cur = specmod.scenario_sha256(sp)
    if sc["spec_sha256"] != cur:
        errs.append("scenario.spec_sha256 does not match common_pil/scenario_s1.json "
                    "(the scenario is frozen; a change needs a new scenario id)")
    if sc["window_matches_spec"]:
        spec = sp["scenario"]
        w = m["metrics"]["window"]
        if (w["warmup_s"], w["measure_s"]) != (spec["warmup_s"], spec["measure_s"]):
            errs.append("scenario.window_matches_spec=true but the metric window differs from the spec")
    elif (sc["warmup_s"], sc["measure_s"]) == (expected_sc["warmup_s"], expected_sc["measure_s"]):
        errs.append("scenario.window_matches_spec=false but the window matches the frozen spec")

    lock = m["metrics"]["target_reported"].get("lockstep_flag", {})
    if lock.get("available") and lock.get("lockstep_bit_set") and not m["px4"]["lockstep"]:
        errs.append("target reported the lockstep flag but px4.lockstep=false")
    return errs
