"""Manifest for one armed virtual-plant run (TASK-035, ``rq4-manifest-1``).

The manifest binds the raw event log (SHA-256), the frozen scenario spec, the
plant config/implementation identity, the platform/PX4 build identity supplied
by the run orchestrator, the containment preflight result, the recomputed
metrics and the claim boundaries. ``verify_against_log`` recomputes the metrics
from the raw log and refuses any drift.
"""
import json
import math
import re

from common_pil import armed_spec
from common_pil.armed_events import load_armed_log
from common_pil.armed_metrics import METRICS_VERSION, extract_armed_metrics
from common_pil.manifest_rules import _FORBIDDEN_KEY, _walk
from common_pil.spec import canonical_sha256

MANIFEST_VERSION = "rq4-manifest-1"
SHA = re.compile(r"[0-9a-f]{64}")
REQUIRED_CLAIMS_NOT_MADE = {
    "free_flight", "physical_actuation", "sensor_to_actuator_latency", "statistical_performance",
    "airframe_equivalence", "disarmed_timing_is_control_quality",
}
PROVENANCE_TIERS = {"measured": {"V3"}, "synthetic_test_fixture": {"V1"}}


def build_armed_manifest(*, run_id, log, spec, provenance, evidence_tier, platform, px4, transport,
                         containment, params_observed=None, repo_commit=None, notes="",
                         source_artifacts=(), replay_command=None):
    metrics = extract_armed_metrics(log, spec)
    nm = metrics.pop("not_measured")
    gates = metrics.pop("gates")
    hdr = log.header
    return {
        "profile": "armed_virtual_plant",
        "manifest_version": MANIFEST_VERSION,
        "run_id": run_id,
        "data_provenance": provenance,
        "evidence_tier": evidence_tier,
        "platform": platform,
        "px4": px4,
        "scenario": {"id": spec["scenario"]["id"], "spec_sha256": armed_spec.armed_scenario_sha256(spec),
                     "spec_version": spec["spec_version"], "armed": True, "virtual_actuators_only": True,
                     "free_flight": False},
        "plant": {"model": spec["plant"]["model"], "config_overrides": spec["plant"]["config_overrides"],
                  "config_sha256": hdr["plant_config_sha256"],
                  "s1_implementation_sha256": hdr["plant_implementation_sha256"],
                  "armed_implementation_sha256": hdr["armed_implementation_sha256"]},
        "params": {"frozen_workload": spec["params"]["frozen_workload"],
                   "armed_additions": spec["params"]["armed_additions"], "observed": params_observed or {}},
        "transport": transport,
        "containment": containment,
        "identity": {"repo_commit": repo_commit, "metrics_version": METRICS_VERSION,
                     "log_schema": log.schema, "log_sha256": log.source_sha256, "log_name": log.source_name},
        "metrics": metrics,
        "gates": gates,
        "not_measured": nm,
        "claims_not_made": sorted(REQUIRED_CLAIMS_NOT_MADE),
        "source_artifacts": list(source_artifacts),
        "replay": {"command": replay_command or
                   f"python3 -m common_pil.armed_replay {log.source_name} --check-manifest manifest.json"},
        "notes": notes,
    }


def dumps(m):
    return json.dumps(m, indent=2, sort_keys=True, allow_nan=False) + "\n"


def validate_armed_manifest(m):
    """Return a list of problems (empty when the manifest is well formed and claim-hygienic)."""
    e = []
    need = ("profile", "manifest_version", "run_id", "data_provenance", "evidence_tier", "platform", "px4",
            "scenario", "plant", "params", "transport", "containment", "identity", "metrics", "gates",
            "not_measured", "claims_not_made", "source_artifacts", "replay")
    e += [f"missing {k}" for k in need if k not in m]
    if e:
        return e
    if m["profile"] != "armed_virtual_plant" or m["manifest_version"] != MANIFEST_VERSION:
        e.append("wrong profile or manifest_version")
    tiers = PROVENANCE_TIERS.get(m["data_provenance"])
    if tiers is None or m["evidence_tier"] not in tiers:
        e.append("provenance/evidence tier mismatch (measured needs V3; synthetic needs V1)")
    sc = m["scenario"]
    if sc.get("armed") is not True or sc.get("virtual_actuators_only") is not True or sc.get("free_flight") is not False:
        e.append("scenario must be armed, virtual-actuators-only, not free flight")
    for path, k in (("scenario.spec_sha256", sc.get("spec_sha256")), ("plant.config_sha256", m["plant"].get("config_sha256")),
                    ("identity.log_sha256", m["identity"].get("log_sha256"))):
        if not isinstance(k, str) or not SHA.fullmatch(k):
            e.append(f"{path} must be a SHA-256")
    if not REQUIRED_CLAIMS_NOT_MADE <= set(m["claims_not_made"]):
        e.append("claims_not_made incomplete")
    if m["data_provenance"] == "measured":
        c = m["containment"]
        if not (isinstance(c, dict) and c.get("passed") is True and c.get("preflight_sha256")):
            e.append("a measured run needs a passed containment preflight with its result hash")
        if not m["px4"].get("base_commit"):
            e.append("a measured run needs the PX4 build identity")
    for path, k, _ in _walk(m):
        if _FORBIDDEN_KEY.search(k) and not path.startswith("/not_measured"):
            e.append(f"forbidden latency-like metric key {path}")
    for path, k, v in _walk(m["metrics"]):
        if isinstance(v, float) and not math.isfinite(v):
            e.append(f"non-finite number at {path}")
    return e


def _close(a, b, rel=1e-9):
    if isinstance(a, dict) and isinstance(b, dict):
        return a.keys() == b.keys() and all(_close(a[k], b[k], rel) for k in a)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(_close(x, y, rel) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        return isinstance(a, (int, float)) and isinstance(b, (int, float)) and math.isclose(a, b, rel_tol=rel, abs_tol=1e-12)
    return a == b


def verify_against_log(m, log_path, spec=None):
    """Recompute metrics from the raw log; return a list of mismatches (empty = replay reproduces the manifest)."""
    spec = spec or armed_spec.load_armed_scenario()
    log = load_armed_log(log_path)
    problems = []
    if log.source_sha256 != m["identity"]["log_sha256"]:
        problems.append("raw log SHA-256 differs from the manifest")
    if armed_spec.armed_scenario_sha256(spec) != m["scenario"]["spec_sha256"]:
        problems.append("scenario spec differs from the manifest")
    fresh = extract_armed_metrics(log, spec)
    fresh.pop("not_measured")
    gates = fresh.pop("gates")
    fresh = json.loads(json.dumps(fresh, allow_nan=False))
    if not _close(fresh, m["metrics"]):
        problems.append("recomputed metrics differ from the manifest")
    if not _close(json.loads(json.dumps(gates)), m["gates"]):
        problems.append("recomputed gates differ from the manifest")
    return problems


def manifest_sha256(m):
    return canonical_sha256(m)
