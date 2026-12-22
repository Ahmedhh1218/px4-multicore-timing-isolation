"""Build a common-workload manifest from an event log."""
import json

from common_pil import spec as specmod
from common_pil.manifest_rules import LEGACY_CONTRACT_VERSION, REQUIRED_CLAIMS_NOT_MADE, eligibility_blockers
from common_pil.metrics import evaluate_gates, extract_metrics


def build_manifest(*, run_id, log, provenance, evidence_tier, platform, px4, workload_id, transport,
                   warmup_s=None, measure_s=None, allow_short=False, source_evidence=None,
                   repetition=(1, 1), source_artifacts=(), notes="", workload_params=None,
                   plant_config=None, contract_version=LEGACY_CONTRACT_VERSION, experiment=None):
    sp = specmod.load_scenario_for_contract(contract_version)
    sc = sp["scenario"]
    warmup_s = sc["warmup_s"] if warmup_s is None else warmup_s
    measure_s = sc["measure_s"] if measure_s is None else measure_s
    metrics = extract_metrics(log, warmup_s, measure_s, hil_sensor_hz=sc["hil_sensor_hz"],
                              exceedance_bounds_s=sp["gates"]["arrival_exceedance_bounds_s"],
                              allow_short=allow_short)
    nm = metrics.pop("not_measured")
    gates = evaluate_gates(metrics, sp["gates"])
    wl = sp["workloads"][workload_id]
    config_hash = specmod.plant_config_sha256(plant_config)
    if log.header and log.header.get("plant_config_sha256") != config_hash:
        raise ValueError("plant config differs from captured log header")
    m = {
        "profile": "common_workload",
        "contract_version": contract_version,
        "run_id": run_id,
        "data_provenance": provenance,
        "evidence_tier": evidence_tier,
        "platform": platform,
        "px4": px4,
        "workload": {"id": workload_id, "spec_sha256": specmod.workload_sha256(sp, workload_id),
                     "front_end": wl["front_end"], "params": workload_params or wl["params"]},
        "scenario": {"id": sc["id"], "spec_sha256": specmod.scenario_sha256(sp), "armed": sc["armed"],
                     "duration_s": sc["duration_s"], "warmup_s": warmup_s, "measure_s": measure_s,
                     "window_matches_spec": (warmup_s, measure_s) == (sc["warmup_s"], sc["measure_s"])},
        "plant": {"model": "stm32_pil_harness.hil_plant_dynamics.QuadrotorPlant",
                  "config_sha256": config_hash,
                  "implementation_sha256": (log.header or {}).get("plant_implementation_sha256")},
        "transport": transport,
        "repetition": {"index": repetition[0], "of": repetition[1]},
        "metrics": metrics,
        "gates": gates,
        "not_measured": nm,
        "claims_not_made": sorted(REQUIRED_CLAIMS_NOT_MADE),
        "source_artifacts": list(source_artifacts),
        "notes": notes,
    }
    if experiment is not None:
        m["experiment"] = experiment
    if source_evidence:
        m["source_evidence"] = source_evidence
    blockers = eligibility_blockers(m)
    m["comparison_eligibility"] = {"primary_comparative": not blockers, "blockers": blockers}
    return m


def dumps(m):
    return json.dumps(m, indent=2, sort_keys=True) + "\n"
