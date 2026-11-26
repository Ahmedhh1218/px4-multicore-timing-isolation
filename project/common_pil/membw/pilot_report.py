#!/usr/bin/env python3
"""Mechanical PASS/FAIL report of the TASK-034 pilot gates (P1-P4).

V1 reads its preserved committed evidence. V2 inspects every scheduled raw attempt, validates each accepted manifest,
replays the raw co-runner log, recomputes the target-clock outcome from raw events, and binds the report to those runs
and the calibration/teardown files. It never tunes a threshold or promotes pilot data.
"""
import json
import hashlib
import statistics
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(REPO))

from common_pil.membw import experiment as mbx  # noqa: E402
from common_pil.membw import registry  # noqa: E402
from common_pil.membw import analysis as mb_analysis, replay, slots  # noqa: E402
from common_pil.manifest_rules import validate_manifest  # noqa: E402


def gate(status, **evidence):
    return {"status": "PASS" if status else "FAIL", **evidence}


def canonical(obj):
    """A JSON-round-tripped copy: every dict key becomes a string, exactly as it would be after being written and reloaded.

    A freshly computed report keys its per-block sub-dicts (`pc_minus_max_c0_per_block_ms`, `verified_pulse_counts_by_block`,
    ...) by the Python `int` block number; a report read back from a committed file has those same keys as JSON strings.
    Two reports that are the same document must compare equal regardless of which side has been through disk -- comparing
    the raw Python objects instead (as `==` alone does) reports every design's report as "different" the moment it has been
    written and reloaded once, which would make every use of `!=` below fail closed on every valid, unedited report.
    """
    return json.loads(json.dumps(obj, sort_keys=True))


def evaluate(manifests, rows, calibration, teardown, matrix_id="mb-1"):
    """Gate report for one pilot of one design version (mb-1: pilot v1 with PC; mb-2: pilot2 with PC2)."""
    m = registry.matrix(matrix_id)
    stage = m["stages"][registry.stage_by_role(matrix_id, "pilot")]
    pc_name = m.get("positive_control", "PC")
    blocks = stage.get("fixed_blocks", stage.get("max_blocks"))
    slots = blocks * len(stage["conditions"])
    out = {}
    # The v2 matrix requires a complete pilot, so its declared lifecycle gate must require all 12 slots.
    required = slots if matrix_id != "mb-1" else slots - 2
    out["P1_lifecycle"] = gate(len(manifests) >= required, valid_runs=len(manifests), slots=slots, required=required)
    # P2: victim probe evidence, then per-run manipulation checks
    victim = calibration["victim_probe_on_core0_with_2_co_runner_threads_on_cores_2_3"]
    probe_ok = all(v["bw_slowdown"] >= 1.10 and v["cpu_control_slowdown"] <= 1.03 for v in victim.values())
    bw = [x for x in manifests if x["experiment"]["condition"] == "BW"]
    cpu_like = [x for x in manifests if x["experiment"]["co_runner"]]
    bw_min = mbx.manipulation_gates(matrix_id, "BW")["bw_min_aggregate_GBps"]["2"]
    bw_ok = all(x["experiment"]["co_runner"]["metrics"]["stream_bandwidth_GBps"]["aggregate_mean"] >= bw_min for x in bw)
    cpu_ok = all(x["experiment"]["co_runner"]["metrics"]["cpu_demand"]["min_fraction"]
                 >= mbx.manipulation_gates(matrix_id, x["experiment"]["condition"])["cpu_demand_min_fraction_per_thread"] for x in cpu_like)
    out["P2_manipulation"] = gate(
        probe_ok and bw_ok and cpu_ok,
        victim_probe={k: {"bw_slowdown": v["bw_slowdown"], "cpu_control_slowdown": v["cpu_control_slowdown"]} for k, v in victim.items()},
        bw_min_GBps=bw_min, bw_delivered_GBps=[round(x["experiment"]["co_runner"]["metrics"]["stream_bandwidth_GBps"]["aggregate_mean"], 3) for x in bw],
        min_cpu_fraction_over_all_load_runs=min(x["experiment"]["co_runner"]["metrics"]["cpu_demand"]["min_fraction"] for x in cpu_like))
    # P3: instrument adequacy
    c0 = sorted(r["p99_9_ms"] for r in rows if r["condition"] == "C0")
    pc = {r["block"]: r["p99_9_ms"] for r in rows if r["condition"] == pc_name}
    sd = statistics.stdev(c0) if len(c0) > 1 else None
    per_block = {b: v - max(c0) for b, v in sorted(pc.items())}
    defects = [int(r.get("target_time_defects", r["backward_steps"])) for r in rows]
    out["P3a_target_timestamps_monotonic"] = gate(all(d == 0 for d in defects), backward_steps=[r["backward_steps"] for r in rows])
    out["P3b_c0_between_run_sd"] = gate(sd is not None and sd <= 0.5, sd_ms=sd, limit_ms=0.5, c0_values_ms=c0)
    pulse_ok = True
    pulse_counts = {}
    pulse_effect = {}
    if matrix_id == "mb-4":
        from common_pil.positive_control import verify_record
        pulse_runs = [x for x in manifests if x["experiment"]["condition"] == pc_name]
        pulse_counts = {x["experiment"]["block"]: len((x["experiment"]["platform"].get("positive_control") or {}).get("pulses", []))
                        for x in pulse_runs}
        pulse_ok = len(pulse_runs) == blocks and all(
            verify_record(x["experiment"]["platform"].get("positive_control")) for x in pulse_runs)
        # The pulse record is the supervisor's own account; the target-clock stream must independently show the stalls:
        # at least 90 % as many intervals of >= 15 ms as recorded pulses (C0/CPU/BW runs have a few dozen at most).
        for r in rows:
            if r["condition"] == pc_name:
                stalls = round(r["frac_gt_15ms"] * r["n_intervals"]) if "frac_gt_15ms" in r and "n_intervals" in r else None
                need = 0.9 * pulse_counts.get(r["block"], 0)
                pulse_effect[r["block"]] = {"target_intervals_ge_15ms": stalls, "required": need,
                                            "seen": stalls is not None and stalls >= need > 0}
        pulse_ok = pulse_ok and len(pulse_effect) == blocks and all(v["seen"] for v in pulse_effect.values())
    # The pulse cross-check is mb-4 (PC3) only; mb-1/mb-2/mb-3's P3c gate must keep the exact shape their committed,
    # immutable reports were written with, so a fresh recompute of an OLD design's report is still byte-for-byte
    # reproducible and never spuriously "differs from the bound, replay-verified pilot evidence" (see require_verified_pilot).
    pulse_fields = {"pulse_record_valid": pulse_ok, "verified_pulse_counts_by_block": pulse_counts,
                    "target_clock_stalls_vs_pulses_by_block": pulse_effect} if matrix_id == "mb-4" else {}
    out["P3c_positive_control_detectable"] = gate(
        bool(per_block) and pulse_ok and all(v >= 1.0 for v in per_block.values()),
        rule=f"every {pc_name} run must exceed the largest C0 value of the same pilot by >= 1 ms", positive_control=pc_name,
        pc_minus_max_c0_per_block_ms=per_block, pc_values_ms=pc, max_c0_ms=max(c0), threshold_ms=1.0,
        **pulse_fields,
        note=("PC = 3 unpinned compute threads" if matrix_id == "mb-1" else
              "PC3 = supervised 20 ms owned-process pauses" if matrix_id == "mb-4" else
              "PC2 = the compute-matched threads pinned to PX4's own cores 0-1"))
    # P4: platform
    def clean(x):
        p = x["experiment"]["platform"]
        return (mbx.parse_throttled(p["throttled_before"]) == 0 and mbx.parse_throttled(p["throttled_after"]) == 0
                and p["quiet_gate"] and p["quiet_gate"]["quiet"] and p["temp_c_before"] <= m["run_hygiene"]["pi_pre_run_temp_max_c"]
                and p["px4_threads_observed"] and all(g["policy"] == 0 for g in p["px4_threads_observed"]["groups"]))
    out["P4_platform"] = gate(
        all(clean(x) for x in manifests) and teardown["pi_processes"] == {"px4": 0, "mb1": 0, "cr1": 0} and teardown["vcgencmd_get_throttled"] == "0x0",
        runs_clean=sum(1 for x in manifests if clean(x)), runs=len(manifests), teardown=teardown["pi_processes"],
        kernels=sorted({x["experiment"]["platform"]["kernel"] for x in manifests}),
        caveat="passes the declared per-run checks; it is not evidence that the earlier abrupt reset is understood or will not recur")
    out["overall"] = {"pilot_passes": all(v["status"] == "PASS" for k, v in out.items() if k != "overall"),
                      "failed_gates": [k for k, v in out.items() if k != "overall" and v["status"] == "FAIL"],
                      "consequence_as_declared": m["pilot_gates"]["on_failure"], "design": matrix_id}
    return out


def verified_report(runs_dir, calibration_path, teardown_path, matrix_id="mb-2"):
    """Build the pilot gate from the exact accepted raw runs, not separately supplied CSV and manifests."""
    runs_dir = Path(runs_dir)
    stage = registry.stage_by_role(matrix_id, "pilot")
    state = slots.inspect_stage(runs_dir, matrix_id, stage, validate_manifest, runs_dir / f"attempts_{stage}.json")
    if not state["complete"]:
        raise slots.SlotError(f"{stage} has incomplete blocks {state['incomplete_blocks']}")
    manifests, rows, identities = [], [], []
    for s in state["slots"]:
        manifest, run_dir = s["manifest"], s["dir"]
        diffs = replay.replay(manifest, run_dir)
        if diffs:
            raise slots.SlotError(f"{run_dir.name}: raw-log replay failed: {diffs[:2]}")
        row = mb_analysis.run_outcomes(manifest, run_dir)
        if not row["manifest_consistent"]:
            raise slots.SlotError(f"{run_dir.name}: primary outcome does not match the raw event log")
        manifests.append(manifest)
        rows.append(row)
        identities.append({"run_id": manifest["run_id"], "manifest_sha256": hashlib.sha256(
            (run_dir / "manifest.json").read_bytes()).hexdigest()})
    if len({item["run_id"] for item in identities}) != len(identities):
        raise slots.SlotError(f"{stage} has duplicate run_id values across accepted slots")
    cal_path, td_path = Path(calibration_path), Path(teardown_path)
    report = evaluate(manifests, rows, json.loads(cal_path.read_text()), json.loads(td_path.read_text()), matrix_id)
    report["source"] = {"design_sha256": registry.matrix_sha256(matrix_id), "raw_log_replay_verified": True,
                        "accepted_runs": len(rows), "accepted_run_identities": sorted(identities, key=lambda x: x["run_id"]),
                        "calibration_sha256": hashlib.sha256(cal_path.read_bytes()).hexdigest(),
                        "teardown_sha256": hashlib.sha256(td_path.read_bytes()).hexdigest()}
    return report


def verified_v2_report(runs_dir, calibration_path, teardown_path):
    return verified_report(runs_dir, calibration_path, teardown_path, "mb-2")


def main():
    import argparse
    import csv
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--design", choices=tuple(registry.VERSIONS), default="mb-1")
    ap.add_argument("--runs-dir", default=str(REPO / "evidence/runs/task034"),
                    help="v2 raw attempts; all accepted runs are replayed before gates are calculated")
    args = ap.parse_args()
    base = REPO / "evidence/task034"
    sub = "pilot" if args.design == "mb-1" else f"pilot_v{args.design.split('-')[1]}"
    if args.design != "mb-1":
        try:
            report = verified_report(args.runs_dir, base / "calibration_summary.json", base / sub / "teardown_check.json", args.design)
        except (slots.SlotError, OSError, ValueError, KeyError) as exc:
            print(f"REFUSED (pilot evidence is not bound and replay-verified): {exc}", file=sys.stderr)
            return 4
    else:
        manifests = [json.loads(p.read_text()) for p in sorted((base / sub / "manifests").glob("*.json"))]
        analysis_file = json.loads((base / sub / "analysis.json").read_text())
        with open(base / sub / "per_run.csv") as fh:
            rows = [{**r, "p99_9_ms": float(r["p99_9_ms"]), "backward_steps": int(r["backward_steps"]), "block": int(r["block"])}
                    for r in csv.DictReader(fh)]
        cal = json.loads((base / "calibration_summary.json").read_text())
        td = json.loads((base / sub / "teardown_check.json").read_text())
        report = evaluate(manifests, rows, cal, td, args.design)
        report["source"] = {"accepted_runs": analysis_file["accepted_runs"],
                            "not_accepted_attempts": analysis_file.get("attempts_not_accepted"),
                            "rejection_by_condition": analysis_file.get("rejection_by_condition")}
    target = base / sub / "gate_report.json"
    if target.exists():  # a committed gate report is a result; it is never overwritten
        if args.design != "mb-1" and json.loads(target.read_text()) != canonical(report):
            print(f"REFUSED: {target} differs from the bound, replay-verified pilot evidence", file=sys.stderr)
            return 4
        print(f"{target} exists and is immutable; printing the recomputed report instead", file=sys.stderr)
        print(json.dumps(report, indent=2, sort_keys=True))
    else:
        target.write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
    for k, v in report.items():
        if isinstance(v, dict) and "status" in v:
            print(f"{k}: {v['status']}")
    print("pilot passes:", report["overall"]["pilot_passes"], "| failed:", report["overall"]["failed_gates"])
    return 0 if report["overall"]["pilot_passes"] else 3


if __name__ == "__main__":
    sys.exit(main())
