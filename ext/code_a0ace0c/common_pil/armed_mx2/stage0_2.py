"""A2-aware Stage-0 / Stage-1 gates for TASK-042 (plan §4; implementation review r1, M6).

`evaluate` (dry run) reuses the pinned `armed_stage0.evaluate`, which reads no scenario. `evaluate_stage1` is a
re-implementation of the pinned `armed_stage0.evaluate_stage1` gate for gate (G1.1-G1.10, same thresholds), except
that the scenario is the explicit, hash-locked A2 object passed in: no A1 file is ever loaded on the A2 path.
"""
import gzip
import json
from pathlib import Path

from common_pil import armed_stage0
from common_pil.armed_mx2 import live2

_gate = armed_stage0._gate  # pure helper: {"passed": bool, "detail": ...}


def evaluate(stage_dir, spec):
    live2.require_a2(spec)
    return armed_stage0.evaluate(stage_dir)


def evaluate_stage1(stage_dir, spec):
    live2.require_a2(spec)
    d = Path(stage_dir)
    summary = json.loads((d / "stage_summary.json").read_text())
    sg = summary.get("gates", {})
    report = json.loads((d / "preflight_report_input.json").read_text())
    checks = {c["id"]: c["passed"] for c in report.get("checks", [])}
    rs = json.loads((d / "live" / "run_summary.json").read_text())
    man = json.loads((d / "live" / "manifest.json").read_text())
    pr = summary.get("pi_result") or {}
    states = pr.get("states") or []
    g = {
        "G1.1_staged_tree_is_the_commit": _gate(sg.get("staged_tree_matches_commit"), summary.get("source_commit")),
        "G1.2_containment_with_armed_params": _gate(
            report.get("passed") and checks.get("armed_param_additions_applied") and checks.get("frozen_params_read_back")
            and "camera_trigger" in (report.get("inert_allowances_applied") or {}),
            {"failed": [k for k, v in checks.items() if not v]}),
        "G1.3_armed_live_check_with_token": _gate(sg.get("armed_live_check_passed"), "second check with the token exit 0"),
        "G1.4_mavlink_streams_configured": _gate(sg.get("mavlink_ready"), "every requested stream listed"),
        "G1.5_scenario_frozen": _gate(spec.get("status") == "FROZEN",
                                      {"scenario": spec["scenario"]["id"], "sha256": live2.A2_SHA256}),
        "G1.6_run_completed_manifest_valid": _gate(
            summary.get("armed_live_exit_code") == 0 and rs.get("outcome") == "completed" and not rs.get("armed_at_end")
            and rs.get("manifest_problems") == [] and not rs.get("manifest_error") and man["gates"].get("all_pass"),
            {"outcome": rs.get("outcome"), "armed_at_end": rs.get("armed_at_end"), "validity_gates": man["gates"]}),
        "G1.7_guard_refused_nothing": _gate(rs.get("guard_blocked") == [] and rs.get("arm_frames_sent", 0) >= 1,
                                            {"arm_frames_sent": rs.get("arm_frames_sent"), "blocked": rs.get("guard_blocked")}),
        "G1.8_no_failsafe_on_target": _gate(
            bool(states) and all(s.get("failsafe_no") and s.get("arm_state_known", True) for s in states)
            and man["metrics"]["vehicle"].get("failsafe_activations") == 0,
            {"target_samples": len(states), "failsafe_samples": sum(1 for s in states if not s.get("failsafe_no")),
             "failsafe_activations_host": man["metrics"]["vehicle"].get("failsafe_activations")}),
        "G1.9_clean_teardown_disarmed": _gate(
            pr.get("clean_exit") and pr.get("final_disarmed") and not pr.get("px4_running_after", True)
            and not pr.get("error") and not pr.get("teardown_error"),
            {k: pr.get(k) for k in ("clean_exit", "final_disarmed", "px4_running_after", "error", "teardown_error",
                                    "disarm_attempts")}),
        "G1.10_ulog_and_raw_log_copied": _gate(
            summary.get("pi_run_copied") and any((d / "pi_run").rglob("*.ulg")) and (d / "live" / rs["log"]).is_file(),
            sorted(str(p.relative_to(d)) for p in (d / "pi_run").rglob("*.ulg"))),
    }
    with gzip.open(d / "live" / rs["log"], "rt") as f:
        g["G1.10_ulog_and_raw_log_copied"]["detail"] = {"ulog": g["G1.10_ulog_and_raw_log_copied"]["detail"],
                                                        "raw_log_lines": sum(1 for _ in f)}
    return {"stage1_version": "mx2-stage1-1 (rq4-stage1-1 gates, scenario A2 passed explicitly)",
            "passed": all(v["passed"] for v in g.values()), "gates": g}
