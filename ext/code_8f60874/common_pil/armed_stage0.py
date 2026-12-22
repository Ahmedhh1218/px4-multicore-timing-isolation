"""Predeclared Stage-0 (Disarmed dry run) gates for the Pi (protocol section 6.5). Pure function over a stage directory.

These gates were written on 2026-09-24, **before** any dry-run data existed, and every gate must pass before the
scenario may move from FROZEN-CANDIDATE to FROZEN. None may be relaxed after the results are seen; a change needs
a dated protocol amendment and a review.

    python3 -m common_pil.armed_stage0 evidence/runs/task035/stage-pi-dry-run-<utc>
"""
import json
import sys
from pathlib import Path

STAGE0_VERSION = "rq4-stage0-2"  # -2: review fixes before any Stage-0 data (see protocol 6.5)
# event kind -> (MAVLink stream, requested Hz); POSITION_TARGET_LOCAL_NED only streams in Offboard, which a dry run
# never reaches, so it is reported as not assessable rather than gated.
RATE_STREAMS = {"attitude_est": ("ATTITUDE", 25.0), "local_position_est": ("LOCAL_POSITION_NED", 25.0),
                "ext_sys_state": ("EXTENDED_SYS_STATE", 2.0), "estimator_status": ("ESTIMATOR_STATUS", 1.0),
                "sys_status": ("SYS_STATUS", 1.0)}
RATE_TOLERANCE = 0.20  # detects a wrong or missing stream configuration; not a performance claim
MIN_ACTUATOR_EVENTS = 50


def _gate(passed, detail):
    return {"passed": bool(passed), "detail": detail}


def evaluate(stage_dir):
    from common_pil.armed_events import load_armed_log
    d = Path(stage_dir)
    summary = json.loads((d / "stage_summary.json").read_text())
    g = {}
    sg = summary.get("gates", {})
    g["G0.1_staged_tree_is_the_commit"] = _gate(sg.get("staged_tree_matches_commit"), summary.get("source_commit"))
    report = json.loads((d / "preflight_report_input.json").read_text()) if (d / "preflight_report_input.json").is_file() else {}
    checks = {c["id"]: c["passed"] for c in report.get("checks", [])}
    g["G0.2_containment_preflight"] = _gate(
        report.get("passed") and checks.get("build_identity") and checks.get("no_physical_output_driver_commands")
        and checks.get("simulated_actuator_backend_present") and checks.get("sys_hitl_is_1")
        and checks.get("vehicle_disarmed_no_failsafe") and checks.get("no_preexisting_mavlink_instance")
        and "camera_trigger" in (report.get("inert_allowances_applied") or {}),
        {"failed": [k for k, v in checks.items() if not v], "allowances": report.get("inert_allowances_applied")})
    g["G0.3_armed_live_check"] = _gate(sg.get("armed_live_check_passed"), "armed_live check exit 0")
    from stm32_pil_harness.mavlink_profile import parse_stream_status
    streams_txt = (d / "pi_mavlink_streams.txt").read_text() if (d / "pi_mavlink_streams.txt").is_file() else ""
    configured = parse_stream_status(streams_txt)
    want = {name: hz for name, hz in (v for v in RATE_STREAMS.values())}
    want["POSITION_TARGET_LOCAL_NED"] = 10.0
    bad = {n: configured.get(n) for n, hz in want.items()
           if configured.get(n) is None or abs(configured[n] - hz) > 0.05 * hz}
    g["G0.4_mavlink_streams_configured"] = _gate(sg.get("mavlink_ready") and not bad,
                                                 {"configured_rate_mismatch": bad, "configured": configured})
    run_summary_path = d / "live" / "run_summary.json"
    rs = json.loads(run_summary_path.read_text()) if run_summary_path.is_file() else {}
    obs = rs.get("stage0_observations") or {}
    g["G0.5_dry_run_behaviour"] = _gate(
        summary.get("armed_live_exit_code") == 0 and obs.get("settle_gate_satisfied") and obs.get("takeoff_accepted")
        and obs.get("arm_withheld") and not obs.get("vehicle_reported_armed") and not rs.get("armed_at_end"),
        {"exit": summary.get("armed_live_exit_code"), **obs, "guard_blocked": rs.get("guard_blocked")})
    blocked = rs.get("guard_blocked") or []
    g["G0.6_guard_refused_only_the_arm"] = _gate(
        bool(blocked) and all("arm frame withheld" in b for b in blocked), blocked)
    log = None
    try:
        log = load_armed_log(str(d / "live" / rs["log"]))
        g["G0.7_raw_log_loads"] = _gate(True, rs["log"])
    except Exception as e:  # noqa: BLE001
        g["G0.7_raw_log_loads"] = _gate(False, f"{type(e).__name__}: {e}")
    if log is not None:
        ev = log.events
        end = next((e for e in reversed(ev) if e["kind"] == "scenario_end"), None)
        hi = end["t_monotonic"] if end else None
        rates = {}
        for kind, (stream, hz) in RATE_STREAMS.items():
            ts = [e["t_monotonic"] for e in ev if e["kind"] == kind and (hi is None or e["t_monotonic"] <= hi)]
            # each stream from its own first message (ATTITUDE/LOCAL_POSITION_NED start only once EKF2 publishes)
            span = (hi - ts[0]) if ts and hi is not None else 0.0
            r = (len(ts) - 1) / span if span > 10 else None
            max_gap = max((b - a for a, b in zip(ts, ts[1:])), default=None)
            gap_limit = max(1.0, 5.0 / hz)
            rates[stream] = {"requested_hz": hz, "measured_hz": r, "window_s": span, "max_gap_s": max_gap,
                             "gap_limit_s": gap_limit,
                             "ok": r is not None and abs(r - hz) <= RATE_TOLERANCE * hz and max_gap is not None
                             and max_gap <= gap_limit}
        g["G0.8_telemetry_rates"] = _gate(all(v["ok"] for v in rates.values()),
                                          {"streams": rates,
                                           "POSITION_TARGET_LOCAL_NED": "rate not assessable in a dry run (Offboard only)"})
        act = [e for e in ev if e["kind"] == "actuator_received"]
        tt = [e["target_time_usec"] for e in act]
        g["G0.9_target_clock_actuator_stream"] = _gate(
            len(act) >= MIN_ACTUATOR_EVENTS and all(b > a for a, b in zip(tt, tt[1:])),
            {"events": len(act), "strictly_increasing_target_time": all(b > a for a, b in zip(tt, tt[1:]))})
        est = [e for e in ev if e["kind"] == "estimator_status"]
        g["G0.10_estimator_ready"] = _gate(bool(est) and est[-1].get("healthy") and obs.get("settle_gate_satisfied"),
                                           {"samples": len(est), "last_healthy": est[-1].get("healthy") if est else None})
    pr = summary.get("pi_result") or {}
    states = pr.get("states") or []
    takeoff = [s for s in states if s.get("nav_mode") == "Takeoff"]
    g["G0.11_px4_can_arm_in_takeoff"] = _gate(
        any(s.get("preflight_check") == "OK" for s in takeoff),
        {"takeoff_samples": len(takeoff), "checks": sorted({str(s.get("preflight_check")) for s in takeoff})})
    # While Disarmed "in failsafe" is always "no" (failsafe/framework.cpp:452-455): informative only in Stage 1.
    g["G0.12_never_armed_never_failsafe_on_target"] = _gate(
        bool(states) and all(s.get("disarmed") and s.get("arm_state_known", True) for s in states)
        and all(s.get("failsafe_no") for s in states),
        {"samples": len(states), "armed_samples": sum(1 for s in states if not s.get("disarmed")),
         "failsafe_samples": sum(1 for s in states if not s.get("failsafe_no"))})
    g["G0.13_clean_teardown_disarmed"] = _gate(
        pr.get("clean_exit") and pr.get("final_disarmed") and not pr.get("px4_running_after", True)
        and "error" not in pr and "teardown_error" not in pr,
        {k: pr.get(k) for k in ("clean_exit", "final_disarmed", "final_no_failsafe", "px4_running_after", "error",
                                "teardown_error")})
    g["G0.14_evidence_copied"] = _gate(
        summary.get("pi_run_copied") and (d / "pi_run" / "px4.log").is_file() and (d / "pi_run" / "commands.json").is_file(),
        "pi_run/px4.log and pi_run/commands.json present")
    return {"stage0_version": STAGE0_VERSION, "passed": all(v["passed"] for v in g.values()), "gates": g}


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    res = evaluate(argv[0])
    out = Path(argv[0]) / "stage0_gates.json"
    out.write_text(json.dumps(res, indent=1, sort_keys=True, default=str) + "\n")
    print(json.dumps({k: v["passed"] for k, v in res["gates"].items()}, indent=1))
    print("STAGE 0", "PASSED" if res["passed"] else "FAILED")
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())


def evaluate_stage1(stage_dir):
    """Stage-1 gates of protocol 6.5, mechanically; any failure means the run is not a result."""
    import gzip
    d = Path(stage_dir)
    summary = json.loads((d / "stage_summary.json").read_text())
    sg = summary.get("gates", {})
    report = json.loads((d / "preflight_report_input.json").read_text())
    checks = {c["id"]: c["passed"] for c in report.get("checks", [])}
    rs = json.loads((d / "live" / "run_summary.json").read_text())
    man = json.loads((d / "live" / "manifest.json").read_text())
    spec_status = json.loads((Path(__file__).with_name("armed_scenario_r1.json")).read_text())["status"]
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
        "G1.5_scenario_frozen": _gate(spec_status == "FROZEN", spec_status),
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
    return {"stage1_version": "rq4-stage1-1", "passed": all(v["passed"] for v in g.values()), "gates": g}
