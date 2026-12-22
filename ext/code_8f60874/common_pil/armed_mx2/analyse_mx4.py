#!/usr/bin/env python3
"""TASK-043 Experiment 8 (design mx4-1) confirmatory analysis of MX, run once (plan sections 27-33, 43, 45, 46). Every MX
attempt is replay-verified from its raw files (design2.read_attempts + evidence2.verify_attempt, which requires the
frozen controller amendment mx4-1/c5 and, for g2 attempts, the pinned nav guard g2); the single ACCEPTED attempt of each
slot gives the record; the frozen analysis4 (bound to mx4-1 by DESIGN_SHA256) computes the finite complete-block
interaction and its companions. M0, M1 and MX must be made under one controller (c5, plan 45) and one nav guard (g2,
plan 46); the predeclared stop-rule sensitivity (analysis4.stop_rule_sensitivity) and the plan-46 descriptive LAND
transition check (`land_transition_descriptive`: per accepted MX attempt, the delay from LAND entry to the first
heartbeat showing an expected LAND state; how many exceed 1.0 s, the rq4-live-1 limit g2 replaced) are added.
Writes OUT_DIR/records.json and OUT_DIR/analysis.json (the latter carries the records' SHA-256). Never overwrites.

    python3 -m common_pil.armed_mx2.analyse_mx4 evidence/runs/task043/exp8/MX evidence/task043/exp8/MX
"""
import hashlib
import json
import sys
from pathlib import Path

from common_pil.armed_mx2 import analysis4, design2, evidence2, evidence3


def controller_usage(rows, by):
    usage = {}
    for row in rows:
        acc = [r for _, r in by[row["slot"]] if r["status"] == "ACCEPTED"][0]
        tr, cd = acc["detail"].get("train") or {}, acc["detail"].get("controller") or {}
        usage[(row["block"], row["condition"])] = {"with_d": cd.get("with_d", 0), "d_comms": cd.get("d_comms", {}),
                                                   "stopped_ms_per_window": tr.get("stopped_ms_per_window"),
                                                   "stopped_ms_per_window_all_T": tr.get("stopped_ms_per_window_all_T")}
    return usage


def land_transition_descriptive(root, rows, by, spec):
    """Plan 46 (descriptive, no gate): LAND entry -> first heartbeat in LAND's expected set, per accepted attempt."""
    import gzip
    from common_pil.armed_session import EXPECTED_NAV_KEYS
    allowed = {(e["main"], e["sub"]) for k in EXPECTED_NAV_KEYS["LAND"] for e in spec["phases_expected_nav"][k]}
    delays = {}
    for row in rows:
        n = [k for k, r in by[row["slot"]] if r["status"] == "ACCEPTED"][0]
        t_land, first = None, None
        with gzip.open(Path(root) / f"{row['slot']}-a{n}" / "live" / "events.jsonl.gz", "rt", encoding="utf-8") as f:
            for line in f:
                e = json.loads(line)
                if t_land is None:
                    if e.get("kind") == "phase" and e.get("name") == "LAND":
                        t_land = e["t_monotonic"]
                elif e.get("kind") == "vehicle_state" and (e.get("main_mode"), e.get("sub_mode")) in allowed:
                    first = e["t_monotonic"] - t_land
                    break
        delays[row["slot"]] = first
    import statistics
    v = sorted(x for x in delays.values() if x is not None)  # raw delays for the threshold and statistics (review r2)
    return {"role": "descriptive (plan 46)", "attempts": len(delays), "without_land_heartbeat": sum(x is None for x in
            delays.values()), "over_1_0_s": sum(x > 1.0 for x in v), "max_s": round(v[-1], 4) if v else None,
            "median_s": round(statistics.median(v), 4) if v else None,
            "per_slot": {k: None if x is None else round(x, 4) for k, x in delays.items()}}


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    root, out = Path(argv[0]), Path(argv[1])
    if (out / "analysis.json").exists() or (out / "records.json").exists():
        raise SystemExit(f"{out} already holds an analysis: never overwritten")
    d, digest, spec = design2.load_mx4()
    rows = design2.schedule(d, "MX")
    verify = (lambda p, row, n: evidence2.verify_attempt(p, spec, digest, "MX", "armed", row, n))
    by = design2.read_attempts(root, rows, verify)
    if design2.next_action(rows, by, digest)[0] != "done":
        raise SystemExit("MX is not complete")
    a = evidence3.controller_amendment(name=evidence3.MX4_AMENDMENT)  # plan 45: c5
    want = {"id": a["id"], "sha256": a["sha256"]}
    ctl = {s: evidence3.controller_ref(root.parent / s) for s in ("M0", "M1")}
    ctl["MX"] = evidence3.controller_ref(root)
    if any(v != want for v in ctl.values()):
        raise SystemExit(f"M0, M1 and MX must all be made under {want}: {ctl}")
    guard = evidence3.CURRENT_NAV_GUARD["mx4-1"]  # plan 46: one nav guard (g2) across M0, M1 and MX
    ng = {s: evidence3.nav_guard_ref(root.parent / s) for s in ("M0", "M1")}
    ng["MX"] = evidence3.nav_guard_ref(root)
    if any(v != guard for v in ng.values()):
        raise SystemExit(f"M0, M1 and MX must all be made under nav guard {guard}: {ng}")
    recs = design2.accepted_records(rows, by)
    res = analysis4.analyse(recs)
    res["controller"] = want
    res["nav_guard"] = guard
    res["land_transition_descriptive"] = land_transition_descriptive(root, rows, by, spec)
    res["stop_rule_sensitivity"] = analysis4.stop_rule_sensitivity(recs, controller_usage(rows, by))
    res["attempts"] = {"slots": len(rows), "attempts_total": sum(len(v) for v in by.values()),
                       "by_status": {s: sum(1 for v in by.values() for _, r in v if r["status"] == s)
                                     for s in design2.STATUSES}}
    out.mkdir(parents=True, exist_ok=True)
    rec_text = json.dumps(recs, indent=1, sort_keys=True) + "\n"
    (out / "records.json").write_text(rec_text)
    res["records_sha256"] = hashlib.sha256(rec_text.encode()).hexdigest()
    (out / "analysis.json").write_text(json.dumps(res, indent=1, sort_keys=True, default=str) + "\n")
    print(json.dumps({"confirmatory": res["confirmatory_interaction"].get("label"), "dose_ms": res["dose_ms"]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
