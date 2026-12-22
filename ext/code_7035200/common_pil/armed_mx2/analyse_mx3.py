#!/usr/bin/env python3
"""TASK-043 Experiment 6 (design mx3-1) confirmatory analysis of MX, run once (plan sections 13-15). Every MX attempt is
replay-verified from its raw files (design2.read_attempts + evidence2.verify_attempt); the single ACCEPTED attempt of each
of the 98 slots gives the record; the frozen analysis3 (bound to mx3-1 by DESIGN_SHA256) computes the ladder, the onset
and the confirmatory P80 vs P20X4 decision, with the mismatch bound derived from the M0 calibration artifact
(<MX root>/../M0/calibration.json). Writes OUT_DIR/records.json and OUT_DIR/analysis.json; the analysis carries the
SHA-256 of the records file, so later consumers (Experiment 8's power_mx4) can verify the pair. Never overwrites.

    python3 -m common_pil.armed_mx2.analyse_mx3 evidence/runs/task043/exp6/MX evidence/task043/exp6/MX
"""
import hashlib
import json
import sys
from pathlib import Path

from common_pil.armed_mx2 import analysis3, design2, evidence2, evidence3


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    root, out = Path(argv[0]), Path(argv[1])
    if (out / "analysis.json").exists() or (out / "records.json").exists():
        raise SystemExit(f"{out} already holds an analysis: never overwritten")
    d, digest, spec = design2.load_mx3()
    rows = design2.schedule(d, "MX")
    verify = (lambda p, row, n: evidence2.verify_attempt(p, spec, digest, "MX", "armed", row, n))
    by = design2.read_attempts(root, rows, verify)
    if design2.next_action(rows, by, digest)[0] != "done":
        raise SystemExit("MX is not complete")
    stop, ratios = evidence3.block_ratio_findings(rows, by)
    if stop:
        raise SystemExit(f"block-ratio STOP present: {stop}")
    recs = design2.accepted_records(rows, by)
    cal = root.parent / "M0" / "calibration.json"
    res = analysis3.analyse(recs, cal)
    # plan 42: one controller version across M0, M1 and MX (never pooled across exp6/exp6b/exp6c), its stop-rule usage
    # and the predeclared all_T sensitivity
    ctl = {s: evidence3.controller_ref(root.parent / s) for s in ("M0", "M1")}
    ctl["MX"] = evidence3.controller_ref(root)
    if len({json.dumps(v, sort_keys=True) for v in ctl.values()}) != 1:
        raise SystemExit(f"M0, M1 and MX were made under different controller versions: {ctl}")
    usage = {}
    for row in rows:
        acc = [r for _, r in by[row["slot"]] if r["status"] == "ACCEPTED"][0]
        tr, cd = acc["detail"].get("train") or {}, acc["detail"].get("controller") or {}
        usage[(row["block"], row["condition"])] = {"with_d": cd.get("with_d", 0), "d_comms": cd.get("d_comms", {}),
                                                   "stopped_ms_per_window": tr.get("stopped_ms_per_window"),
                                                   "stopped_ms_per_window_all_T": tr.get("stopped_ms_per_window_all_T")}
    res["controller"] = ctl["MX"]
    res["stop_rule_sensitivity"] = analysis3.stop_rule_sensitivity(recs, usage, cal)
    res["block_ratios_p80_over_p20x4"] = ratios
    res["attempts"] = {"slots": len(rows), "attempts_total": sum(len(v) for v in by.values()),
                       "by_status": {s: sum(1 for v in by.values() for _, r in v if r["status"] == s)
                                     for s in design2.STATUSES}}
    out.mkdir(parents=True, exist_ok=True)
    rec_text = json.dumps(recs, indent=1, sort_keys=True) + "\n"
    (out / "records.json").write_text(rec_text)
    res["records_sha256"] = hashlib.sha256(rec_text.encode()).hexdigest()
    (out / "analysis.json").write_text(json.dumps(res, indent=1, sort_keys=True, default=str) + "\n")
    print(json.dumps({"confirmatory": res["confirmatory_p80_vs_p20x4"]["label"],
                      "onset": res["onset_descriptive"].get("statement"), "ladder_p": res["ladder_page"]["p"]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
