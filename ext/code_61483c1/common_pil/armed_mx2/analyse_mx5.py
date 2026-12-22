#!/usr/bin/env python3
"""TASK-043 Experiment 9 (design mx5-1, plan section 48) analysis, run once per stage. Every attempt is replay-verified
from its raw files (design2.read_attempts + evidence2.verify_attempt: co-runner, RT, boot-state and nav-guard gates); the
single ACCEPTED attempt of each slot gives the record (with the co-runner's stream GB/s over the armed span); the frozen
analysis5 (bound to mx5-1 by DESIGN_SHA256) computes the families. M0, M1 and the analysed stage must all be made under
the pinned nav guard g2. Writes OUT_DIR/records.json and OUT_DIR/analysis.json (with the records' SHA-256). Never
overwrites.

    python3 -m common_pil.armed_mx2.analyse_mx5 MX evidence/runs/task043/exp9/MX evidence/task043/exp9/MX
    python3 -m common_pil.armed_mx2.analyse_mx5 IS evidence/runs/task043/exp9/IS evidence/task043/exp9/IS
"""
import hashlib
import json
import sys
from pathlib import Path

from common_pil.armed_mx2 import analysis5, design2, evidence2, evidence3


def records(rows, by):
    recs = design2.accepted_records(rows, by)
    for rec, row in zip(recs, rows):
        acc = [r for _, r in by[row["slot"]] if r["status"] == "ACCEPTED"][0]
        rec["co_stream_GBps"] = (acc["detail"].get("co_runner") or {}).get("stream_GBps")
        rec["cmdline_base_sha256"] = (acc["detail"].get("boot") or {}).get("cmdline_base_sha256")
    return recs


def cmdline_bases(root, d, spec, digest):
    """Plan 48.6 (review r1): the kernel command line without the isolation tokens, from every accepted attempt of
    M0, M1, MX (and IS if present): one and the same, so 'off' is the same stock state throughout and 'on' adds only the
    two isolation tokens."""
    bases = set()
    for s in ("M0", "M1", "MX", "IS"):
        r = root.parent / s if root.name in ("MX", "IS") else root / s
        if not r.is_dir():
            continue
        rows = design2.schedule(d, s)
        mode = design2.stage_cfg(d, s)["run_mode"]
        by = design2.read_attempts(r, rows, lambda p, row, n, s=s, mode=mode:
                                   evidence2.verify_attempt(p, spec, digest, s, mode, row, n))
        for v in by.values():
            for _, x in v:
                if x["status"] == "ACCEPTED":
                    bases.add((x["detail"].get("boot") or {}).get("cmdline_base_sha256"))
    return bases


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    stage, root, out = argv[0], Path(argv[1]), Path(argv[2])
    if stage not in ("MX", "IS"):
        raise SystemExit("stage must be MX or IS")
    if (out / "analysis.json").exists() or (out / "records.json").exists():
        raise SystemExit(f"{out} already holds an analysis: never overwritten")
    d, digest, spec = design2.load_mx5()
    rows = design2.schedule(d, stage)
    verify = (lambda p, row, n: evidence2.verify_attempt(p, spec, digest, stage, "armed", row, n))
    by = design2.read_attempts(root, rows, verify)
    if design2.next_action(rows, by, digest)[0] != "done":
        raise SystemExit(f"{stage} is not complete")
    guard = evidence3.CURRENT_NAV_GUARD["mx5-1"]
    ng = {s: evidence3.nav_guard_ref(root.parent / s) for s in ("M0", "M1")}
    ng[stage] = evidence3.nav_guard_ref(root)
    if any(v != guard for v in ng.values()):
        raise SystemExit(f"M0, M1 and {stage} must all be made under nav guard {guard}: {ng}")
    floor = evidence3.CURRENT_PLANT_FLOOR["mx5-1"]  # plan 48.18
    pf = {s: evidence3.plant_floor_ref(root.parent / s) for s in ("M0", "M1")}
    pf[stage] = evidence3.plant_floor_ref(root)
    if any(v != floor for v in pf.values()):
        raise SystemExit(f"M0, M1 and {stage} must all be made under plant floor {floor}: {pf}")
    recs = records(rows, by)
    bases = cmdline_bases(root, d, spec, digest)
    if len(bases) != 1 or None in bases:
        raise SystemExit(f"accepted attempts do not share one kernel command line base: {sorted(map(str, bases))}")
    res = analysis5.analyse(recs) if stage == "MX" else analysis5.analyse_iso(recs)
    res["cmdline_base_sha256"] = next(iter(bases))
    res.update(design_version="mx5-1", design_sha256=digest, stage=stage, nav_guard=guard, plant_floor=floor,
               attempts={"slots": len(rows), "attempts_total": sum(len(v) for v in by.values()),
                         "by_status": {s: sum(1 for v in by.values() for _, r in v if r["status"] == s)
                                       for s in design2.STATUSES}})
    out.mkdir(parents=True, exist_ok=True)
    rec_text = json.dumps(recs, indent=1, sort_keys=True) + "\n"
    (out / "records.json").write_text(rec_text)
    res["records_sha256"] = hashlib.sha256(rec_text.encode()).hexdigest()
    (out / "analysis.json").write_text(json.dumps(res, indent=1, sort_keys=True, default=str) + "\n")
    print(json.dumps({"stage": stage, "labels": res.get("labels"), "iso_label": res.get("label")}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
