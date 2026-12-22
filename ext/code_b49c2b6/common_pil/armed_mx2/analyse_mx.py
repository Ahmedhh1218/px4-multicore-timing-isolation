#!/usr/bin/env python3
"""TASK-042 confirmatory analysis of MX, run once (plan §6-§7). Every MX attempt is replay-verified from its raw files
(design2.read_attempts + evidence2.verify_attempt), the single ACCEPTED attempt of each of the 98 slots gives the
record, and the frozen analysis2 (bound to design mx2-2 by DESIGN_SHA256) computes Families A and B and the
interpretation. Writes OUT_DIR/analysis.json and OUT_DIR/records.json.

    python3 -m common_pil.armed_mx2.analyse_mx evidence/runs/task042/MX evidence/task042/MX
"""
import json
import sys
from pathlib import Path

from common_pil.armed_mx2 import analysis2, design2, evidence2


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    root, out = Path(argv[0]), Path(argv[1])
    d, digest, spec = design2.load()
    rows = design2.schedule(d, "MX")
    verify = (lambda p, row, n: evidence2.verify_attempt(p, spec, digest, "MX", "armed", row, n))
    by = design2.read_attempts(root, rows, verify)
    if design2.next_action(rows, by, digest)[0] != "done":
        raise SystemExit("MX is not complete")
    recs = design2.accepted_records(rows, by)
    res = analysis2.analyse(recs)
    res["attempts"] = {"slots": len(rows), "attempts_total": sum(len(v) for v in by.values()),
                       "by_status": {s: sum(1 for v in by.values() for _, r in v if r["status"] == s)
                                     for s in design2.STATUSES}}
    out.mkdir(parents=True, exist_ok=True)
    (out / "records.json").write_text(json.dumps(recs, indent=1, sort_keys=True) + "\n")
    (out / "analysis.json").write_text(json.dumps(res, indent=1, sort_keys=True, default=str) + "\n")
    print(json.dumps({"interpretation": res["interpretation"], "family_a_established": res["family_a"]["established"],
                      "labels": {k: v["label"] for k, v in res["family_b"].items()}}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
