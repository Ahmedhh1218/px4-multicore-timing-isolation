#!/usr/bin/env python3
"""TASK-043 Experiment 10 (design mb-11, plan 49.5 and 49.9): the primary (tail) family, the exploratory burst pair and the
descriptive secondaries. power_mb11.py simulates exactly `tail_family` (same tests, Holm, CIs and labels), with a
vectorised bootstrap of the same statistic.

Primary family: pairs bw10 (BWG10 - BWR10) and bw6 (BWG6 - BWR6), the within-block difference of PX4's target-clock
actuator-interval P99.9 (ms; positive = MemGuard's tail is worse). Exact two-sided signed-rank per pair, Holm over the two
at alpha 0.05; the 97.5 % block-bootstrap percentile CI of the paired Hodges-Lehmann estimate is both the familywise
superiority interval and the Bonferroni TOST interval (equivalence within +/-0.5 ms). Labels and precedence as the design.

    python3 -m common_pil.membw.analysis_mb11 PER_RUN_CSV OUT_JSON
"""
import csv
import json
import math
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from common_pil.membw import registry  # noqa: E402
from common_pil.membw import stats as st  # noqa: E402

DESIGN = "mb-11"
ALPHA = 0.05
LEVEL = 1 - ALPHA / 2          # 97.5 %: familywise (Holm, two pairs) and Bonferroni TOST over two pairs
SESOI = 0.5
PRIMARY = (("bw10", "BWG10", "BWR10"), ("bw6", "BWG6", "BWR6"))
EXPLORATORY = (("burst75", "BGM", "BRM"),)
OUTCOME = "p99_9_ms"  # analyse_cli per_run.csv: the target-clock actuator-interval P99.9 recomputed from the raw log
RESAMPLES, SEED = 10000, 20260921


def default_ci(d, level):
    return st.block_bootstrap_ci(list(d), resamples=RESAMPLES, seed=SEED, level=level)


def label(holm_p, ci):
    """The design's label from the Holm-adjusted p and the 97.5 % CI (lo, hi); precedence as the design."""
    lo, hi = ci
    sig = holm_p < ALPHA
    if sig and hi <= -SESOI:
        return "memguard_better", None
    if sig and lo >= SESOI:
        return "memreg_better", None
    if -SESOI < lo and hi < SESOI:
        flag = None
        if sig and (lo > 0 or hi < 0):
            flag = "non_zero_shift_below_sesoi_" + ("memreg_favoured" if lo > 0 else "memguard_favoured")
        return "equivalent", flag
    if sig and (lo > 0 or hi < 0):
        return "non_zero_shift_magnitude_unresolved", None
    return "inconclusive", None


def pairs(matrix_id, family):
    """Plan 41.53: the design's own pair table, (id, a, b) per pair, from statistics.primary_family / exploratory (mb-11:
    exactly PRIMARY / EXPLORATORY above; test). A design without an exploratory family has none."""
    st_ = registry.matrix(matrix_id)["statistics"]
    fam = st_.get("primary_family" if family == "primary" else "exploratory") or {}
    return tuple((p["id"], p["a"], p["b"]) for p in fam.get("pairs") or [])


def tail_family(diffs, ci=default_ci, ids=None):
    """diffs: {pair_id: [within-block differences]} for the two primary pairs. Returns {pair_id: result}."""
    out, ps = {}, []
    ids = list(ids) if ids is not None else [pid for pid, _, _ in PRIMARY]
    for pid in ids:
        d = list(diffs.get(pid) or [])
        if len(d) < 2:
            out[pid] = {"n": len(d), "label": "not_estimable"}
            ps.append(1.0)
            continue
        sr = st.signed_rank_exact(d)
        out[pid] = {"n": len(d), "hl_ms": st.paired_hodges_lehmann(d), "signed_rank": sr}
        ps.append(sr["p"])
    adj = st.holm(ps)
    for pid, p in zip(ids, adj):
        r = out[pid]
        if r.get("label") == "not_estimable":
            continue
        lo, hi = ci(diffs[pid], LEVEL)
        r["holm_adjusted_p"] = p
        r["ci97_5"] = [lo, hi]
        r["label"], r["flag"] = label(p, (lo, hi))
    return out


def paired(rows, a, b, outcome=OUTCOME):
    """Within-block differences a - b over blocks where both conditions have exactly one accepted value."""
    by = {}
    for r in rows:
        by.setdefault((int(r["block"]), r["condition"]), []).append(float(r[outcome]))
    blocks = sorted({blk for blk, _ in by})
    d, used = [], []
    for blk in blocks:
        va, vb = by.get((blk, a)), by.get((blk, b))
        if va and vb:
            if len(va) != 1 or len(vb) != 1:
                raise ValueError(f"block {blk}: more than one accepted run of {a} or {b}")
            d.append(va[0] - vb[0])
            used.append(blk)
    return d, used


def complete_blocks(rows, conditions):
    have = {}
    for r in rows:
        have.setdefault(int(r["block"]), set()).add(r["condition"])
    return sorted(b for b, c in have.items() if set(conditions) <= c)


def analyse(rows, stage="matrix11", matrix_id=DESIGN):
    """The complete analysis on per-run rows (accepted runs only, one per slot) of the confirmatory stage."""
    design = registry.matrix(matrix_id)
    conds = design["stages"][stage]["conditions"]
    blocks = complete_blocks(rows, conds)
    rows = [r for r in rows if int(r["block"]) in blocks]  # complete blocks only (design: exclusions_and_attempts)
    primary = pairs(matrix_id, "primary")
    diffs = {pid: paired(rows, a, b)[0] for pid, a, b in primary}
    res = {"design": matrix_id, "stage": stage, "complete_blocks": blocks, "alpha": ALPHA, "ci_level": LEVEL,
           "sesoi_ms": SESOI, "primary": tail_family(diffs, ids=[pid for pid, _, _ in primary]),
           "primary_differences_ms": diffs}
    ex = {}
    for pid, a, b in pairs(matrix_id, "exploratory"):
        d, _ = paired(rows, a, b)
        ex[pid] = {"n": len(d), "hl_ms": st.paired_hodges_lehmann(d) if d else None,
                   "ci95": list(default_ci(d, 0.95)) if len(d) >= 2 else None, "role": "exploratory (no label)"}
    res["exploratory"] = ex
    sec = {}
    for c in conds:
        if c == "C0":
            continue
        for ref in ("C0", "BW"):
            if c == ref:
                continue
            d, _ = paired(rows, c, ref)
            if len(d) >= 2:
                sec[f"{c}_minus_{ref}"] = {"hl_ms": st.paired_hodges_lehmann(d), "ci95": list(default_ci(d, 0.95)),
                                           "n": len(d)}
    res["residuals_descriptive"] = sec
    if rows and "co_stream_GBps" in rows[0]:
        thr = {}
        for c in conds:
            v = sorted(float(r["co_stream_GBps"]) for r in rows if r["condition"] == c and r.get("co_stream_GBps") not in
                       (None, "", "None"))
            if v:
                budget = registry.memguard_budget(matrix_id, c) or registry.regulator_budget(matrix_id, c)
                implied = budget * 64 * 1000 * 2 / 1e9 if budget else None  # event-equivalent, two cores (plan 49.5)
                thr[c] = {"median_GBps": v[len(v) // 2], "budget_implied_event_equivalent_GBps": implied,
                          "ratio_to_implied": (v[len(v) // 2] / implied) if implied else None}
        res["throughput_descriptive"] = thr
    return res


def read_rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def main():
    rows, out = read_rows(sys.argv[1]), Path(sys.argv[2])
    if out.exists():
        raise SystemExit(f"{out} exists: an analysis is never overwritten")
    res = analyse(rows)
    out.write_text(json.dumps(res, indent=2, sort_keys=True, default=float) + "\n")
    print(json.dumps({k: v.get("label") for k, v in res["primary"].items()}))


if __name__ == "__main__":
    main()
