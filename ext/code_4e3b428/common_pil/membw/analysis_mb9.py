"""TASK-043 Experiment 5 (design mb-9): the compute family and the joint reading (plan sections 17.2, 18, 19.3, 22).

The tail family is mb-8's analysis unchanged (analysis.analyse_blocked: frontier interpolation at the stage-wide t*,
Holm over the two levels at alpha 0.025, 98.75 % familywise CIs, the equivalence family, curvature robustness, and the
mb-8 verdicts). This module adds, per quota level k:
- the compute estimand log(R_obs / compute_BQk) on the blocks where two regulator points bracket t*_k (R_obs = the smaller
  compute rate of the two), exact signed-rank, Holm over the two levels at alpha 0.025, 98.75 % CI, label C+;
- descriptive: the linear-interpolation reading and per-block compute monotonicity across the regulator points;
- the joint reading of the frozen table, with the equal-output eligibility of plan 19.3 and the power rule that a family
  declared descriptive before data never drives it.
"""
import math

import numpy as np

from common_pil.membw import analysis, registry
from common_pil.membw import stats as st

KEY = "co_compute_rate"
ROBUST_CHECKABLE = ("cap_better", "quota_better", "equivalent", "non_zero_shift_below_sesoi")


def bracketed(m, rows, t_star):
    """{block: (R_obs, compute_BQ-free pair)}: per block, the two regulator points (block stream, compute) whose streams
    bracket t_star, sorted by stream; blocks without a bracketing pair are omitted."""
    fr = m["frontier"]
    tkey = fr["throughput_measure"]
    val = {(r["condition"], r["block"]): r for r in rows}
    out = {}
    for b in sorted({r["block"] for r in rows}):
        pts = sorted((val[(c, b)].get(tkey), val[(c, b)].get(KEY)) for c in fr["reference"] if (c, b) in val)
        if len(pts) != len(fr["reference"]) or any(x is None or y is None for x, y in pts):
            continue
        seg = next(((p, q) for p, q in zip(pts, pts[1:]) if p[0] <= t_star <= q[0]), None)
        if seg is not None:
            out[b] = min(seg[0][1], seg[1][1])
    return out


def compute_family(m, rows, resamples=10000):
    cf = m["compute_family"]
    alpha, sesoi = cf["alpha"], cf["sesoi_log"]
    seed = m["statistics"].get("bootstrap_seed", 20260921)
    targets = analysis.frontier_targets(m, rows)
    family = len(targets)
    val = {(r["condition"], r["block"]): r.get(KEY) for r in rows}
    recs = []
    for cid, info in sorted(targets.items()):
        level = info["quota_level"]
        r_obs = bracketed(m, rows, info["t_star_GBps"])
        blocks = [b for b in r_obs if val.get((level, b)) and r_obs[b]]
        a = {b: math.log(r_obs[b]) for b in blocks}
        q = {b: math.log(val[(level, b)]) for b in blocks}
        if len(blocks) < 2:
            recs.append((cid, level, {"blocks": len(blocks), "not_estimable": True, "signed_rank": {"p": 1.0}}))
            continue
        recs.append((cid, level, st.paired_contrast(a, q, resamples, seed, familywise=True, family_size=family,
                                                    alpha=alpha)))
    adj = st.holm([r["signed_rank"]["p"] for _, _, r in recs])
    out = {}
    fw = st.familywise_key(family, alpha)
    for (cid, level, r), p in zip(recs, adj):
        r = dict(r, quota_level=level, holm_adjusted_p=p, estimand="log(R_obs / compute_" + level + ")")
        if r.get("not_estimable"):
            r.update(c_plus=False, label="not estimable (fewer than two bracketed blocks)")
        else:
            lo = r[fw][0]
            r["c_plus"] = bool(p < alpha and lo >= sesoi)
            r["label"] = ("C+: the regulator retained >= 25 % more compute work at both bracketing operating points"
                          if r["c_plus"] else "C+ not shown")
            r["ratio_hl"] = math.exp(r["hodges_lehmann_paired"])
        out[cid] = r
    interp = analysis.interpolated(m, rows, KEY)
    lin = {}
    for cid, (qs, rs, ext, _lo, _hi) in interp.items():
        ks = [b for b in qs if qs[b] and rs.get(b) and rs[b] > 0]
        lin[cid] = {"blocks": len(ks), "extrapolated_blocks": sorted(ext),
                    "median_log_ratio": float(np.median([math.log(rs[b] / qs[b]) for b in ks])) if ks else None,
                    "status": "descriptive (linear-interpolation reading)"}
    return {"family": out, "linear_interpolation_descriptive": lin, "monotonicity_descriptive": monotonicity(m, rows),
            "alpha": alpha, "sesoi_log": sesoi, "familywise_ci": fw}


def monotonicity(m, rows):
    """Count of blocks whose regulator compute rate is non-increasing as stream throughput falls (descriptive)."""
    fr = m["frontier"]
    tkey = fr["throughput_measure"]
    val = {(r["condition"], r["block"]): r for r in rows}
    n = mono = 0
    for b in sorted({r["block"] for r in rows}):
        pts = sorted((val[(c, b)].get(tkey), val[(c, b)].get(KEY)) for c in fr["reference"] if (c, b) in val)
        if len(pts) != len(fr["reference"]) or any(x is None or y is None for x, y in pts):
            continue
        n += 1
        mono += all(p[1] >= q[1] for p, q in zip(pts, pts[1:]))  # lower stream -> at least as much compute
    return {"blocks": n, "monotone_blocks": mono, "status": "descriptive (plan 22: no monotonicity rule)"}


def tail_label(verdict, contrast, fw_key):
    """mb-8 verdict with plan 18.6's sign split of non_zero_shift_below_sesoi (contrast = BQk - R_INTERP)."""
    if verdict != "non_zero_shift_below_sesoi":
        return verdict
    lo, hi = contrast[fw_key]
    return "regulator_favoured_below_sesoi" if lo > 0 else "quota_favoured_below_sesoi" if hi < 0 else verdict


def joint(m, tail_result, comp, descriptive_families=()):
    """Per level, the frozen joint reading (plan 18.6 with 19.3 eligibility and 22.3 C+)."""
    alpha = m["statistics"]["superiority_alpha"]
    fw = st.familywise_key(len(m["confirmatory_contrasts"]), alpha)
    verdicts = analysis.mb6_verdicts(dict(tail_result, matching_gate={"pairs": {}}), m)
    out = {}
    for k in m["confirmatory_contrasts"]:
        cid = k["id"]
        v = verdicts[cid]
        sup = tail_result["contrasts"][cid]
        eo = tail_result["frontier_equal_output"][cid]
        T = v["verdict"] if sup.get("not_estimable") else tail_label(v["verdict"], sup, fw)
        c_plus = bool((comp["family"].get(cid) or {}).get("c_plus")) and "compute" not in descriptive_families
        rec = {"tail_label": T, "tail_reported_as": v["reported_as"], "c_plus": c_plus,
               "c_plus_reported": bool((comp["family"].get(cid) or {}).get("c_plus")),
               "equal_output": eo["equal_output"], "curvature_robust": v.get("curvature_robust")}
        if "tail" in descriptive_families:
            rec["joint"] = "not determined (tail family descriptive by the power rule)"
        elif sup.get("not_estimable") or not eo["equal_output"] or (
                v["verdict"] in ROBUST_CHECKABLE and not v.get("curvature_robust")):
            rec["joint"] = "not determined (equal output not established)"
        elif T == "cap_better":
            rec["joint"] = "regulator preferable"
        elif c_plus and T in ("equivalent", "inconclusive", "regulator_favoured_below_sesoi"):
            rec["joint"] = "regulator preferable (work retention at no demonstrated tail cost)"
        elif c_plus and T in ("quota_favoured_below_sesoi", "quota_better"):
            rec["joint"] = "trade-off"
        elif T == "quota_better":
            rec["joint"] = "quota preferable"
        else:
            rec["joint"] = "not determined"
        out[cid] = rec
    return out


def analyse(rows, matrix_id, tail_result, resamples=10000):
    """The mb-9 additions to analysis.analyse_blocked's result (tail_result) for the primary stage."""
    m = registry.matrix(matrix_id)
    comp = compute_family(m, rows, resamples)
    desc = tuple(m["sample_size"].get("descriptive_families") or ())
    return {"compute_family": comp, "joint_reading": joint(m, tail_result, comp, desc),
            "descriptive_families": list(desc)}
