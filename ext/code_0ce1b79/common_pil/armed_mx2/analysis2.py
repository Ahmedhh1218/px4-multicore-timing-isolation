"""TASK-042 analysis (plan sections 6 and 7; design armed_mx2_v1.json `analysis`).

Input: one record per accepted MX slot {block, condition, tracking: "COMPLETE"|"FAILURE", rmse_m (COMPLETE only),
actuator_p99_9_ms, missed_period_rate}. Blocks must be complete (every condition once). No arithmetic is ever done on a
FAILURE: only ranks and within-block signs (stats2).
"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from common_pil.armed_mx2 import stats2
from common_pil.membw import stats as st

ALPHA = 0.025
FAMILY = 3
DESIGN_PATH = Path(__file__).with_name("armed_mx2_v1.json")
DESIGN_SHA256 = "fc7ad90ec4b9a4210a79a5f0ace4e31f0ca642b250705ebbdc6ada5994b94618"  # design mx2-2, frozen 2026-12-04
CONDITIONS = ("C0", "BW", "BWRH", "BWQ", "P20", "P40", "P80")
# TASK-043 plan 41.70 (R3): the i.MX 8M Plus replica of mx2-2. Same contract; its own file, target and hash (set at its
# freeze, after the board's F); it names mx2-2's file hash as its base.
MX2I_DESIGN_PATH = Path(__file__).with_name("armed_mx2i_v1.json")
MX2I_DESIGN_SHA256 = "79790658099132d24b5e4cd57856c569922827cb8cc34ab853a1c0eb46313174"  # design mx2i-1, frozen 2026-12-21 (plans 41.80-41.81)
VERSIONS = {"mx2-2": (DESIGN_PATH, DESIGN_SHA256), "mx2i-1": (MX2I_DESIGN_PATH, MX2I_DESIGN_SHA256)}


class DesignMismatch(RuntimeError):
    pass


def load_design(path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    """The frozen mx2 design, validated (review r7 of the plan, M1): file hash, version, A2 scenario hash, condition set,
    block count, SESOI and resample count. A draft is refused unless allow_draft (tests only)."""
    from common_pil.armed_mx2 import live2
    raw = Path(path).read_bytes()
    d = json.loads(raw)
    sha = hashlib.sha256(raw).hexdigest()
    if expected_sha256 is not None:
        if sha != expected_sha256:
            raise DesignMismatch(f"design file sha {sha} is not the frozen {expected_sha256}")
    elif not allow_draft:
        raise DesignMismatch("the mx2 design is not frozen (no DESIGN_SHA256): refusing to analyse")
    version = d.get("design_version")
    if version == "mx2i-1":  # plan 41.70: only from its own file, for its own target, on the frozen mx2-2 base
        if Path(path).resolve() != MX2I_DESIGN_PATH.resolve():
            raise DesignMismatch("design mx2i-1 is only read from armed_mx2i_v1.json")
        if d.get("target") != "imx8mp" or (d.get("replicates") or {}).get("design_sha256") != DESIGN_SHA256:
            raise DesignMismatch("design mx2i-1 must target imx8mp and name the frozen mx2-2 file as its base")
        if expected_sha256 is None and not allow_draft:
            raise DesignMismatch("the mx2i-1 design is not frozen (no MX2I_DESIGN_SHA256): refusing to analyse")
        ss = d.get("sample_size") or {}  # freeze review r1 (plan 41.81): the power result is enforced, not only named
        pw = Path(__file__).resolve().parents[2] / str(ss.get("evidence") or "")
        try:
            pwd = json.loads(pw.read_bytes())
            pw_ok = hashlib.sha256(pw.read_bytes()).hexdigest() == ss.get("power_sha256") \
                and pwd.get("chosen_blocks") == (d.get("stages", {}).get("MX") or {}).get("fixed_blocks") == ss.get("blocks")
        except (OSError, ValueError):
            pw_ok = False
        if not pw_ok:
            raise DesignMismatch("design mx2i-1: the power result is missing, altered, or its block count differs from MX")
    checks = {"design_version": version in ("mx2-2", "mx2i-1") and (version == "mx2-2") == (Path(path).resolve() == DESIGN_PATH.resolve()),
              "scenario": d.get("scenario", {}).get("sha256") == live2.A2_SHA256,
              "conditions": tuple(d.get("conditions", {})) == CONDITIONS,
              "blocks": d.get("stages", {}).get("MX", {}).get("fixed_blocks") == 14,
              "sesoi": d.get("outcomes", {}).get("sesoi_log") == math.log(1.10),
              "resamples": d.get("analysis", {}).get("bootstrap", {}).get("resamples") == 10000}
    bad = [k for k, ok in checks.items() if not ok]
    if bad:
        raise DesignMismatch(f"design fields differ from the frozen mx2 contract: {bad}")
    return d, sha


def _values(records, cond):
    out = {}
    for r in records:
        if r["condition"] != cond:
            continue
        if r["tracking"] == "FAILURE":
            out[r["block"]] = stats2.FAILURE
        elif r["tracking"] == "COMPLETE":
            out[r["block"]] = stats2.log_rmse(r["rmse_m"])
        else:
            raise ValueError(f"unknown tracking status {r['tracking']!r}")
    return out


def require_complete(records, conditions, blocks):
    """Exactly one record for every (block, condition) of the frozen matrix and nothing else (review r7, B1)."""
    want = {(b, c) for b in blocks for c in conditions}
    seen = set()
    for r in records:
        key = (r["block"], r["condition"])
        if key not in want:
            raise ValueError(f"record outside the frozen matrix: block {key[0]!r} condition {key[1]!r}")
        if key in seen:
            raise ValueError(f"duplicate record for block {key[0]} condition {key[1]}")
        seen.add(key)
    missing = sorted(want - seen)
    if missing:
        raise ValueError(f"incomplete blocks: missing {missing[:5]}")


def family_a(vals, design, seed, resamples):
    order = design["analysis"]["familyA"]["order"]
    blocks = sorted(vals[order[0]])
    page = stats2.page_exact([{c: vals[c][b] for c in order} for b in blocks], order)
    sign = stats2.sign_test_worse([(vals["P80"][b], vals["C0"][b]) for b in blocks])
    sesoi = design["outcomes"]["sesoi_log"]
    magnitude = {}
    for dose in order[1:]:
        lr = stats2.finite_log_ratios([(vals[dose][b], vals["C0"][b]) for b in blocks])
        failures = sum(1 for b in blocks if vals[dose][b] == stats2.FAILURE or vals["C0"][b] == stats2.FAILURE)
        if lr is None:
            magnitude[dose] = {"estimable": False, "tracking_failures": failures}
            continue
        d = np.array(lr)
        lo, _ = st.block_bootstrap_ci(d, resamples=resamples, seed=seed, level=0.95)  # one-sided 97.5 % lower bound
        magnitude[dose] = {"estimable": True, "hl_log_ratio": st.paired_hodges_lehmann(d),
                           "hl_ratio": math.exp(st.paired_hodges_lehmann(d)), "lower_bound_97_5_log": lo,
                           "lower_bound_clears_sesoi": bool(lo >= sesoi)}
    return {"page": page, "sign_p80_vs_c0": sign,
            "established": bool(page["p"] < ALPHA and sign["p"] < ALPHA),
            "claim": "detection of ordered worsening by synthetic pauses; NOT sensitivity at the 10 % SESOI",
            "magnitude_descriptive": magnitude}


def label(holm_p, fw, eq, sesoi):
    lo, hi = fw
    sig = holm_p < ALPHA
    excludes_zero = lo > 0 or hi < 0
    if sig and lo >= sesoi:
        return "effect_ge_sesoi"
    if sig and hi <= -sesoi:
        return "negative_effect_ge_sesoi"
    if -sesoi < eq[0] and eq[1] < sesoi:
        return "equivalent"
    if sig and excludes_zero and -sesoi < lo and hi < sesoi:
        return "non_zero_shift_below_sesoi"
    if sig and excludes_zero:
        return "non_zero_shift_magnitude_unresolved"
    return "inconclusive"


def family_b(vals, design, seed, resamples):
    sesoi = design["outcomes"]["sesoi_log"]
    recs = []
    for k in design["analysis"]["familyB"]["contrasts"]:
        blocks = sorted(vals[k["a"]])
        pairs = [(vals[k["a"]][b], vals[k["b"]][b]) for b in blocks]
        lr = stats2.finite_log_ratios(pairs)
        if lr is None:  # failure branch: ranks and signs only
            sign = stats2.sign_test_worse(pairs)
            recs.append((k, {"branch": "failures", "sign_test_worse": sign,
                             "tracking_failures": sum(1 for a, b in pairs if stats2.FAILURE in (a, b))}, sign["p"]))
            continue
        d = np.array(lr)
        sr = st.signed_rank_exact(d)
        recs.append((k, {"branch": "finite", "paired_log_ratios": [float(x) for x in d], "signed_rank": sr,
                         "hl_log_ratio": st.paired_hodges_lehmann(d), "hl_ratio": math.exp(st.paired_hodges_lehmann(d)),
                         "familywise_ci": st.block_bootstrap_ci(d, resamples=resamples, seed=seed, level=1 - ALPHA / FAMILY),
                         "equivalence_ci": st.block_bootstrap_ci(d, resamples=resamples, seed=seed + 1,
                                                                 level=1 - 2 * ALPHA / FAMILY)}, sr["p"]))
    adj = st.holm([p for _, _, p in recs])
    out = {}
    for (k, r, _), p in zip(recs, adj):
        r = dict(r, holm_adjusted_p=p)
        if r["branch"] == "finite":
            r["label"] = label(p, r["familywise_ci"], r["equivalence_ci"], sesoi)
        else:
            r["label"] = "degradation_with_tracking_failures" if p < ALPHA else "inconclusive_with_tracking_failures"
        out[k["id"]] = r
    return out


def interpret(a, b):
    bw = b["bw_vs_c0"]["label"]
    if not a["established"]:
        return {"case": "A_not_established", "statement": "Family B estimates are reported; the instrument check did not "
                "establish detection, so they are not validated as timing-sensitive and no control-relevance claim is made"}
    if bw == "equivalent":
        return {"case": "A_established_BW_equivalent", "statement": "tracking under BW is practically equivalent to C0 within "
                "+/-10 % RMSE on this platform and scenario, while the metric detects synthetic pauses"}
    if bw in ("effect_ge_sesoi", "degradation_with_tracking_failures"):
        return {"case": "A_established_BW_degrades", "statement": "BW degrades tracking; the regulator and quota contrasts "
                "decide whether mitigation restores equivalence",
                "mitigation": {k: b[k]["label"] for k in ("bwrh_vs_c0", "bwq_vs_c0")}}
    return {"case": "A_established_BW_indeterminate", "statement": "estimate and CI reported; neither equivalence nor "
            "control relevance is claimed"}


def analyse(records, design_path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    design, design_sha = load_design(design_path, expected_sha256, allow_draft)
    conds = list(design["conditions"])
    blocks = list(range(1, design["stages"]["MX"]["fixed_blocks"] + 1))
    require_complete(records, conds, blocks)
    vals = {c: _values(records, c) for c in conds}
    seed, resamples = design["analysis"]["bootstrap"]["seed"], design["analysis"]["bootstrap"]["resamples"]
    a = family_a(vals, design, seed, resamples)
    b = family_b(vals, design, seed + 10, resamples)
    manip = {}
    for c in conds:
        rows = [r for r in records if r["condition"] == c]
        # plan 41.84: descriptive medians over the runs that have the metric (a TRACK abort, an ordinal FAILURE, may
        # end before the TRACK-span timing exists); the count without it is reported only when non-zero, so an analysis
        # with no such run (e.g. the Pi's Experiment 4) is unchanged
        ap = [r["actuator_p99_9_ms"] for r in rows if r["actuator_p99_9_ms"] is not None]
        mp = [r["missed_period_rate"] for r in rows if r["missed_period_rate"] is not None]
        manip[c] = {"actuator_p99_9_ms_median": float(np.median(ap)) if ap else None,
                    "missed_period_rate_median": float(np.median(mp)) if mp else None,
                    "tracking_failures": sum(1 for r in rows if r["tracking"] == "FAILURE")}
        if len(ap) != len(rows) or len(mp) != len(rows):
            manip[c]["runs_without_timing_metric"] = len(rows) - min(len(ap), len(mp))
    return {"design_version": design["design_version"], "design_sha256": design_sha, "blocks": len(blocks),
            "family_a": a, "family_b": b,
            "interpretation": interpret(a, b), "manipulation_descriptive": manip}
