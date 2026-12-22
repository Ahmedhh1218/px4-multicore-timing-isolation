"""TASK-043 Experiment 6 analysis (design mx3-1; plan sections 2, 13.4, 14.6 and 15).

Input: one record per accepted MX slot {block, condition, tracking: "COMPLETE"|"FAILURE", rmse_m (COMPLETE only),
actuator_p99_9_ms, missed_period_rate}, as for Experiment 4 (design2.accepted_records). No arithmetic is ever done on a
FAILURE: only ranks and within-block signs (stats2, unchanged).

- (a) Ladder (reported, one-sided, alpha 0.05, not confirmatory): exact Page test over C0 < P40 < P50 < P60 < P70 < P80.
- (b) Onset (descriptive): per dose the HL of log(RMSE_dose / RMSE_C0) and its one-sided 97.5 % block-bootstrap lower
  bound; the onset dose is the smallest dose whose bound clears log 1.10 such that every larger dose also clears it;
  reported as the interval (last dose that does not clear, onset]. A dose with a FAILURE pair is not estimable, and the
  onset is then "not determined" if the rule needs that dose.
- (c) Confirmatory, P80 vs P20X4 (alpha 0.05, two-sided): `decide()` below, which the power simulation also calls.
"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from common_pil.armed_mx2 import stats2
from common_pil.armed_mx2.analysis2 import _values, require_complete  # frozen TASK-042 helpers, unchanged
from common_pil.membw import stats as st

ALPHA = 0.05
SESOI = math.log(1.10)
DESIGN_VERSION = "mx3-1"
DESIGN_PATH = Path(__file__).with_name("armed_mx3_v1.json")
DESIGN_SHA256 = "8a344d834f9b6b61a6025130536bab707534a6a6b7603df9e01c7add2e3ec093"  # design mx3-1, frozen 2026-12-09
CONDITIONS = ("C0", "P40", "P50", "P60", "P70", "P80", "P20X4")
LADDER = ("C0", "P40", "P50", "P60", "P70", "P80")


class DesignMismatch(RuntimeError):
    pass


def _median_or_none(xs):
    """Descriptive median over the runs that have the metric (a tracking FAILURE carries no actuator timing)."""
    v = [x for x in xs if isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)]
    return float(np.median(v)) if v else None


def load_design(path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    from common_pil.armed_mx2 import live2
    raw = Path(path).read_bytes()
    d = json.loads(raw)
    sha = hashlib.sha256(raw).hexdigest()
    if expected_sha256 is not None:
        if sha != expected_sha256:
            raise DesignMismatch(f"design file sha {sha} is not the frozen {expected_sha256}")
    elif not allow_draft:
        raise DesignMismatch("the mx3 design is not frozen (no DESIGN_SHA256): refusing to analyse")
    checks = {"design_version": d.get("design_version") == DESIGN_VERSION,
              "scenario": d.get("scenario", {}).get("sha256") == live2.A2_SHA256,
              "conditions": tuple(d.get("conditions", {})) == CONDITIONS,
              "sesoi": d.get("outcomes", {}).get("sesoi_log") == SESOI,
              "resamples": d.get("analysis", {}).get("bootstrap", {}).get("resamples") == 10000,
              "power_binding": _power_bound(d, Path(path))}
    bad = [k for k, ok in checks.items() if not ok]
    if bad:
        raise DesignMismatch(f"design fields differ from the mx3-1 contract: {bad}")
    return d, sha


def _power_bound(d, path):
    """The MX block count must be the pinned power result's chosen_blocks, under the declared mismatch bound (impl review
    r1, M4). A draft without a pin passes only through allow_draft (the freeze sets the pin)."""
    pin = d.get("sample_size") or {}
    f = path.resolve().parents[2] / str(pin.get("evidence"))
    if pin.get("evidence_sha256") is None:
        return d.get("status", "").startswith("DRAFT")
    if not f.is_file() or hashlib.sha256(f.read_bytes()).hexdigest() != pin["evidence_sha256"]:
        return False
    pw = json.loads(f.read_text())
    return (pw.get("chosen_blocks") is not None and pw["chosen_blocks"] == pin.get("blocks")
            == d.get("stages", {}).get("MX", {}).get("fixed_blocks") and pw.get("mismatch_ms_per_s") == 6.0)


def sign_test_two_sided(pairs):
    """Exact two-sided sign test of a vs b within block (FAILURE worst; FAILURE-FAILURE and exact ties dropped)."""
    one = stats2.sign_test_worse(pairs)
    n, pos = one["n"], one["positive"]
    if not n:
        return {**one, "p_two_sided": 1.0}
    tail = sum(math.comb(n, x) for x in range(0, min(pos, n - pos) + 1)) / 2 ** n
    return {**one, "p_two_sided": min(1.0, 2 * tail)}


def ladder_slope_per_ms(vals, blocks):
    """s of plan section 15: (HL log(P80/C0) - HL log(P70/C0)) / 10 ms, floored at 0; None if a pair has a FAILURE."""
    hl = {}
    for dose in ("P70", "P80"):
        lr = stats2.finite_log_ratios([(vals[dose][b], vals["C0"][b]) for b in blocks])
        if lr is None:
            return None
        hl[dose] = st.paired_hodges_lehmann(np.array(lr))
    return max(0.0, (hl["P80"] - hl["P70"]) / 10.0)


def decide(pairs, slope_per_ms, mismatch_ms_per_s, *, ci95=None, ci90=None):
    """The confirmatory decision for P80 (a) vs P20X4 (b); pairs = [(log RMSE_P80 or FAILURE, log RMSE_P20X4 or FAILURE)].
    ci95/ci90: callables d -> (lo, hi) for the finite branch (the analysis passes block-bootstrap CIs; the power
    simulation passes its vectorised equivalent). Returns a dict with 'label' and the test record."""
    lr = stats2.finite_log_ratios(pairs)
    if lr is None:
        s = sign_test_two_sided(pairs)
        if s["p_two_sided"] < ALPHA:
            lab = ("long_commanded_pauses_worse_with_failures" if s["positive"] > s["negative"]
                   else "fragmented_commanded_pauses_worse_with_failures")
        else:
            lab = "not_determined_with_failures"
        return {"branch": "failures", "sign_test": s, "label": lab,
                "tracking_failures": sum(1 for a, b in pairs if stats2.FAILURE in (a, b))}
    d = np.asarray(lr, float)
    sr = st.signed_rank_exact(d)
    hl = st.paired_hodges_lehmann(d)
    out = {"branch": "finite", "paired_log_ratios": [float(x) for x in d], "signed_rank": sr, "hl_log_ratio": hl,
           "hl_ratio": math.exp(hl)}
    if ci95 is not None:
        out["ci95"] = ci95(d)
    threshold = None if slope_per_ms is None else mismatch_ms_per_s * slope_per_ms
    out["mismatch"] = {"bound_ms_per_s": mismatch_ms_per_s, "ladder_slope_per_ms": slope_per_ms,
                       "required_fragmented_effect_log": threshold}
    if sr["p"] < ALPHA and hl > 0:
        out["label"] = "long_commanded_pauses_worse"
    elif sr["p"] < ALPHA and hl < 0:
        # the mismatch can only make P20X4 look worse: its effect must exceed the mismatch-implied effect (section 15)
        out["label"] = ("fragmented_commanded_pauses_worse" if threshold is not None and -hl > threshold
                        else "not_determined_mismatch")
    else:
        lo, hi = ci90(d)
        out["ci90"] = (lo, hi)
        out["label"] = "equivalent_within_10pct" if -SESOI < lo and hi < SESOI else "not_determined"
    return out


def onset(magnitude, doses=LADDER[1:]):
    """Plan section 2 rule on the per-dose records {estimable, lower_bound_97_5_log}."""
    clears = []
    for dose in doses:
        m = magnitude[dose]
        clears.append(None if not m["estimable"] else bool(m["lower_bound_97_5_log"] >= SESOI))
    j = len(doses)
    while j > 0 and clears[j - 1] is True:  # the longest run of clearing doses at the top of the ladder
        j -= 1
    if j == len(doses):
        if clears[-1] is None:
            return {"onset": None, "statement": "not determined: the largest dose is not estimable (tracking failure)"}
        return {"onset": None, "statement": "no tested dose clears log 1.10 with every larger dose"}
    if j > 0 and clears[j - 1] is None:
        return {"onset": None, "statement": f"not determined: {doses[j - 1]}, just below the clearing doses, is not estimable"}
    below = doses[j - 1] if j else "C0"
    return {"onset": doses[j], "below": below, "statement": f"onset between {below} and {doses[j]}"}


def analyse(records, calibration_path, design_path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    """calibration_path: the M0 calibration artifact. Its gate is recomputed here (pilot3.calibration_gate, bound to the
    committed probe source) and the mismatch bound m = 3 x resume maximum is derived from it, never passed in (impl review
    r1, M3); the artifact's SHA-256 is recorded in the output."""
    from common_pil.armed_mx2 import pilot3
    cal = pilot3.calibration_gate(calibration_path)
    if not cal["passed"]:
        raise DesignMismatch(f"the M0 calibration gate does not pass: {cal.get('reason') or cal.get('per_length')}")
    mismatch_ms_per_s = cal["mismatch_ms_per_s"]
    design, design_sha = load_design(design_path, expected_sha256, allow_draft)
    blocks = list(range(1, design["stages"]["MX"]["fixed_blocks"] + 1))
    require_complete(records, CONDITIONS, blocks)
    vals = {c: _values(records, c) for c in CONDITIONS}
    seed, resamples = design["analysis"]["bootstrap"]["seed"], design["analysis"]["bootstrap"]["resamples"]
    page = stats2.page_exact([{c: vals[c][b] for c in LADDER} for b in blocks], list(LADDER))
    magnitude = {}
    for dose in LADDER[1:]:
        lr = stats2.finite_log_ratios([(vals[dose][b], vals["C0"][b]) for b in blocks])
        if lr is None:
            magnitude[dose] = {"estimable": False, "tracking_failures": sum(
                1 for b in blocks if stats2.FAILURE in (vals[dose][b], vals["C0"][b]))}
            continue
        d = np.array(lr)
        lo, _ = st.block_bootstrap_ci(d, resamples=resamples, seed=seed, level=0.95)  # one-sided 97.5 % lower bound
        magnitude[dose] = {"estimable": True, "hl_log_ratio": st.paired_hodges_lehmann(d),
                           "hl_ratio": math.exp(st.paired_hodges_lehmann(d)), "lower_bound_97_5_log": lo}
    pairs = [(vals["P80"][b], vals["P20X4"][b]) for b in blocks]
    conf = decide(pairs, ladder_slope_per_ms(vals, blocks), mismatch_ms_per_s,
                  ci95=lambda d: st.block_bootstrap_ci(d, resamples=resamples, seed=seed + 1, level=0.95),
                  ci90=lambda d: st.block_bootstrap_ci(d, resamples=resamples, seed=seed + 2, level=0.90))
    manip = {}
    for c in CONDITIONS:
        rows = [r for r in records if r["condition"] == c]
        manip[c] = {"actuator_p99_9_ms_median": _median_or_none([r["actuator_p99_9_ms"] for r in rows]),
                    "missed_period_rate_median": _median_or_none([r["missed_period_rate"] for r in rows]),
                    "tracking_failures": sum(1 for r in rows if r["tracking"] == "FAILURE")}
    return {"design_version": design["design_version"], "design_sha256": design_sha, "blocks": len(blocks),
            "ladder_page": {**page, "one_sided_alpha": ALPHA, "role": "reported, not confirmatory"},
            "onset_descriptive": {"per_dose": magnitude, **onset(magnitude)},
            "confirmatory_p80_vs_p20x4": conf, "manipulation_descriptive": manip,
            "calibration": {"sha256": cal["sha256"], "mismatch_ms_per_s": mismatch_ms_per_s}}


def stop_rule_sensitivity(records, usage, calibration_path, design_path=DESIGN_PATH, expected_sha256=DESIGN_SHA256,
                          allow_draft=False):
    """Plan 42 (review r1 of the amendment, B3), predeclared and descriptive. `usage`: {(block, condition): {"with_d": n,
    "stopped_ms_per_window": x, "stopped_ms_per_window_all_T": y}} from the accepted MX attempts. Reports how many
    pulses the T_or_D rule verified with a thread in D (pulses the plan-38 all_T rule would not have verified), the
    commanded dose with those pulses counted as zero, and the confirmatory P80 vs P20X4 contrast recomputed on the blocks
    in which neither the P80 nor the P20X4 run had such a pulse. Never changes the confirmatory result."""
    from common_pil.armed_mx2 import pilot3
    cal = pilot3.calibration_gate(calibration_path)
    design, _ = load_design(design_path, expected_sha256, allow_draft)
    blocks = list(range(1, design["stages"]["MX"]["fixed_blocks"] + 1))
    per_cond = {}
    for c in CONDITIONS[1:]:
        u = [usage.get((b, c)) or {} for b in blocks]
        per_cond[c] = {"runs_with_d": sum(1 for x in u if x.get("with_d")), "pulses_with_d": sum(x.get("with_d") or 0 for x in u),
                       "dose_median_ms_per_s": _median_or_none([x.get("stopped_ms_per_window") for x in u]),
                       "dose_all_T_median_ms_per_s": _median_or_none([x.get("stopped_ms_per_window_all_T") for x in u])}
    clean = [b for b in blocks if not (usage.get((b, "P80")) or {}).get("with_d")
             and not (usage.get((b, "P20X4")) or {}).get("with_d")]
    out = {"role": "sensitivity, descriptive (plan 42)", "per_condition": per_cond, "clean_blocks": clean}
    if len(clean) < 6 or not cal.get("passed"):
        out["confirmatory_on_clean_blocks"] = {"estimable": False, "reason": f"{len(clean)} clean blocks (< 6) or no "
                                                                             "passing calibration"}
        return out
    vals = {c: _values(records, c) for c in CONDITIONS}
    seed, resamples = design["analysis"]["bootstrap"]["seed"], design["analysis"]["bootstrap"]["resamples"]
    out["confirmatory_on_clean_blocks"] = decide(
        [(vals["P80"][b], vals["P20X4"][b]) for b in clean], ladder_slope_per_ms(vals, blocks), cal["mismatch_ms_per_s"],
        ci95=lambda d: st.block_bootstrap_ci(d, resamples=resamples, seed=seed + 1, level=0.95),
        ci90=lambda d: st.block_bootstrap_ci(d, resamples=resamples, seed=seed + 2, level=0.90))
    return out
