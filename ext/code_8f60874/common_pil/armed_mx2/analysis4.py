"""TASK-043 Experiment 8 analysis (design mx4-1; plan sections 27-32).

Input: one record per accepted MX slot {block, condition, tracking, rmse_m, actuator_p99_9_ms, missed_period_rate}, as for
Experiments 4 and 6. Conditions: C0, BW, P<d>, BWP<d> (d = the selected dose P*).

Confirmatory (finite complete-block interaction, plan 29.3): over blocks in which all four cells COMPLETED,
I_b = [log RMSE(BWP) - log RMSE(P)] - [log RMSE(BW) - log RMSE(C0)]; exact two-sided signed-rank, HL, 95 % and 90 %
block-bootstrap CIs (10000), disjoint ordered labels (plan 29.4). If fewer than 80 % of blocks are complete, the result
is descriptive. Failure-inclusive companion (descriptive): blocks where BWP failed and P did not versus the reverse,
exact two-sided sign test. BWP versus P: descriptive HL and 95 % CI.
"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from common_pil.armed_mx2 import stats2
from common_pil.armed_mx2.analysis2 import _values, require_complete
from common_pil.membw import stats as st

ALPHA = 0.05
SESOI = math.log(1.10)
COMPLETE_MIN_FRACTION = 0.8
DESIGN_VERSION = "mx4-1"
DESIGN_PATH = Path(__file__).with_name("armed_mx4_v1.json")
DESIGN_SHA256 = "6f93e9d5d099c31791d4f47cb6ee0a124231d5b3ea0c1e7c5d82306fc7fdb6b2"  # design mx4-1, frozen 2026-12-11; amended (plans 45, 47: controller c6)


class DesignMismatch(RuntimeError):
    pass


def _median_or_none(xs):
    """Descriptive median over the runs that have the metric (a tracking FAILURE carries no actuator timing)."""
    v = [x for x in xs if isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)]
    return float(np.median(v)) if v else None


def conditions(d):
    p = int(d["pstar"]["dose_ms"])
    return ("C0", "BW", f"P{p}", f"BWP{p}")


def load_design(path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    """The frozen mx4-1 design: file hash, version, A2b hash, the four conditions for the selected P*, SESOI, resamples,
    and the power pin (power_mx4.json hash, chosen_blocks == MX.fixed_blocks, P* equal to the power file's)."""
    from common_pil.armed_mx2 import live2
    raw = Path(path).read_bytes()
    d = json.loads(raw)
    sha = hashlib.sha256(raw).hexdigest()
    if expected_sha256 is not None:
        if sha != expected_sha256:
            raise DesignMismatch(f"design file sha {sha} is not the frozen {expected_sha256}")
    elif not allow_draft:
        raise DesignMismatch("the mx4 design is not frozen (no DESIGN_SHA256): refusing")
    repo = Path(path).resolve().parents[2]
    pin = d.get("sample_size") or {}
    power_ok = False  # required in every mode; draft relaxes only the frozen design SHA (impl review r1, M5)
    f = repo / str(pin.get("evidence"))
    if pin.get("evidence_sha256") and f.is_file() and hashlib.sha256(f.read_bytes()).hexdigest() == pin["evidence_sha256"]:
        pw = json.loads(f.read_text())
        power_ok = (pw.get("chosen_blocks") == pin.get("blocks") == d.get("stages", {}).get("MX", {}).get("fixed_blocks")
                    and pw.get("pstar_ms") == d.get("pstar", {}).get("dose_ms")
                    and pw.get("exp6_analysis_sha256") == d.get("pstar", {}).get("exp6_analysis_sha256"))
    trains_ok = schedule_ok = False
    tf = repo / str((d.get("trains") or {}).get("file"))
    if tf.is_file() and hashlib.sha256(tf.read_bytes()).hexdigest() == (d.get("trains") or {}).get("file_sha256"):
        from common_pil.armed_mx2 import design2, trains3, trains4
        slots = json.loads(tf.read_text())["slots"]
        try:
            rows = {st: design2.schedule(d, st) for st in ("M0", "M1", "MX")}
            schedule_ok = rows == d.get("schedules")  # the regenerated rows equal the frozen rows (impl review r1, M4)
            want = {r["slot"]: r["condition"] for st in rows.values() for r in st}
            trains_ok = set(slots) == set(want) and all(
                e["condition"] == want[k] and e["train"] == trains4.train(k, want[k])
                and trains3.train_sha256(e["train"]) == e["sha256"] for k, e in slots.items())
        except Exception:  # noqa: BLE001 -- any inconsistency is a binding failure
            trains_ok = schedule_ok = False
    checks = {"design_version": d.get("design_version") == DESIGN_VERSION,
              "scenario": d.get("scenario", {}).get("sha256") == live2.A2_SHA256,
              "conditions": tuple(d.get("conditions", {})) == conditions(d),
              "sesoi": d.get("outcomes", {}).get("sesoi_log") == SESOI,
              "resamples": d.get("analysis", {}).get("bootstrap", {}).get("resamples") == 10000,
              "power_binding": power_ok, "trains_binding": trains_ok, "schedule_binding": schedule_ok,
              "pstar_in_ladder": (d.get("pstar") or {}).get("dose_ms") in (40, 50, 60, 70, 80),
              "blocks_allowed": (d.get("stages", {}).get("MX", {}).get("fixed_blocks") in (16, 20, 24, 28, 32)
                                 and d.get("stages", {}).get("M0", {}).get("fixed_blocks") == 1
                                 and d.get("stages", {}).get("M1", {}).get("fixed_blocks") == 2)}
    bad = [k for k, ok in checks.items() if not ok]
    if bad:
        raise DesignMismatch(f"design fields differ from the mx4-1 contract: {bad}")
    return d, sha


def label(p, ci95, ci90):
    """Plan 29.4, applied in order."""
    lo, hi = ci95
    if p < ALPHA and lo >= SESOI:
        return "interference_amplifies_stall_penalty"
    if p < ALPHA and hi <= -SESOI:
        return "interference_reduces_stall_penalty"
    if (lo > 0 or hi < 0) and -SESOI < lo and hi < SESOI:
        return "non_zero_below_sesoi"
    if lo <= 0 <= hi and -SESOI < ci90[0] and ci90[1] < SESOI:
        return "no_meaningful_interaction"
    return "not_determined"


def interaction(vals, blocks, p, bwp, ci95, ci90):
    """vals: {condition: {block: log RMSE or FAILURE}}. ci95/ci90: callables d -> (lo, hi)."""
    cells = ("C0", "BW", p, bwp)
    complete = [b for b in blocks if all(vals[c][b] != stats2.FAILURE for c in cells)]
    d = np.array([(vals[bwp][b] - vals[p][b]) - (vals["BW"][b] - vals["C0"][b]) for b in complete], float)
    out = {"blocks": len(blocks), "complete_blocks": len(complete), "estimand": "finite complete-block interaction"}
    if len(complete) < 2:
        out.update(label="not_estimable")
        return out
    sr = st.signed_rank_exact(d)
    hl = st.paired_hodges_lehmann(d)
    c95, c90 = ci95(d), ci90(d)
    out.update(interactions=[float(x) for x in d], signed_rank=sr, hl_log=hl, hl_ratio=math.exp(hl), ci95=c95, ci90=c90)
    lab = label(sr["p"], c95, c90)
    if len(complete) < COMPLETE_MIN_FRACTION * len(blocks):
        out.update(label=f"descriptive_only({lab})", reason="fewer than 80 % complete blocks")
    else:
        out["label"] = lab
    if len(complete) < len(blocks):
        out["note"] = "blocks with a tracking failure are excluded; no unconditional compound-stress claim"
    return out


def failure_companion(vals, blocks, p, bwp):
    worse = sum(1 for b in blocks if vals[bwp][b] == stats2.FAILURE and vals[p][b] != stats2.FAILURE)
    better = sum(1 for b in blocks if vals[p][b] == stats2.FAILURE and vals[bwp][b] != stats2.FAILURE)
    n = worse + better
    tail = sum(math.comb(n, x) for x in range(0, min(worse, better) + 1)) / 2 ** n if n else 0.5
    return {"bwp_failed_p_completed": worse, "p_failed_bwp_completed": better,
            "sign_test_p_two_sided": min(1.0, 2 * tail) if n else 1.0, "role": "descriptive"}


def analyse(records, design_path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    """Everything comes from the validated frozen design (impl review r1, B2): P*, the MX blocks and the bootstrap."""
    d, design_sha = load_design(design_path, expected_sha256, allow_draft)
    dose = int(d["pstar"]["dose_ms"])
    blocks = list(range(1, d["stages"]["MX"]["fixed_blocks"] + 1))
    seed, resamples = d["analysis"]["bootstrap"]["seed"], d["analysis"]["bootstrap"]["resamples"]
    res = _analyse(records, dose, blocks, seed, resamples)
    res.update(design_version=DESIGN_VERSION, design_sha256=design_sha, power_sha256=d["sample_size"]["evidence_sha256"],
               labels_confirmatory=d["sample_size"].get("labels_confirmatory"), pstar=d["pstar"])
    return res


def _analyse(records, dose, blocks, seed, resamples=10000):
    p, bwp = f"P{dose}", f"BWP{dose}"
    conds = ("C0", "BW", p, bwp)
    require_complete(records, conds, blocks)
    vals = {c: _values(records, c) for c in conds}
    res = {"dose_ms": dose,
           "confirmatory_interaction": interaction(
               vals, blocks, p, bwp,
               ci95=lambda d: st.block_bootstrap_ci(d, resamples=resamples, seed=seed, level=0.95),
               ci90=lambda d: st.block_bootstrap_ci(d, resamples=resamples, seed=seed + 1, level=0.90)),
           "failure_companion": failure_companion(vals, blocks, p, bwp)}
    fin = [b for b in blocks if stats2.FAILURE not in (vals[bwp][b], vals[p][b])]
    if len(fin) >= 2:  # descriptive over the finite pairs (review r4)
        d = np.array([vals[bwp][b] - vals[p][b] for b in fin], float)
        res["bwp_vs_p_descriptive"] = {"pairs": len(fin), "hl_log": st.paired_hodges_lehmann(d),
                                       "ci95": st.block_bootstrap_ci(d, resamples=resamples, seed=seed + 2, level=0.95)}
    else:
        res["bwp_vs_p_descriptive"] = {"pairs": len(fin), "estimable": False}
    res["manipulation_descriptive"] = {
        c: {"actuator_p99_9_ms_median": _median_or_none([r["actuator_p99_9_ms"] for r in records if r["condition"] == c]),
            "missed_period_rate_median": _median_or_none([r["missed_period_rate"] for r in records if r["condition"] == c]),
            "tracking_failures": sum(1 for r in records if r["condition"] == c and r["tracking"] == "FAILURE")}
        for c in conds}
    return res


def stop_rule_sensitivity(records, usage, design_path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    """Plan 43 (as plan 42 for Experiment 6), predeclared and descriptive. `usage`: {(block, condition): {"with_d": n,
    "stopped_ms_per_window": x, "stopped_ms_per_window_all_T": y}} from the accepted MX attempts. Reports per pause cell
    the pulses the T_or_D rule verified with a thread in D (which the all_T rule would not have verified), the commanded
    dose with those pulses counted as zero, and the confirmatory interaction recomputed on the blocks in which neither the
    P* nor the BW+P* run had such a pulse (estimable with >= 6 such blocks). Never changes the confirmatory result."""
    d, _ = load_design(design_path, expected_sha256, allow_draft)
    _, _, p, bwp = conditions(d)
    blocks = list(range(1, d["stages"]["MX"]["fixed_blocks"] + 1))
    per = {}
    for c in (p, bwp):
        u = [usage.get((b, c)) or {} for b in blocks]
        per[c] = {"runs_with_d": sum(1 for x in u if x.get("with_d")), "pulses_with_d": sum(x.get("with_d") or 0 for x in u),
                  "dose_median_ms_per_s": _median_or_none([x.get("stopped_ms_per_window") for x in u]),
                  "dose_all_T_median_ms_per_s": _median_or_none([x.get("stopped_ms_per_window_all_T") for x in u])}
    clean = [b for b in blocks if not (usage.get((b, p)) or {}).get("with_d") and not (usage.get((b, bwp)) or {}).get("with_d")]
    out = {"role": "sensitivity, descriptive (plan 43, as plan 42)", "per_condition": per, "clean_blocks": clean}
    if len(clean) < 6:
        out["interaction_on_clean_blocks"] = {"estimable": False, "reason": f"{len(clean)} clean blocks (< 6)"}
        return out
    vals = {c: _values(records, c) for c in ("C0", "BW", p, bwp)}
    seed, resamples = d["analysis"]["bootstrap"]["seed"], d["analysis"]["bootstrap"]["resamples"]
    out["interaction_on_clean_blocks"] = interaction(
        vals, clean, p, bwp, ci95=lambda x: st.block_bootstrap_ci(x, resamples=resamples, seed=seed + 3, level=0.95),
        ci90=lambda x: st.block_bootstrap_ci(x, resamples=resamples, seed=seed + 4, level=0.90))
    return out
