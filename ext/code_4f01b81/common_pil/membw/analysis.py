#!/usr/bin/env python3
"""TASK-034 analysis: per-run outcomes recomputed from raw logs, then the frozen confirmatory analysis (designs mb-2 and mb-3).

`run_outcomes` recomputes the primary outcome (target-clock actuator-interval P99.9) and the secondary tail outcomes
from a run's raw event log with the same window and interval definition as common_pil/metrics.py, and cross-checks the
committed manifest. `analyse_blocked` applies mb_matrix_v2.json mechanically and respects the randomised complete blocks:
Friedman omnibus, exact Wilcoxon signed-rank tests on within-block differences, the Hodges-Lehmann estimate of the paired
differences with a bootstrap that resamples whole blocks, Holm across the three contrasts, and an evidence label whose
95 % CI must itself lie beyond the smallest effect of interest. It refuses to run on incomplete or duplicated blocks.
The unpaired analysis survives only as a labelled sensitivity view. Nothing decides significance by range overlap, and
nothing extends the matrix depending on outcomes: the design is a fixed number of blocks analysed once.
"""
import math
from pathlib import Path

import numpy as np

from common_pil import metrics as cwm
from common_pil.events import load_event_log
from common_pil.membw import experiment as mbx
from common_pil.membw import registry
from common_pil.membw import stats as st


class AnalysisError(ValueError):
    """The rows do not form the complete randomised blocks the design requires."""


def run_outcomes(manifest, raw_dir):
    """Recompute outcomes for one run from raw events; cross-check the manifest's own P99.9."""
    log = load_event_log(Path(raw_dir) / "events.jsonl")
    ev = log.events
    sc = manifest["scenario"]
    t_ref = next(e["t_monotonic"] for e in ev if e["kind"] == "hil_sensor_sent")
    lo, hi = t_ref + sc["warmup_s"], min(t_ref + sc["warmup_s"] + sc["measure_s"], ev[-1]["t_monotonic"])
    a_ev = [e for e in ev if e["kind"] == "actuator_received" and lo <= e["t_monotonic"] <= hi]
    tt = [e["target_time_usec"] for e in a_ev if "target_time_usec" in e]
    tiv = [(b - a) / 1e3 for a, b in zip(tt, tt[1:])]
    dup_ts = 0
    inversions = sum(1 for a, b in zip(tt, tt[1:]) if b < a)
    if log.schema == "cw-events-3":   # match metrics.py: frames are ordered by the target clock
        tt = sorted(tt)
        tiv = [(b - a) / 1e3 for a, b in zip(tt, tt[1:])]
        dup_ts = sum(1 for x in tiv if x == 0)
        hil_late = sum(1 for e in ev if e["kind"] == "seq_event" and e["seq_class"] == "late_arrival"
                       and e["message_type"] == "HIL_ACTUATOR_CONTROLS" and lo <= e["t_monotonic"] <= hi)
        dup_ts += max(0, inversions - hil_late)   # target clock stepping backwards with no late-arriving actuator frame to explain it
    dist = cwm.distribution(tiv)
    host = cwm.distribution([b["t_monotonic"] - a["t_monotonic"] for a, b in zip(a_ev, a_ev[1:])])
    man = manifest["metrics"]["target_reported"]["target_actuator_interval"]["interval_ms"] \
        if "target_actuator_interval" in manifest["metrics"]["target_reported"] else \
        manifest["metrics"]["target_reported"]["target_actuator_output_interval"]["interval_ms"]
    out = {
        "run_id": manifest["run_id"], "condition": manifest["experiment"]["condition"], "block": manifest["experiment"]["block"],
        "run_order": manifest["experiment"]["run_order"], "n_intervals": len(tiv),
        "p99_9_ms": dist["p99_9"], "p99_ms": dist["p99"], "p95_ms": dist["p95"], "p50_ms": dist["p50"], "stdev_ms": dist["stdev"],
        "max_ms": dist["max"], "frac_gt_12ms": sum(1 for x in tiv if x > 12.0) / len(tiv),
        "frac_gt_15ms": sum(1 for x in tiv if x > 15.0) / len(tiv),
        "host_p95_ms": host["p95"] * 1e3, "host_p99_9_ms": host["p99_9"] * 1e3,
        "manifest_p99_9_ms": man["p99_9"], "backward_steps": inversions,
        # arrival-order inversions are a property of the wire (two PX4 senders); a target-clock defect is a duplicate stamp
        # (cw-events-3) or an arrival-order inversion (cw-events-2, where the arrival-ordered series is the evidence)
        "target_time_defects": dup_ts if log.schema == "cw-events-3" else inversions,
        "sys_status_cpu_p50": manifest["metrics"]["target_reported"]["target_cpu_load_percent"]["p50"],
    }
    out["manifest_consistent"] = math.isclose(out["p99_9_ms"], man["p99_9"], rel_tol=1e-9, abs_tol=1e-9)
    if log.schema == "cw-events-3":   # the sequence-integrity block is also recomputed from the raw log, not trusted from the manifest
        out["manifest_consistent"] = out["manifest_consistent"] and (
            manifest["metrics"]["host_observed"].get("sequence_integrity") == cwm.sequence_integrity(ev, lo, hi, log.header))
    plat = manifest["experiment"]["platform"]
    pc = plat["perf_window"]["counters"]
    for short, name in mbx.load_matrix(manifest["experiment"]["matrix_id"])["outcomes"]["secondary_perf_counters"]["counters"].items():
        c = pc.get(name)
        for field in ("avg_us", "rms_us", "max_us"):
            out[f"perf_{short}_{field}"] = c[field] if c else None
    out["temp_c_before"], out["temp_c_after"] = plat["temp_c_before"], plat["temp_c_after"]
    out["kernel"] = plat.get("kernel")
    co = manifest["experiment"]["co_runner"]
    if co and co.get("kind") == "app":  # TASK-041 realistic workloads: delivered frame rate is their cost outcome
        out["co_fps_fraction"] = co["metrics"]["fps_fraction"]
    elif co:
        m = co["metrics"]
        out["co_stream_GBps"] = m["stream_bandwidth_GBps"]["aggregate_mean"]
        out["co_cpu_min_fraction"] = m["cpu_demand"]["min_fraction"]
        out["co_cpu_cores"] = m["cpu_demand"]["total_cores"]
        if co.get("kind") == "burst":  # TASK-043 mb-9: the compute family's input and the descriptive stream wall share
            out["co_compute_rate"] = m["compute_rate_units_per_s"]["aggregate_mean"]
            out["co_stream_wall_share"] = m["stream_wall_share_descriptive"]
    pmu = manifest["experiment"]["platform"].get("px4_pmu") or {}
    if pmu.get("present") and pmu.get("covered"):  # TASK-041 exploratory mechanism columns: PX4 cores 0-1 summed
        cores = pmu["per_cpu_per_s"].values()
        for k in ("cycles", "mem_access", "l2d_cache_refill", "bus_access"):
            out[f"px4_{k}_per_s"] = sum(c[k] for c in cores)
    if co and "regulator" in co and co["regulator"].get("metrics"):  # TASK-041: true traffic under regulation
        rm = co["regulator"]["metrics"]
        out["reg_true_GBps"] = rm["true_GBps"]
        out["reg_stopped_fraction"] = rm["stopped_fraction_of_time"]
    ht = plat.get("host_timing")
    if ht is not None:  # mb-7: the host plant's own send-interval tail (diagnostic; the gate itself is per run)
        out["host_send_p99_9_ms"] = (ht.get("sensor_send_interval_ms") or {}).get("p99_9")
    if co and "cpu_quota" in co:  # TASK-041 mb-6: the CPU quota's own record
        out["quota_throttled_fraction"] = co["cpu_quota"].get("throttled_period_fraction")
        out["quota_cores_used"] = co["cpu_quota"].get("cores_used_mean")
    return out


def _group(rows, cond, key):
    return [r.get(key) for r in sorted(rows, key=lambda r: r["block"]) if r["condition"] == cond]


def paired_by_block(rows, a, b, key):
    ra = {r["block"]: r[key] for r in rows if r["condition"] == a}
    rb = {r["block"]: r[key] for r in rows if r["condition"] == b}
    blocks = sorted(set(ra) & set(rb))
    return [ra[k] - rb[k] for k in blocks]


def evaluate_contrast(rec, adj_p, sesoi, *, familywise=False, family_size=3, alpha=0.05, direction="two-sided"):
    """Evidence label. Confirmatory magnitude claims use simultaneous intervals across the three contrasts.

    A CI that excludes 0 but reaches into +/- SESOI supports only "a non-zero shift", and is labelled so; an estimate that is
    merely >= SESOI while its CI reaches below it does not qualify.
    """
    lo, hi = rec[st.familywise_key(family_size, alpha)] if familywise else rec["hl_ci95"]
    interval_name = f"familywise {100.0 * (1.0 - alpha / family_size):.2f}% CI" if familywise else "95% CI"
    excludes_zero = lo > 0 or hi < 0
    # mb-5 preregisters positive superiority (review r2, finding 18): only an interval entirely ABOVE +SESOI qualifies.
    # mb-1..mb-4 keep the two-sided rule they were frozen with.
    beyond = (lo >= sesoi) if direction == "positive" else (lo >= sesoi or hi <= -sesoi)
    within = -sesoi <= lo and hi <= sesoi
    significant = adj_p < alpha
    if significant and beyond:
        verdict = f"effect of at least the SESOI supported ({interval_name} entirely beyond +/-SESOI)"
    elif significant and excludes_zero and within:
        verdict = f"non-zero shift detected, smaller than the SESOI ({interval_name} within +/-SESOI)"
    elif significant and excludes_zero:
        verdict = f"non-zero shift detected; a magnitude of at least the SESOI is not established ({interval_name} reaches into +/-SESOI)"
    elif within:
        verdict = f"no effect larger than SESOI detected ({interval_name} within +/-SESOI; a CI bound, not an equivalence test)"
    else:
        verdict = "inconclusive"
    return {"holm_adjusted_p": adj_p, "ci_excludes_zero": excludes_zero, "ci_beyond_sesoi": beyond,
            "magnitude_interval": interval_name,
            "meets_evidence_rule": bool(significant and beyond), "verdict": verdict}


def require_complete_blocks(rows, conditions, fixed_blocks):
    """Refuse anything but exactly `fixed_blocks` complete blocks with one row per (block, condition)."""
    seen = {}
    for r in rows:
        key = (r["block"], r["condition"])
        if key in seen:
            raise AnalysisError(f"duplicate row for block {key[0]} condition {key[1]}: {seen[key]} and {r.get('run_id')}")
        if r["condition"] not in conditions:
            raise AnalysisError(f"row {r.get('run_id')} has condition {r['condition']}, not one of {list(conditions)}")
        if not 1 <= r["block"] <= fixed_blocks:
            raise AnalysisError(f"row {r.get('run_id')} is in block {r['block']}, outside 1..{fixed_blocks}")
        seen[key] = r.get("run_id")
    missing = [(b, c) for b in range(1, fixed_blocks + 1) for c in conditions if (b, c) not in seen]
    if missing:
        raise AnalysisError(f"incomplete blocks (missing {len(missing)} of {fixed_blocks * len(conditions)} runs, first: {missing[:3]}); "
                            "the confirmatory analysis needs every block complete")


def _by_block(rows, cond, key):
    return {r["block"]: r[key] for r in rows if r["condition"] == cond and r.get(key) is not None}


def analyse_blocked(rows, matrix_id=registry.CURRENT, resamples=10000):
    """Confirmatory analysis of a complete randomised-block matrix (the design's `primary` stage: matrix2 / matrix3)."""
    m = registry.matrix(matrix_id)
    stage = m["stages"][registry.stage_by_role(matrix_id, "primary")]
    conds, fixed = stage["conditions"], stage["fixed_blocks"]
    require_complete_blocks(rows, conds, fixed)
    sesoi = m["statistics"]["smallest_effect_of_interest_ms"]
    key = "p99_9_ms"
    by = {c: _by_block(rows, c, key) for c in conds}
    out = {"design": matrix_id, "design_sha256": registry.matrix_sha256(matrix_id), "blocks": fixed, "runs": len(rows),
           "primary_outcome": m["outcomes"]["primary"]["name"], "analysis_unit": "randomised block (paired within block)",
           "fixed_design_note": f"fixed {fixed} blocks analysed once; no outcome-dependent extension and no interim analysis",
           "descriptives": {c: {"median": float(np.median(list(v.values()))), "min": min(v.values()), "max": max(v.values()),
                                "sd": float(np.std(list(v.values()), ddof=1))} for c, v in by.items()}}
    blocks = list(range(1, fixed + 1))
    out["friedman"] = st.friedman([[by[c][b] for c in conds] for b in blocks])
    recs = []
    family = len(m["confirmatory_contrasts"])
    alpha = m["statistics"].get("superiority_alpha", 0.05)  # mb-5 splits alpha across two families (review r1, 12)
    interp = interpolated(m, rows, key)
    for k in m["confirmatory_contrasts"]:
        sa, sb = pair(k, by, interp)
        if len(sa) < 2:  # mb-8: an interpolated contrast with fewer than two bracketed blocks is not estimable
            recs.append((k, {"blocks": len(sa), "not_estimable": True, "signed_rank": {"p": 1.0}}))
            continue
        recs.append((k, st.paired_contrast(sa, sb, resamples,
                                            m["statistics"].get("bootstrap_seed", 20260921), familywise=True,
                                            family_size=family, alpha=alpha)))
    adj = st.holm([r["signed_rank"]["p"] for _, r in recs])
    out["contrasts"] = {}
    for (k, r), p in zip(recs, adj):
        r = dict(r)
        if r.get("not_estimable"):
            out["contrasts"][k["id"]] = {**r, "holm_adjusted_p": p, "meaning": k["meaning"]}
            continue
        r.update(evaluate_contrast(r, p, sesoi, familywise=True, family_size=family, alpha=alpha,
                                   direction=k.get("direction", m["statistics"].get("superiority_direction", "two-sided"))))
        r["meaning"] = k["meaning"]
        out["contrasts"][k["id"]] = r
    # sensitivity: the unpaired analysis of design v1, clearly not the confirmatory result
    unpaired = {}
    groups = {c: [by[c][b] for b in blocks] for c in conds}
    for k in m["confirmatory_contrasts"]:
        sa, sb = pair(k, by, interp)
        if len(sa) < 2:
            continue
        rec = st.contrast([sa[b] for b in sorted(sa)], [sb[b] for b in sorted(sb)], min(resamples, 5000), 20260921)
        unpaired[k["id"]] = {"hodges_lehmann_shift": rec["hodges_lehmann_shift"], "hl_ci95": rec["hl_ci95"], "cliffs_delta": rec["cliffs_delta"],
                             "mann_whitney_p": rec["mann_whitney"]["p"]}
    out["sensitivity_unpaired_not_confirmatory"] = unpaired
    secondary = {}
    for name in ("p99_ms", "stdev_ms", "frac_gt_12ms", "frac_gt_15ms", "host_p95_ms", "host_p99_9_ms", "max_ms"):
        bb = {c: _by_block(rows, c, name) for c in conds}
        ib = interpolated(m, rows, name)
        secondary[name] = {}
        for k in m["confirmatory_contrasts"]:
            sa, sb = pair(k, bb, ib)
            if len(sa) < 2:
                continue
            r = st.paired_contrast(sa, sb, min(resamples, 3000), 20260921)
            secondary[name][k["id"]] = {"hodges_lehmann_paired": r["hodges_lehmann_paired"], "hl_ci95": r["hl_ci95"]}
    out["secondary_paired_effect_sizes_no_inference"] = secondary
    perf = {}
    for short in m["outcomes"]["secondary_perf_counters"]["counters"]:
        for f in ("avg_us", "rms_us"):
            name = f"perf_{short}_{f}"
            bb = {c: _by_block(rows, c, name) for c in conds}
            if any(len(v) != fixed for v in bb.values()):
                continue
            perf[name] = {"medians": {c: float(np.median(list(v.values()))) for c, v in bb.items()}}
            ib = interpolated(m, rows, name)
            for k in m["confirmatory_contrasts"]:
                sa, sb = pair(k, bb, ib)
                if len(sa) < 2:
                    continue
                r = st.paired_contrast(sa, sb, min(resamples, 3000), 20260921)
                perf[name][k["id"]] = {"hodges_lehmann_paired_us": r["hodges_lehmann_paired"], "hl_ci95": r["hl_ci95"]}
    out["exploratory_perf_counter_effect_sizes"] = {"status": "exploratory, no p-values, not in the Holm family", "counters": perf}
    if "equivalence_contrasts" in m or "secondary_contrasts" in m:  # TASK-041 (designs mb-5, mb-6)
        out.update(analyse_mb5_extras(m, by, rows, conds, fixed, sesoi, resamples, interp))
    if "frontier" in m:  # mb-8 preregistered curvature-robust check, needed by the verdicts
        seed = m["statistics"].get("bootstrap_seed", 20260921)
        primary = {k["id"]: tuple(out["contrasts"][k["id"]][st.familywise_key(family, alpha)])
                   for k in m["confirmatory_contrasts"] if k["b"] == R_INTERP and not out["contrasts"][k["id"]].get("not_estimable")}
        out["curvature_robustness"] = curvature_robustness(m, by, interp, rows, resamples, seed, family, alpha,
                                                           m["statistics"].get("equivalence_alpha", 0.05), sesoi, primary)
    if "quota_calibration" in m:
        out["quota_vs_cap_verdicts"] = mb6_verdicts(out, m)
    return out


def analyse_mb5_extras(m, by, rows, conds, fixed, sesoi, resamples, interp=None):
    """Design mb-5: preregistered equivalence family, secondary contrasts, dose-response trend, costs and mechanism."""
    seed = m["statistics"].get("bootstrap_seed", 20260921)
    out = {}
    eq = m.get("equivalence_contrasts", [])
    level = 1.0 - 2 * m["statistics"].get("equivalence_alpha", 0.05) / max(1, len(eq))
    res = {}
    for k in eq:
        sa, sb = pair(k, by, interp or {})
        if len(sa) < 2:
            res[k["id"]] = {"blocks": len(sa), "not_estimable": True, "equivalence_supported": False, "meaning": k["meaning"],
                            "verdict": "not estimable (fewer than two bracketed blocks)"}
            continue
        r = st.paired_contrast(sa, sb, resamples, seed)
        d = np.array(r["paired_differences"], float)
        ci = st.block_bootstrap_ci(d, resamples=resamples, seed=seed, level=level)
        inside = -sesoi < ci[0] and ci[1] < sesoi
        r.update(equivalence_margin_ms=sesoi, equivalence_ci_level=level, equivalence_ci=ci,
                 equivalence_supported=bool(inside), meaning=k["meaning"],
                 verdict=(f"equivalent within +/-{sesoi} ms (the {100 * level:.1f}% CI lies inside the margin)" if inside
                          else f"equivalence within +/-{sesoi} ms not shown"))
        res[k["id"]] = r
    out["equivalence"] = res
    out["secondary_contrasts_descriptive"] = {
        k["id"]: {x: y for x, y in st.paired_contrast(by[k["a"]], by[k["b"]], min(resamples, 5000), seed).items()
                  if x in ("hodges_lehmann_paired", "hl_ci95", "fraction_blocks_positive", "median_paired_difference")}
        for k in m.get("secondary_contrasts", [])}
    dr = m.get("dose_response")
    if dr:
        order = dr["conditions_in_order"]
        out["dose_response"] = {"order": order, "medians_ms": {c: float(np.median(list(by[c].values()))) for c in order},
                                "page_trend": st.page_trend_exact([[by[c][b] for c in order] for b in range(1, fixed + 1)],
                                                                  permutations=min(resamples * 2, 20000))}
    def med(cond, key):
        vals = [r.get(key) for r in rows if r["condition"] == cond and r.get(key) is not None]
        return float(np.median(vals)) if vals else None
    out["co_runner_costs_medians"] = {c: {"fps_fraction": med(c, "co_fps_fraction"), "reg_true_GBps": med(c, "reg_true_GBps"),
                                          "reg_stopped_fraction": med(c, "reg_stopped_fraction"),
                                          "stream_GBps": med(c, "co_stream_GBps")} for c in conds}
    if "quota_calibration" in m:  # mb-6: the quota's own throttling record
        for c in conds:
            out["co_runner_costs_medians"][c].update(quota_throttled_period_fraction=med(c, "quota_throttled_fraction"),
                                                     quota_cores_used=med(c, "quota_cores_used"))
    mech = {}
    for key in ("px4_cycles_per_s", "px4_l2d_cache_refill_per_s", "px4_mem_access_per_s", "px4_bus_access_per_s"):
        bb = {c: _by_block(rows, c, key) for c in conds}
        if any(len(v) != fixed for v in bb.values()):
            continue
        mech[key] = {"medians": {c: float(np.median(list(v.values()))) for c, v in bb.items()}}
        if "BW" in bb and "CPU" in bb:  # mb-5; mb-6 has no CPU condition
            mech[key]["BW_vs_CPU"] = {x: y for x, y in st.paired_contrast(bb["BW"], bb["CPU"], min(resamples, 5000), seed).items()
                                      if x in ("hodges_lehmann_paired", "hl_ci95", "fraction_blocks_positive")}
    out["mechanism_px4_pmu_exploratory"] = mech
    if "quota_calibration" in m:  # TASK-041 Experiment 3b (design mb-6)
        out.update(mb6_decisions(m, rows, fixed))
    if "frontier" in m:  # TASK-041 Experiment 3c (design mb-8): outcome-blind bracketing and descriptive frontier views
        interp_p = interpolated(m, rows, "p99_9_ms")
        out["frontier_equal_output"] = frontier_summary(m, rows, interp_p)
        out["frontier_throughput_sensitivity"] = throughput_sensitivity(m, rows, interp_p)
        out["frontier_descriptive"] = frontier_descriptive(m, rows, resamples)
        if m["frontier"].get("drift_report"):  # TASK-043 mb-8i (plan 41.35): declared descriptive drift report
            out["frontier_drift_report"] = drift_report(m, rows)
    if "host_timing_gate" in m:  # mb-7 preregistered diagnostic: host send timing must not depend on condition
        hb = {c: _by_block(rows, c, "host_send_p99_9_ms") for c in conds}
        full = sorted(set.intersection(*(set(v) for v in hb.values()))) if hb else []
        out["host_timing_diagnostic"] = {
            "host_send_p99_9_ms_median_by_condition": {c: float(np.median(list(v.values()))) if v else None for c, v in hb.items()},
            "friedman_across_conditions": st.friedman([[hb[c][b] for c in conds] for b in full]) if len(full) >= 2 else None,
            "rule": "descriptive; a Friedman p < 0.05 is reported as possible condition dependence of host timing and the "
                    "rejection incidence by condition is then examined (exclusions_and_attempts.rejected_attempts)"}
    return out


MATCH_RANGE = (0.90, 1.10)       # the median per-block Q/R throughput ratio must lie here
MATCH_BLOCK_RANGE = (0.80, 1.20)  # and at least MATCH_BLOCK_MIN_FRACTION of the per-block ratios here (review r1 of mb-6, M3)
MATCH_BLOCK_MIN_FRACTION = 13 / 15


def matching(m, rows, fixed):
    """Preregistered matching gate (mb-6) on the co-runner's useful output only (stream GB/s or fps fraction)."""
    out = {}
    for q, t in m["quota_calibration"]["targets"].items():
        key = t["measure"]
        val = {(r["condition"], r["block"]): r.get(key) for r in rows}
        ratios = [val[(q, b)] / val[(t["match"], b)] for b in range(1, fixed + 1)
                  if val.get((q, b)) is not None and val.get((t["match"], b))]
        complete = len(ratios) == fixed
        med = float(np.median(ratios)) if complete else None
        inside = sum(MATCH_BLOCK_RANGE[0] <= x <= MATCH_BLOCK_RANGE[1] for x in ratios)
        ok = complete and MATCH_RANGE[0] <= med <= MATCH_RANGE[1] and inside >= MATCH_BLOCK_MIN_FRACTION * fixed - 1e-9
        out[f"{q}/{t['match']}"] = {"measure": key, "median_ratio": med, "per_block_ratios": ratios,
                                    "blocks_within_block_range": inside, "matched": bool(ok)}
    return out


def _spearman(x, y):
    """Spearman's rho with midranks for ties (review r2 of mb-6)."""
    if len(x) <= 2:
        return None
    rx, ry = np.asarray(st.rankdata(list(x)), float), np.asarray(st.rankdata(list(y)), float)
    if rx.std() == 0 or ry.std() == 0:
        return None
    return float(np.corrcoef(rx, ry)[0, 1])


def mb6_decisions(m, rows, fixed):
    """Matching gate plus the preregistered throughput-mismatch sensitivity (descriptive): per confirmatory pair, the
    Spearman correlation between the per-block Q/R throughput ratio and the paired P99.9 difference, and the HL estimate
    restricted to blocks whose ratio lies inside MATCH_RANGE."""
    pairs = matching(m, rows, fixed)
    tail = {(r["condition"], r["block"]): r["p99_9_ms"] for r in rows}
    sens = {}
    for k in m["confirmatory_contrasts"]:
        pr = pairs.get(f"{k['a']}/{k['b']}")
        if pr is None or len(pr["per_block_ratios"]) != fixed:
            continue
        diff = [tail[(k["a"], b)] - tail[(k["b"], b)] for b in range(1, fixed + 1)]
        ratio = pr["per_block_ratios"]
        keep = [d for d, x in zip(diff, ratio) if MATCH_RANGE[0] <= x <= MATCH_RANGE[1]]
        sens[k["id"]] = {"spearman_ratio_vs_paired_difference": _spearman(ratio, diff),
                         "blocks_within_match_range": len(keep),
                         "hodges_lehmann_matched_blocks_only": float(st.paired_hodges_lehmann(np.array(keep))) if keep else None,
                         "status": "sensitivity, descriptive, no inference"}
    return {"matching_gate": {"range": list(MATCH_RANGE), "block_range": list(MATCH_BLOCK_RANGE),
                              "block_min_fraction": MATCH_BLOCK_MIN_FRACTION, "pairs": pairs},
            "throughput_mismatch_sensitivity": sens}


def mb6_verdicts(result, m):
    """Combine the superiority and equivalence families into the single preregistered verdict per contrast."""
    sesoi = m["statistics"]["smallest_effect_of_interest_ms"]
    alpha = m["statistics"]["superiority_alpha"]
    fam = len(m["confirmatory_contrasts"])
    pairs = result["matching_gate"]["pairs"]
    out = {}
    for k in m["confirmatory_contrasts"]:
        sup, eq = result["contrasts"][k["id"]], result["equivalence"][k["id"]]
        lo, hi = sup[st.familywise_key(fam, alpha)] if not sup.get("not_estimable") else (float("-inf"), float("inf"))
        sig = sup["holm_adjusted_p"] < alpha and not sup.get("not_estimable")
        excludes_zero = lo > 0 or hi < 0
        if sig and lo >= sesoi:
            v = "cap_better"
        elif sig and hi <= -sesoi:
            v = "quota_better"
        elif eq["equivalence_supported"]:
            v = "equivalent"
        elif sig and excludes_zero and -sesoi < lo and hi < sesoi:
            v = "non_zero_shift_below_sesoi"
        elif sig and excludes_zero:
            v = "non_zero_shift_magnitude_unresolved"
        else:
            v = "inconclusive"
        if sup.get("not_estimable"):
            v = "not_estimable"
        if k["b"] == R_INTERP:  # mb-8: equal output by interpolation on the regulator curve
            eo = result["frontier_equal_output"][k["id"]]
            matched = eo["equal_output"]
            note = ("quota level not interior to a regulator segment: no equal-output claim" if not eo["interior"] else
                    f"{len(eo['extrapolated_blocks'])} blocks needed extrapolation (max {eo['max_extrapolated_blocks']}): no equal-output claim")
            rob = (result.get("curvature_robustness") or {}).get(k["id"]) or {}
            robust = (rob.get("robust_if") or {}).get(v)
            if v in ("cap_better", "quota_better", "equivalent", "non_zero_shift_below_sesoi") and matched and not robust:
                out[k["id"]] = {"verdict": v, "throughput_matched": matched, "curvature_robust": False,
                                "reported_as": f"{v} (linear-interpolation evidence only: not curvature-robust)"}
                continue
        else:
            matched = pairs[f"{k['a']}/{k['b']}"]["matched"]
            note = "not throughput-matched: no equal-output claim"
        out[k["id"]] = {"verdict": v, "throughput_matched": matched,
                        "reported_as": v if matched else f"{v} ({note})"}
        if k["b"] == R_INTERP:
            out[k["id"]]["curvature_robust"] = bool(robust) if v in ("cap_better", "quota_better", "equivalent",
                                                                       "non_zero_shift_below_sesoi") else None
    return out


R_INTERP = "R_INTERP"


def pair(k, by, interp):
    """(a, b) block->value series of a contrast: plain conditions, or (mb-8) a quota level and, in every block, the
    regulator curve read at the level's stage-wide target throughput t* (all blocks; end segment extended where needed)."""
    if k["b"] == R_INTERP:
        return interp[k["id"]][0], interp[k["id"]][1]
    if "a_minus" in k:  # mb-10: a difference-in-differences contrast, (a - a_minus) versus (b - b_minus), within block
        blocks = sorted(set(by[k["a"]]) & set(by[k["a_minus"]]) & set(by[k["b"]]) & set(by[k["b_minus"]]))
        return ({x: by[k["a"]][x] - by[k["a_minus"]][x] for x in blocks},
                {x: by[k["b"]][x] - by[k["b_minus"]][x] for x in blocks})
    return by[k["a"]], by[k["b"]]


def _session(run_id):
    """Plan 41.35: a run's session is the UTC calendar date of the stamp ending its run id (`...-YYYYMMDDTHHMMSSZ`)."""
    tail = str(run_id or "").rsplit("-", 1)[-1]
    return tail[:8] if len(tail) == 16 and tail[8] == "T" and tail.endswith("Z") else None


def drift_report(m, rows):
    """TASK-043 mb-8i frontier.drift_report (plan 41.35), descriptive only, never gating: the delivered stream of every
    reference point and quota level by block, by within-block position (run_order) and by session (UTC date of the run
    id); the per-block sham ratio (BWRX stream / its stage median); and, per quota level, each block's interpolation
    weight at the stage-wide t* on that block's own reference curve (None where t* lies outside the block's range)."""
    fr = m["frontier"]
    tkey = fr["throughput_measure"]
    conds = list(fr["reference"]) + list(fr["quota_levels"])
    sel = [r for r in rows if r["condition"] in conds and r.get(tkey) is not None]
    group = lambda f: {c: {str(k): float(np.median([r[tkey] for r in sel if r["condition"] == c and f(r) == k]))  # noqa: E731
                           for k in sorted({f(r) for r in sel if r["condition"] == c}, key=str)} for c in conds}
    out = {"by_block": group(lambda r: r["block"]), "by_position": group(lambda r: r.get("run_order")),
           "by_session": group(lambda r: _session(r.get("run_id")))}
    sham = "BWRX" if "BWRX" in fr["reference"] else fr["reference"][-1]
    sb = {r["block"]: r[tkey] for r in sel if r["condition"] == sham}
    sm = float(np.median(list(sb.values()))) if sb else None
    out["sham_ratio_by_block"] = {str(b): v / sm for b, v in sorted(sb.items())} if sm else {}
    weights = {}
    for cid, info in frontier_targets(m, rows).items():
        t, w = info["t_star_GBps"], {}
        for b in sorted({r["block"] for r in sel}):
            pts = sorted((r[tkey], r["condition"]) for r in sel if r["block"] == b and r["condition"] in fr["reference"])
            seg = next(((a, c) for a, c in zip(pts, pts[1:]) if a[0] <= t <= c[0] and c[0] > a[0]), None)
            w[str(b)] = None if seg is None else (t - seg[0][0]) / (seg[1][0] - seg[0][0])
        weights[cid] = {"t_star_GBps": t, "weight_by_block": w}
    out["interpolation_weight_by_block"] = weights
    out["rule"] = "descriptive (plan 41.35): not gating, not part of any verdict"
    return out


def frontier_targets(m, rows):
    """Outcome-blind (co-runner throughput only), one value per quota level for the whole stage (review r1 of mb-8, B1:
    no per-block selection): t* = the median of the quota level's delivered stream GB/s over all blocks; its segment is
    the adjacent pair of regulator reference points (by their median throughput) that brackets t*; w is t*'s position
    on that segment (0 = lower point, 1 = upper point)."""
    fr = m.get("frontier")
    out = {}
    if not fr:
        return out
    tkey = fr["throughput_measure"]
    med = lambda c: float(np.median([r[tkey] for r in rows if r["condition"] == c and r.get(tkey) is not None]))
    refs = sorted((med(c), c) for c in fr["reference"])
    lo_w, hi_w = fr["interior_weight_range"]
    for k in m["confirmatory_contrasts"]:
        if k["b"] != R_INTERP:
            continue
        t = med(k["a"])
        seg = next(((a, b) for a, b in zip(refs, refs[1:]) if a[0] <= t <= b[0]), None)
        w = None if seg is None or seg[1][0] == seg[0][0] else (t - seg[0][0]) / (seg[1][0] - seg[0][0])
        out[k["id"]] = {"quota_level": k["a"], "t_star_GBps": t, "reference_medians_GBps": {c: x for x, c in refs},
                        "segment": [seg[0][1], seg[1][1]] if seg else None, "weight": w,
                        "interior": w is not None and lo_w <= w <= hi_w}
    return out


def interpolated(m, rows, key):
    """{contrast id: (quota series, regulator series at t*, blocks where t* lay outside the block's reference range,
    the block's lower and upper local reference values)}
    for metric `key`, over ALL blocks (mb-8). In each block the reference points (block throughput, metric) are sorted by
    throughput and joined piecewise-linearly; outside the block's range the end segment is extended linearly (counted)."""
    out = {}
    tg = frontier_targets(m, rows)
    if not tg:
        return out
    tkey = m["frontier"]["throughput_measure"]
    val = {(r["condition"], r["block"]): r for r in rows}
    blocks = sorted({r["block"] for r in rows})
    for cid, info in tg.items():
        t = info["t_star_GBps"]
        a_s, b_s, ext, lo_s, hi_s = {}, {}, [], {}, {}
        for b in blocks:
            ya = (val.get((info["quota_level"], b)) or {}).get(key)
            pts = sorted((val[(c, b)].get(tkey), val[(c, b)].get(key)) for c in m["frontier"]["reference"] if (c, b) in val)
            if ya is None or len(pts) < 2 or any(x is None or y is None for x, y in pts):
                continue
            if t < pts[0][0] or t > pts[-1][0]:
                ext.append(b)
            seg = next(((p, q) for p, q in zip(pts, pts[1:]) if p[0] <= t <= q[0]), None)
            if seg is None:
                seg = (pts[0], pts[1]) if t < pts[0][0] else (pts[-2], pts[-1])
            (t0, y0), (t1, y1) = seg
            a_s[b], b_s[b] = ya, (y0 if t1 == t0 else y0 + (y1 - y0) * (t - t0) / (t1 - t0))
            lo_s[b], hi_s[b] = y0, y1  # this block's own bracketing (or extended end) reference points
        out[cid] = (a_s, b_s, ext, lo_s, hi_s)
    return out


def frontier_summary(m, rows, interp):
    """Equal-output status per interpolated contrast: t* interior to its segment (matrix range) and at most
    `max_extrapolated_blocks` blocks needing the end-segment extension."""
    fr = m["frontier"]
    out = {}
    for cid, info in frontier_targets(m, rows).items():
        ext = interp.get(cid, ({}, {}, [], {}, {}))[2]
        out[cid] = {**info, "extrapolated_blocks": sorted(ext), "max_extrapolated_blocks": fr["max_extrapolated_blocks"],
                    "equal_output": bool(info["interior"] and len(ext) <= fr["max_extrapolated_blocks"])}
    return out


def curvature_robustness(m, by, interp, rows, resamples, seed, family, alpha, eq_alpha, sesoi, primary):
    """Preregistered curvature-robust check (reviews r1-r2 of mb-8). Under the stated assumption that the regulator's tail
    does not improve as its throughput rises, in each block the regulator's value at t* lies between that block's own two
    bracketing reference points (local segment) whatever the curve's shape. The quota level is compared, within block over
    all blocks, with the local lower and local upper point. A block that needed extrapolation is not bounded, so any such
    block makes every verdict of the contrast non-robust. Endpoint equivalence CIs are Bonferroni-adjusted for the two
    endpoints (level 1 - 2 x eq_alpha / (family x 2)); the direction of a non-zero shift is that of the primary CI."""
    out = {}
    eq_level = 1.0 - 2 * eq_alpha / (family * 2)
    for cid, (q, _, ext, lo_s, hi_s) in interp.items():
        if len(q) < 2:
            out[cid] = {"available": False}
            continue
        rec = {"extrapolated_blocks": sorted(ext), "endpoint_equivalence_ci_level": eq_level}
        for name, ref in (("vs_local_lower_point", lo_s), ("vs_local_upper_point", hi_s)):
            r = st.paired_contrast(q, ref, resamples, seed, familywise=True, family_size=family, alpha=alpha)
            d = np.array(r["paired_differences"], float)
            rec[name] = {"hodges_lehmann_paired": r["hodges_lehmann_paired"],
                         "familywise_ci": r[st.familywise_key(family, alpha)],
                         "equivalence_ci": st.block_bootstrap_ci(d, resamples=resamples, seed=seed, level=eq_level)}
        lo_fw, hi_fw = rec["vs_local_lower_point"]["familywise_ci"], rec["vs_local_upper_point"]["familywise_ci"]
        lo_eq, hi_eq = rec["vs_local_lower_point"]["equivalence_ci"], rec["vs_local_upper_point"]["equivalence_ci"]
        bounded = not ext
        p_lo, p_hi = primary.get(cid, (float("-inf"), float("inf")))
        eq_both = hi_eq[0] > -sesoi and lo_eq[1] < sesoi
        rec["robust_if"] = {
            "cap_better": bool(bounded and hi_fw[0] >= sesoi),     # quota worse even than the local upper point
            "quota_better": bool(bounded and lo_fw[1] <= -sesoi),  # quota better even than the local lower point
            "equivalent": bool(bounded and eq_both),
            "non_zero_shift_below_sesoi": bool(bounded and eq_both and (
                (p_lo > 0 and hi_fw[0] > 0) or (p_hi < 0 and lo_fw[1] < 0)))}
        rec["available"] = True
        out[cid] = rec
    return out


def throughput_sensitivity(m, rows, interp):
    """Descriptive: per interpolated contrast, the Spearman correlation between a block's quota-throughput deviation from
    t* and its paired difference (quota minus regulator at t*)."""
    tkey = m["frontier"]["throughput_measure"]
    out = {}
    for cid, info in frontier_targets(m, rows).items():
        a, b = interp.get(cid, ({}, {}, [], {}, {}))[:2]
        thr = {r["block"]: r.get(tkey) for r in rows if r["condition"] == info["quota_level"]}
        ks = [k for k in sorted(a) if thr.get(k) is not None]
        out[cid] = {"spearman_throughput_deviation_vs_paired_difference":
                    _spearman([thr[k] - info["t_star_GBps"] for k in ks], [a[k] - b[k] for k in ks]),
                    "status": "descriptive, no inference"}
    return out


def frontier_descriptive(m, rows, resamples=10000):
    """mb-8 descriptive views (no inference): per-condition median (throughput, P99.9) points, and the nearest-reference
    sensitivity (quota level minus the regulator point nearest in throughput within the block)."""
    fr = m["frontier"]
    tkey = fr["throughput_measure"]
    conds = fr["reference"] + fr["quota_levels"]
    pts = {c: {"throughput_median": float(np.median([r[tkey] for r in rows if r["condition"] == c and r.get(tkey) is not None])),
               "p99_9_median_ms": float(np.median([r["p99_9_ms"] for r in rows if r["condition"] == c]))} for c in conds}
    val = {(r["condition"], r["block"]): r for r in rows}
    near = {}
    for q in fr["quota_levels"]:
        d = []
        for b in sorted({r["block"] for r in rows}):
            rq = val.get((q, b))
            refs = [val[(c, b)] for c in fr["reference"] if (c, b) in val and val[(c, b)].get(tkey) is not None]
            if rq is None or rq.get(tkey) is None or not refs:
                continue
            rn = min(refs, key=lambda r: abs(r[tkey] - rq[tkey]))
            d.append(rq["p99_9_ms"] - rn["p99_9_ms"])
        if len(d) >= 2:
            d = np.array(d)
            near[q] = {"blocks": len(d), "hodges_lehmann_paired": st.paired_hodges_lehmann(d),
                       "hl_ci95": st.block_bootstrap_ci(d, resamples=min(resamples, 5000), seed=20260921)}
    return {"points": pts, "nearest_reference_sensitivity": near, "status": "descriptive, no inference"}


def rejection_incidence(attempts_by_slot_condition):
    """{condition: {'measured': n, 'rejected': k}} -> Fisher exact p for differential rejection across two conditions."""
    return attempts_by_slot_condition


def fisher_exact_2x2(a, b, c, d):
    """Two-sided Fisher exact p for [[a, b], [c, d]] (sum of tables no more likely than the observed)."""
    n1, n2, k = a + b, c + d, a + c
    total = math.comb(n1 + n2, k)

    def prob(x):
        return math.comb(n1, x) * math.comb(n2, k - x) / total
    obs = prob(a)
    return min(1.0, sum(prob(x) for x in range(max(0, k - n2), min(n1, k) + 1) if prob(x) <= obs + 1e-12))


def pilot_gates(rows, attempts_slots, matrix=None):
    """Numeric pilot gates (P1, P3) from valid pilot rows. P2/P4 are per-run manifest rules (see pilot_report.py).

    The positive control is `matrix["positive_control"]` (PC in design v1, PC2 in v2); C0 and the positive control are
    compared within the same pilot, and every positive-control run must exceed the largest C0 value by >= 1 ms.
    """
    m = matrix or registry.matrix(registry.CURRENT)
    stage = next(st for st in m["stages"].values() if st["role"] == "pilot")
    blocks = stage.get("fixed_blocks", stage.get("max_blocks"))
    pc_name = m.get("positive_control", "PC")
    c0 = _group(rows, "C0", "p99_9_ms")
    pc = _group(rows, pc_name, "p99_9_ms")
    g = {"positive_control": pc_name}
    g["P3_backward_steps_zero"] = all(r.get("target_time_defects", r["backward_steps"]) == 0 for r in rows)
    g["P3_c0_sd_ms"] = float(np.std(c0, ddof=1)) if len(c0) > 1 else None
    g["P3_c0_sd_ok"] = g["P3_c0_sd_ms"] is not None and g["P3_c0_sd_ms"] <= 0.5
    g["P3_pc_minus_c0_max_ms"] = (min(pc) - max(c0)) if pc and c0 else None
    g["P3_pc_detectable"] = g["P3_pc_minus_c0_max_ms"] is not None and g["P3_pc_minus_c0_max_ms"] >= 1.0
    slots = blocks * len(stage["conditions"])
    g["P1_valid_runs"] = len(rows)
    g["P1_ok"] = len(rows) >= slots - 2
    g["all_numeric_gates_pass"] = all([g["P3_backward_steps_zero"], g["P3_c0_sd_ok"], g["P3_pc_detectable"], g["P1_ok"]])
    return g
