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
    pmu = manifest["experiment"]["platform"].get("px4_pmu") or {}
    if pmu.get("present") and pmu.get("covered"):  # TASK-041 exploratory mechanism columns: PX4 cores 0-1 summed
        cores = pmu["per_cpu_per_s"].values()
        for k in ("cycles", "mem_access", "l2d_cache_refill", "bus_access"):
            out[f"px4_{k}_per_s"] = sum(c[k] for c in cores)
    if co and "regulator" in co and co["regulator"].get("metrics"):  # TASK-041: true traffic under regulation
        rm = co["regulator"]["metrics"]
        out["reg_true_GBps"] = rm["true_GBps"]
        out["reg_stopped_fraction"] = rm["stopped_fraction_of_time"]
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
           "fixed_design_note": "fixed 15 blocks analysed once; no outcome-dependent extension and no interim analysis",
           "descriptives": {c: {"median": float(np.median(list(v.values()))), "min": min(v.values()), "max": max(v.values()),
                                "sd": float(np.std(list(v.values()), ddof=1))} for c, v in by.items()}}
    blocks = list(range(1, fixed + 1))
    out["friedman"] = st.friedman([[by[c][b] for c in conds] for b in blocks])
    recs = []
    family = len(m["confirmatory_contrasts"])
    alpha = m["statistics"].get("superiority_alpha", 0.05)  # mb-5 splits alpha across two families (review r1, 12)
    for k in m["confirmatory_contrasts"]:
        recs.append((k, st.paired_contrast(by[k["a"]], by[k["b"]], resamples,
                                            m["statistics"].get("bootstrap_seed", 20260921), familywise=True,
                                            family_size=family, alpha=alpha)))
    adj = st.holm([r["signed_rank"]["p"] for _, r in recs])
    out["contrasts"] = {}
    for (k, r), p in zip(recs, adj):
        r = dict(r)
        r.update(evaluate_contrast(r, p, sesoi, familywise=True, family_size=family, alpha=alpha,
                                   direction=m["statistics"].get("superiority_direction", "two-sided")))
        r["meaning"] = k["meaning"]
        out["contrasts"][k["id"]] = r
    # sensitivity: the unpaired analysis of design v1, clearly not the confirmatory result
    unpaired = {}
    groups = {c: [by[c][b] for b in blocks] for c in conds}
    for k in m["confirmatory_contrasts"]:
        rec = st.contrast(groups[k["a"]], groups[k["b"]], min(resamples, 5000), 20260921)
        unpaired[k["id"]] = {"hodges_lehmann_shift": rec["hodges_lehmann_shift"], "hl_ci95": rec["hl_ci95"], "cliffs_delta": rec["cliffs_delta"],
                             "mann_whitney_p": rec["mann_whitney"]["p"]}
    out["sensitivity_unpaired_not_confirmatory"] = unpaired
    secondary = {}
    for name in ("p99_ms", "stdev_ms", "frac_gt_12ms", "frac_gt_15ms", "host_p95_ms", "host_p99_9_ms", "max_ms"):
        bb = {c: _by_block(rows, c, name) for c in conds}
        secondary[name] = {}
        for k in m["confirmatory_contrasts"]:
            r = st.paired_contrast(bb[k["a"]], bb[k["b"]], min(resamples, 3000), 20260921)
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
            for k in m["confirmatory_contrasts"]:
                r = st.paired_contrast(bb[k["a"]], bb[k["b"]], min(resamples, 3000), 20260921)
                perf[name][k["id"]] = {"hodges_lehmann_paired_us": r["hodges_lehmann_paired"], "hl_ci95": r["hl_ci95"]}
    out["exploratory_perf_counter_effect_sizes"] = {"status": "exploratory, no p-values, not in the Holm family", "counters": perf}
    if "equivalence_contrasts" in m or "secondary_contrasts" in m:  # TASK-041 (design mb-5) only
        out.update(analyse_mb5_extras(m, by, rows, conds, fixed, sesoi, resamples))
    return out


def analyse_mb5_extras(m, by, rows, conds, fixed, sesoi, resamples):
    """Design mb-5: preregistered equivalence family, secondary contrasts, dose-response trend, costs and mechanism."""
    seed = m["statistics"].get("bootstrap_seed", 20260921)
    out = {}
    eq = m.get("equivalence_contrasts", [])
    level = 1.0 - 2 * m["statistics"].get("equivalence_alpha", 0.05) / max(1, len(eq))
    res = {}
    for k in eq:
        r = st.paired_contrast(by[k["a"]], by[k["b"]], resamples, seed)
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
    mech = {}
    for key in ("px4_cycles_per_s", "px4_l2d_cache_refill_per_s", "px4_mem_access_per_s", "px4_bus_access_per_s"):
        bb = {c: _by_block(rows, c, key) for c in conds}
        if any(len(v) != fixed for v in bb.values()):
            continue
        mech[key] = {"medians": {c: float(np.median(list(v.values()))) for c, v in bb.items()},
                     "BW_vs_CPU": {x: y for x, y in st.paired_contrast(bb["BW"], bb["CPU"], min(resamples, 5000), seed).items()
                                   if x in ("hodges_lehmann_paired", "hl_ci95", "fraction_blocks_positive")}}
    out["mechanism_px4_pmu_exploratory"] = mech
    return out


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
