"""Confirmatory analysis and pilot report of the `rq4-mx-1` experiment (host-only, read-only on preserved evidence).

Every number is recomputed from raw files: the campaign hash chain is re-verified attempt by attempt
(`evidence.verify_attempt`), and each outcome is recomputed from the raw armed event log
(`armed_metrics.extract_armed_metrics`), never read from a manifest. The statistics are TASK-034's validated
`common_pil/membw/stats.py` (vendored byte-identically): exact signed-rank, paired Hodges-Lehmann, block bootstrap.

    python3 -m common_pil.armed_matrix.analysis report --root evidence/runs/task035/mx1-mx --out REPORT.json
    python3 -m common_pil.armed_matrix.analysis pilot --m0 ROOT --m1 ROOT --out PILOT.json
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from common_pil import armed_metrics, armed_spec
from common_pil.armed_events import load_armed_log
from common_pil.armed_matrix import design, evidence
from common_pil.membw import stats

L_SUPPORTED = "effect of at least the SESOI supported"
L_SMALL = "non-zero shift detected, smaller than the SESOI"
L_NONZERO = "non-zero shift detected; a magnitude of at least the SESOI is not established"
L_WITHIN = "no effect larger than the SESOI detected (a CI bound, not an equivalence test)"
L_INCONCLUSIVE = "inconclusive"


class Fail(RuntimeError):
    """An analysis-input inconsistency: stop, do not proceed or approximate."""


def label(p, ci, sesoi):
    lo, hi = ci
    excludes_zero = lo > 0 or hi < 0
    beyond = lo >= sesoi or hi <= -sesoi
    within = -sesoi <= lo and hi <= sesoi
    if p < 0.05 and beyond:
        return L_SUPPORTED
    if p < 0.05 and excludes_zero and within:
        return L_SMALL
    if p < 0.05 and excludes_zero:
        return L_NONZERO
    if within:
        return L_WITHIN
    return L_INCONCLUSIVE


# ------------------------------------------------------------------------------------------------------ loading
def load_campaign(root, stage, spec=None, digest=None, *, require_frozen=True):
    """Fail-closed load of one campaign root: pins, binding, schedule, and a full replay of every attempt."""
    root = Path(root)
    if spec is None:
        spec, digest = design.load_spec()
    design.verify_pins(spec, require_frozen=require_frozen)
    design.verify_scenario(spec)
    sched = design.campaign_schedule(spec, stage)
    camp = json.loads((root / design.CAMPAIGN_NAME).read_text())
    want = {"spec_sha256": digest, "stage": stage, "schedule_sha256": design.schedule_sha256(sched)}
    if camp != want:
        raise design.Stop(f"campaign binding mismatch: {camp} vs {want}")
    rows = {s["slot"]: s for s in sched}
    attempts = []
    for slot, items in design.read_attempts(root, sched, digest).items():
        for n, d, _res in items:
            res = evidence.verify_attempt(d, spec, digest, stage, rows[slot], n)
            attempts.append({**res, "dir": d})
    attempts.sort(key=lambda a: (a["block"], a["position"], a["attempt"]))
    return spec, digest, sched, attempts


# ------------------------------------------------------------------------------------------------------ outcomes
SECONDARY_PATHS = {
    "tracking_rmse_3d_hold_m": ("tracking", "windows", "hold", "rmse_3d_m"),
    "tracking_rmse_3d_step_m": ("tracking", "windows", "step", "rmse_3d_m"),
    "tracking_rmse_3d_square_m": ("tracking", "windows", "square", "rmse_3d_m"),
    "tracking_rmse_3d_final_hold_m": ("tracking", "windows", "final_hold", "rmse_3d_m"),
    "step_overshoot_percent": ("step_response", "overshoot_percent"),
    "step_rise_time_10_90_s": ("step_response", "rise_time_10_90_s"),
    "step_settling_time_s": ("step_response", "settling_time_s"),
    "step_steady_state_error_m": ("step_response", "steady_state_error_m"),
    "estimate_rmse_3d_m": ("estimate", "position", "rmse_3d_m"),
    "px4_view_rmse_3d_m": ("px4_view", "rmse_3d_m"),
    "actuator_interval_p99_ms": ("actuator_timing", "interval_ms", "p99"),
    "actuator_interval_stdev_ms": ("actuator_timing", "interval_ms", "stdev"),
    "actuator_fraction_above_10ms": ("actuator_timing", "exceedance", "1x", "fraction"),
    "actuator_fraction_above_15ms": ("actuator_timing", "exceedance", "1.5x", "fraction"),
    "actuator_deadline_miss_rate": ("actuator_timing", "deadline_miss", "miss_rate"),
    "host_arrival_p99_9_ms": ("actuator_timing", "host_arrival_interval_ms", "p99_9"),
    "control_effort_differential_rms": ("control_effort_armed", "differential_rms"),
}


def _get(m, path):
    for k in path:
        if not isinstance(m, dict) or k not in m:
            return None
        m = m[k]
    return m if isinstance(m, (int, float)) and not isinstance(m, bool) and math.isfinite(m) else None


def run_outcomes(attempt_dir):
    """Every outcome of one attempt, recomputed from its raw armed log. The primary and the manipulation variable
    are required; secondaries that a run cannot define (for example a settling time that never settled) are None."""
    scenario = armed_spec.load_armed_scenario()
    d = Path(attempt_dir)
    rs = json.loads((d / "live" / "run_summary.json").read_text())
    log = load_armed_log(str(d / "live" / rs["log"]))
    m = armed_metrics.extract_armed_metrics(log, scenario)
    tr = m["tracking"]
    if not tr.get("available") or tr.get("truncated"):
        raise Fail(f"{d.name}: the tracking span is unavailable or truncated")
    out = {"tracking_rmse_3d_m": tr["overall"]["rmse_3d_m"],
           "actuator_interval_p99_9_ms": _get(m, ("actuator_timing", "interval_ms", "p99_9")),
           "log_sha256": log.source_sha256}
    if out["actuator_interval_p99_9_ms"] is None:
        raise Fail(f"{d.name}: the actuator cadence is unavailable")
    for name, path in SECONDARY_PATHS.items():
        out[name] = _get(m, path)
    return out


# ------------------------------------------------------------------------------------------------------ helpers
def fisher_exact_2x2(a, b, c, d):
    """Two-sided exact test on [[a, b], [c, d]] (sum of the probabilities of tables no more probable than observed)."""
    r1, r2, c1, n = a + b, c + d, a + c, a + b + c + d
    lc = lambda x, y: math.lgamma(x + 1) - math.lgamma(y + 1) - math.lgamma(x - y + 1)  # noqa: E731

    def logp(x):
        return lc(r1, x) + lc(r2, c1 - x) - lc(n, c1)
    obs, p = logp(a), 0.0
    for x in range(max(0, c1 - r2), min(r1, c1) + 1):
        if logp(x) <= obs + 1e-9:
            p += math.exp(logp(x))
    return min(1.0, p)


def spearman(x, y):
    if len(x) < 3:
        return None
    rx, ry = stats.rankdata(x), stats.rankdata(y)
    if np.std(rx) == 0 or np.std(ry) == 0:
        return None
    return float(np.corrcoef(rx, ry)[0, 1])


def frequency_summary(samples):
    """Median, min, max and the fractions of core readings at the minimum and at the maximum (descriptive)."""
    flat = [int(v) for s in samples for v in s if v is not None]
    if not flat:
        return {"samples": 0}
    lo, hi = min(flat), max(flat)
    return {"samples": len(samples), "core_readings": len(flat), "median_khz": float(np.median(flat)),
            "min_khz": lo, "max_khz": hi, "fraction_at_min": sum(v == lo for v in flat) / len(flat),
            "fraction_at_max": sum(v == hi for v in flat) / len(flat)}


def _accepted_by_block(attempts):
    by = {}
    for a in attempts:
        if a["status"] != "ACCEPTED":
            continue
        by.setdefault(a["block"], {})[a["condition"]] = a
    return by


def seed_int(seed):
    """The vendored bootstrap needs an integer seed: the first 8 bytes of the SHA-256 of the declared seed string."""
    return int.from_bytes(hashlib.sha256(str(seed).encode()).digest()[:8], "big")


def contrast(values_bw, values_c0, resamples, seed, sesoi=None):
    rec = stats.paired_contrast(values_bw, values_c0, resamples=resamples, seed=seed_int(seed))
    if sesoi is not None:
        rec["sesoi"] = sesoi
        rec["label"] = label(rec["signed_rank"]["p"], rec["hl_ci95"], sesoi)
    return rec


def _clean(o):
    return json.loads(json.dumps(o, default=str))


def interpretation(spec, reproduced, lab, hl):
    """The predeclared reading of (manipulation reproduced?, label, sign of the shift); nothing is decided afterwards."""
    tab = spec["analysis"]["interpretation_table"]
    if not reproduced:
        return {"case": "manipulation_not_reproduced", "label": lab, "text": tab["manipulation_not_reproduced"]}
    lid = tab["label_to_id"][lab]
    entry = tab["when_manipulation_reproduced"][lid]
    sign = "positive" if hl > 0 else "negative"
    text = entry[sign] if isinstance(entry, dict) else entry
    if isinstance(entry, dict) and hl == 0:
        return {"case": f"manipulation_reproduced_{lid}_zero", "label": lab, "text": tab["zero_shift"]}
    return {"case": f"manipulation_reproduced_{lid}" + (f"_{sign}" if isinstance(entry, dict) else ""),
            "label": lab, "text": text}


def assert_closed(root, spec, digest, sched):
    """One analysis at completion: refuse while any slot is still open (a STOP or exhaustion needs its diagnosis first)."""
    by_slot = design.read_attempts(root, sched, digest)
    if design.next_action(spec, sched, by_slot, design.cleared_attempts(root)) is not None:
        raise design.Stop("the campaign still has open slots: the analysis runs once, at completion")


# ------------------------------------------------------------------------------------------------------ report
def build_report(spec, digest, sched, attempts, *, resamples=None):
    cfg = design.stage_cfg(spec, "MX")
    an = spec["analysis"]
    resamples = resamples or an["resamples"]
    seed = an["seed"]
    stops = [a["dir"].name for a in attempts if a["status"] == "STOPPED"]
    by_block = _accepted_by_block(attempts)
    complete = sorted(b for b, c in by_block.items() if set(c) == set(design.CONDITIONS))
    rep = {"matrix_version": spec["matrix_version"], "spec_sha256": digest, "stage": "MX",
           "n_attempts": len(attempts),
           "attempts_by_status": {s: sum(1 for a in attempts if a["status"] == s)
                                  for s in ("ACCEPTED", "INVALID", "ABORTED", "STOPPED")},
           "stopped_attempts": stops, "complete_blocks": complete,
           "incomplete_blocks": sorted(set(range(1, cfg["fixed_blocks"] + 1)) - set(complete)),
           "minimum_complete_blocks": cfg["min_complete_blocks"]}
    # attempts and rejections by condition, with the exact test on differential invalid incidence
    per_cond = {c: {"accepted": 0, "invalid": 0, "stopped": 0, "aborted": 0, "stopped_measured": 0}
                for c in design.CONDITIONS}
    for a in attempts:
        per_cond[a["condition"]][a["status"].lower()] += 1
        if a["status"] == "STOPPED" and a["measured"]:
            per_cond[a["condition"]]["stopped_measured"] += 1
    # a measured STOP is an unusable attempt like an INVALID one: dropping either from the paired analysis can select
    # the surviving blocks, so both count in the differential test
    inv = {c: (per_cond[c]["accepted"], per_cond[c]["invalid"] + per_cond[c]["stopped_measured"])
           for c in design.CONDITIONS}
    rep["attempts_by_condition"] = per_cond
    rep["exclusions"] = {"blocks_excluded": rep["incomplete_blocks"], "stopped_attempts": stops,
                         "note": "blocks missing from the paired analysis because a slot was STOPPED, exhausted or "
                                 "never completed; a treatment-caused outcome may be among them"}
    rep["differential_invalidity"] = {
        "table_accepted_vs_unusable": inv,
        "fisher_exact_p": fisher_exact_2x2(inv["C0"][0], inv["C0"][1], inv["BW"][0], inv["BW"][1])}
    rep["invalid_attempts"] = [{"attempt": a["dir"].name, "condition": a["condition"], "blockers": a["blockers"]}
                               for a in attempts if a["status"] == "INVALID"]
    if len(complete) < cfg["min_complete_blocks"]:
        rep["primary"] = {"status": "incomplete", "complete_blocks": len(complete),
                          "note": "fewer than the minimum complete blocks: no confirmatory inference"}
        return _clean(rep)
    outs = {(b, c): run_outcomes(by_block[b][c]["dir"]) for b in complete for c in design.CONDITIONS}
    sub = [r for r in sched if r["block"] in complete]
    rep["analyzed_block_balance"] = design.balance_report(sub)

    def pair(name):
        bw = {b: outs[(b, "BW")][name] for b in complete}
        c0 = {b: outs[(b, "C0")][name] for b in complete}
        if any(v is None for v in list(bw.values()) + list(c0.values())):
            return None
        return bw, c0
    prim = spec["outcomes"]["primary"]
    bw, c0 = pair("tracking_rmse_3d_m")
    p = contrast(bw, c0, resamples, f"{seed}/primary", prim["sesoi_m"])
    p.update({"status": "complete", "outcome": prim["name"], "contrast": prim["contrast"], "blocks": complete,
              "sesoi_m": prim["sesoi_m"], "resamples": resamples, "seed": f"{seed}/primary"})
    rep["primary"] = p
    man = spec["outcomes"]["manipulation_check"]
    bw, c0 = pair("actuator_interval_p99_9_ms")
    m = contrast(bw, c0, resamples, f"{seed}/manipulation")
    m["reproduced"] = bool(m["hodges_lehmann_paired"] >= man["min_shift_ms"]
                           and m["fraction_blocks_positive"] >= man["min_fraction_positive"]
                           and m["signed_rank"]["p"] < 0.05)
    m["criterion"] = man["reproduced_if"]
    rep["manipulation_check"] = m
    rep["interpretation"] = interpretation(spec, m["reproduced"], p["label"], p["hodges_lehmann_paired"])
    rep["selection_risk_flag"] = bool(rep["differential_invalidity"]["fisher_exact_p"] < 0.10)
    if rep["selection_risk_flag"]:
        rep["interpretation"]["caveat"] = spec["analysis"]["selection_risk_flag"]
    if rep["incomplete_blocks"]:
        rep["interpretation"]["caveat_exclusions"] = (
            f"blocks {rep['incomplete_blocks']} are missing from the paired analysis (STOPPED, exhausted or "
            f"incomplete slots: {stops or 'none STOPPED'}); a treatment-caused outcome may be among them and this "
            f"contrast is conditional on completion")
    sec = {}
    for name in SECONDARY_PATHS:
        pr = pair(name)
        sec[name] = {"available": False} if pr is None else {
            **contrast(pr[0], pr[1], resamples, f"{seed}/secondary/{name}"), "descriptive": True, "available": True}
    rep["secondary_descriptive"] = sec
    valid = [(outs[(b, c)]["actuator_interval_p99_9_ms"], outs[(b, c)]["tracking_rmse_3d_m"])
             for b in complete for c in design.CONDITIONS]
    rep["exploratory_association"] = {
        "spearman_actuator_p99_9_vs_tracking_rmse": spearman([v[0] for v in valid], [v[1] for v in valid]),
        "runs": len(valid), "note": spec["outcomes"]["exploratory_association"]}
    freq = {c: [] for c in design.CONDITIONS}
    for b in complete:
        for c in design.CONDITIONS:
            ps = json.loads((by_block[b][c]["dir"] / "platform" / "platform_session.json").read_text())
            freq[c] += [s["khz"] for s in ps.get("frequency_samples") or []]
    rep["frequency_summary_by_condition"] = {c: frequency_summary(freq[c]) for c in design.CONDITIONS}
    covs = {c: [] for c in design.CONDITIONS}
    os_ids = set()
    for b in complete:
        for c in design.CONDITIONS:
            ps = json.loads((by_block[b][c]["dir"] / "platform" / "platform_session.json").read_text())
            go = ps.get("at_go") or {}
            covs[c].append({"temp_c_at_go": evidence.parse_temp_c(go.get("temp_c")), "khz_at_go": go.get("cpu_freq_khz")})
            os_ids.add((ps["before"].get("kernel"), ps["before"].get("libc")))
            co = ps.get("co_runner") or {}
            if co:
                os_ids.add(("mb1_binary", (co.get("build") or {}).get("binary_sha256")))
    rep["covariates_at_go"] = covs
    rep["platform_identity_constant"] = {"constant": len({x for x in os_ids if x[0] != "mb1_binary"}) <= 1
                                         and len({x for x in os_ids if x[0] == "mb1_binary"}) <= 1,
                                         "identities": sorted(map(str, os_ids)),
                                         "note": "recorded, not gated (design run_hygiene.covariates_recorded_not_gated)"}
    rep["per_run"] = [{"attempt": by_block[b][c]["dir"].name, "block": b, "condition": c, **outs[(b, c)]}
                      for b in complete for c in design.CONDITIONS]
    rep["not_measured"] = spec["outcomes"]["not_measured"]
    return _clean(rep)


# ------------------------------------------------------------------------------------------------------ pilot
def pilot_facts(attempt_dir):
    """The ONLY quantities the pilot report may read from an armed run: the timing manipulation variable, whether the
    tracking span was complete, and failsafe activations. No tracking-quality value is read (design pilot_decision)."""
    scenario = armed_spec.load_armed_scenario()
    d = Path(attempt_dir)
    rs = json.loads((d / "live" / "run_summary.json").read_text())
    m = armed_metrics.extract_armed_metrics(load_armed_log(str(d / "live" / rs["log"])), scenario)
    return {"actuator_interval_p99_9_ms": _get(m, ("actuator_timing", "interval_ms", "p99_9")),
            "tracking_span_untruncated": bool(m["tracking"].get("available") and not m["tracking"].get("truncated")),
            "failsafe_activations": m["vehicle"].get("failsafe_activations"), "outcome": m["outcome"]["outcome"]}


def pilot_report(m0, m1):
    """Feasibility, validity and manipulation report for the two pilot stages. P6 is a human decision and is only
    recorded as pending. Deliberately reports no tracking-quality contrast or effect size."""
    (spec, digest, s0, a0), (_, _, s1, a1) = m0, m1
    man = spec["outcomes"]["manipulation_check"]
    p = {}
    m0_ok = all(any(a["slot"] == s["slot"] and a["status"] == "ACCEPTED" for a in a0) for s in s0)
    acc1 = {s["slot"]: [a for a in a1 if a["slot"] == s["slot"] and a["status"] == "ACCEPTED"] for s in s1}
    stops = [a["dir"].name for a in a0 + a1 if a["status"] == "STOPPED"]
    p["P1"] = {"pass": bool(m0_ok and sum(1 for v in acc1.values() if v) >= 3 and not stops),
               "m0_all_slots_accepted": m0_ok, "m1_slots_accepted": sum(1 for v in acc1.values() if v),
               "of": len(s1), "stopped": stops}
    bw_acc = [a for a in a0 + a1 if a["condition"] == "BW" and a["status"] == "ACCEPTED"]
    p["P2"] = {"pass": bool(bw_acc), "accepted_bw_runs": len(bw_acc),
               "note": "co-runner gates are part of ACCEPTED (evidence.classify), so an accepted BW run passed them"}
    facts = {a["dir"].name: pilot_facts(a["dir"]) for a in a1 if a["status"] == "ACCEPTED"}
    p["P3"] = {"pass": bool(a1) and all(a["detail"].get("abort_code") is None for a in a1)
               and all((f["failsafe_activations"] or 0) == 0 for f in facts.values()),
               "aborts": [a["dir"].name for a in a1 if a["detail"].get("abort_code")]}
    by = {}
    for a in a1:
        if a["status"] == "ACCEPTED":
            by.setdefault(a["block"], {})[a["condition"]] = a
    blocks = {}
    for b, c in sorted(by.items()):
        if set(c) == set(design.CONDITIONS):
            diff = facts[c["BW"]["dir"].name]["actuator_interval_p99_9_ms"] - facts[c["C0"]["dir"].name]["actuator_interval_p99_9_ms"]
            blocks[b] = {"bw_minus_c0_actuator_p99_9_ms": diff, "reproduced": diff >= man["min_shift_ms"]}
    p["P4"] = {"pass": bool(blocks) and all(v["reproduced"] for v in blocks.values()), "blocks": blocks,
               "threshold_ms": man["min_shift_ms"]}
    p["P5"] = {"pass": bool(facts) and all(f["tracking_span_untruncated"] for f in facts.values())}
    c0 = [a for a in a1 if a["condition"] == "C0" and a["status"] == "ACCEPTED"]
    if len(c0) >= 2:
        vals = [run_outcomes(a["dir"])["tracking_rmse_3d_m"] for a in c0]  # C0 only: never a BW tracking value
        p["c0_replicate_spread_m"] = {"runs": len(vals), "range": max(vals) - min(vals),
                                      "note": spec["pilot_decision"]["c0_replicate_spread"]}
    p["P6"] = {"pass": None, "note": "Ahmed confirms the hardware safety gates before the MX window (human decision)"}
    computed = all(p[k]["pass"] for k in ("P1", "P2", "P3", "P4", "P5"))
    return _clean({"matrix_version": spec["matrix_version"], "spec_sha256": digest, "gates": p,
                   "computed_gates_pass": computed,
                   "excluded": spec["pilot_decision"]["pilot_report_excludes"]})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("report")
    r.add_argument("--root", required=True)
    r.add_argument("--out", required=True)
    p = sub.add_parser("pilot")
    p.add_argument("--m0", required=True)
    p.add_argument("--m1", required=True)
    p.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "report":
        spec, digest, sched, attempts = load_campaign(a.root, "MX")
        assert_closed(a.root, spec, digest, sched)
        result = build_report(spec, digest, sched, attempts)
    else:
        result = pilot_report(load_campaign(a.m0, "M0", require_frozen=True),
                              load_campaign(a.m1, "M1", require_frozen=True))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(result, indent=1, sort_keys=True) + "\n")
    print(f"wrote {a.out}")
    if a.cmd == "pilot":
        print("P6 token for this exact report (Ahmed types it into `stage run --stage MX` after confirming the safety "
              "gates):", design.p6_token(a.out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
