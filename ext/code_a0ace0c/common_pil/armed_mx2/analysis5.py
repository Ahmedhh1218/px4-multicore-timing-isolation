"""TASK-043 Experiment 9 analysis (design mx5-1; plan section 48): armed-flight mitigation of the BW co-runner.

Input: one record per accepted slot {block, condition, tracking, rmse_m, actuator_p99_9_ms, missed_period_rate,
co_stream_GBps}, as for Experiments 4, 6 and 8 (co_stream_GBps: the MB1 stream bandwidth over the armed span, None for
C0). Primary outcome: the actuator-interval P99.9 over TRACK, analysed as paired differences in ms within block.

Main stage MX (conditions C0, BW, BWRT, BWREG, BWRTREG), over the blocks in which all five runs COMPLETED:
- manipulation check: BW - C0 (HL, 95 % block-bootstrap CI). If its CI does not lie above 0, there is no interference
  to mitigate and every mitigation label is "descriptive_no_interference" (the estimates are still reported);
- F1 reduction: BWM - BW for M in RT, REG, RTREG; exact two-sided signed-rank, Holm over 3 at alpha 0.05, HL with the
  98.33 % familywise block-bootstrap CI;
- F2 non-inferiority to C0: BWM - C0; restored if the one-sided upper bound at 1 - 0.05/3 (the upper end of the 96.67 %
  two-sided block-bootstrap CI) lies below the SESOI (+1.0 ms). A contrast the power rule declared descriptive keeps
  its estimate and CI but carries no F2 claim;
- labels per mitigation (plan 48.5, ordered, disjoint): worsens | restores | reduces_residual_above_sesoi |
  reduces_residual_unresolved | not_demonstrated; with fewer than 80 % complete blocks every label is
  "descriptive_incomplete".
Secondary, descriptive: tracking RMSE log ratio vs C0 (HL, 95 % CI, within +/-log 1.10 or not), co-runner stream GB/s
log ratio vs BW, missed-period rate medians, tracking failures.

Stage IS (core isolation, secondary and DESCRIPTIVE, review r1): per block d_b = P99.9(BW) - P99.9(C0) in ms; per-session
medians; on-blocks versus off-blocks two-sample HL shift (on - off) and Mann-Whitney p, both reported as descriptive only
(the boot sessions, two per state, are the units: block-level p-values pseudo-replicate them). Label
"consistent_reduction_descriptive" if the shift is negative and both on-session medians lie below both off-session
medians, else "not_consistent"; no significance claim is made for isolation.
F2 sensitivity (descriptive, review r1): the F2 upper bounds read against 0.5 and 2.0 ms as well.
"""
import hashlib
import json
import math
from pathlib import Path

import numpy as np

from common_pil.membw import stats as st

ALPHA = 0.05
FAMILY = ("RT", "REG", "RTREG")
MAIN_CONDITIONS = ("C0", "BW", "BWRT", "BWREG", "BWRTREG")
ISO_CONDITIONS = ("C0", "BW")
TRACKING_SESOI = math.log(1.10)
BLOCK_OPTIONS = (10, 20, 30)
DESIGN_VERSION = "mx5-1"
DESIGN_PATH = Path(__file__).with_name("armed_mx5_v1.json")
DESIGN_SHA256 = "e2b6269a100c33d40ee201fd65dc548d84efc6a52c6e1a0d1da58beb89e94ddf"  # design mx5-1, frozen 2026-12-14 (plan 48.15); f2 bound 2026-12-15 (plan 48.18)


class DesignMismatch(RuntimeError):
    pass


def _finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _median_or_none(xs):
    v = [x for x in xs if _finite(x)]
    return float(np.median(v)) if v else None


def load_design(path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False):
    """The mx5-1 design: file hash (frozen) or allow_draft (tests, pre-freeze tools), version, A2b hash, conditions,
    SESOI, resamples, stages and the IS session plan, and (once filled) the power pin: power_mx5.json's hash and its
    chosen block count equal to MX.fixed_blocks."""
    from common_pil.armed_mx2 import live2
    raw = Path(path).read_bytes()
    d = json.loads(raw)
    sha = hashlib.sha256(raw).hexdigest()
    if expected_sha256 is not None:
        if sha != expected_sha256:
            raise DesignMismatch(f"design file sha {sha} is not the frozen {expected_sha256}")
    elif not allow_draft:
        raise DesignMismatch("the mx5 design is not frozen (no DESIGN_SHA256): refusing")
    st_ = d.get("stages") or {}
    iso = st_.get("IS") or {}
    sessions = iso.get("sessions") or []
    blocks_iso = sorted(b for s in sessions for b in s.get("blocks", []))
    checks = {
        "design_version": d.get("design_version") == DESIGN_VERSION,
        "scenario": (d.get("scenario") or {}).get("sha256") == live2.A2_SHA256,
        "conditions": tuple(d.get("conditions") or {}) == MAIN_CONDITIONS,
        "iso_conditions": tuple(iso.get("conditions") or ()) == ISO_CONDITIONS,
        "sesoi": (d.get("outcomes") or {}).get("sesoi_ms") == 1.0,
        "resamples": ((d.get("analysis") or {}).get("bootstrap") or {}).get("resamples") == 10000,
        "pilots": [st_.get("M0", {}).get("fixed_blocks"), st_.get("M1", {}).get("fixed_blocks")] == [1, 2],
        "iso_sessions": blocks_iso == list(range(1, (iso.get("fixed_blocks") or 0) + 1))
                        and [s.get("boot_state") for s in sessions] == ["off", "on", "on", "off"],
        "nav_guard": (d.get("nav_guard") or {}).get("version") == "g2",
    }
    bad = [k for k, ok in checks.items() if not ok]
    if bad:
        raise DesignMismatch(f"design fields differ from the mx5-1 contract: {bad}")
    n = st_.get("MX", {}).get("fixed_blocks")
    pin = d.get("sample_size") or {}
    if n is None:
        if expected_sha256 is not None or not allow_draft:
            raise DesignMismatch("MX.fixed_blocks is not filled")
    else:
        repo = Path(path).resolve().parents[2]
        ev = repo / (pin.get("evidence") or "/nonexistent")
        try:
            pw = json.loads(ev.read_text())
            ok = (hashlib.sha256(ev.read_bytes()).hexdigest() == pin.get("evidence_sha256")
                  and pw.get("chosen_blocks") == n == pin.get("blocks") and n in BLOCK_OPTIONS
                  and sorted(pw.get("descriptive_contrasts") or []) == sorted(pin.get("descriptive_contrasts") or []))
        except (OSError, ValueError):
            ok = False
        if not ok:
            raise DesignMismatch("the MX block count is not bound to power_mx5.json (hash, chosen_blocks, descriptive set)")
    return d, sha


def _tails(records, conds):
    """{cond: {block: tail_ms or None}}; None for a tracking FAILURE or a missing tail."""
    out = {c: {} for c in conds}
    for r in records:
        if r["condition"] in out:
            v = r.get("actuator_p99_9_ms") if r.get("tracking") == "COMPLETE" else None
            out[r["condition"]][r["block"]] = float(v) if _finite(v) else None
    return out


def require_complete(records, conds, blocks):
    want = {(b, c) for b in blocks for c in conds}
    seen = set()
    for r in records:
        k = (r["block"], r["condition"])
        if k not in want:
            raise ValueError(f"record outside the frozen matrix: {k}")
        if k in seen:
            raise ValueError(f"duplicate record {k}")
        seen.add(k)
    if want - seen:
        raise ValueError(f"incomplete blocks: missing {sorted(want - seen)[:5]}")


def label(f1, f2, manipulation_ok, complete_ok, f2_confirmatory=True, sesoi=1.0):
    """Plan 48.5, frozen order. f1: {holm_p, fw_ci}; f2: {upper_bound, ci}."""
    if not complete_ok:
        return "descriptive_incomplete"
    if not manipulation_ok:
        return "descriptive_no_interference"
    lo, hi = f1["familywise_ci"]
    sig = f1["holm_adjusted_p"] < ALPHA
    if sig and lo > 0:
        return "worsens"
    if not (sig and hi < 0):
        return "not_demonstrated"
    if not f2_confirmatory:
        return "reduces_residual_descriptive"
    if f2["upper_bound"] < sesoi:
        return "restores"
    if f2["ci"][0] >= sesoi:
        return "reduces_residual_above_sesoi"
    return "reduces_residual_unresolved"


def analyse(records, design_path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False, design=None):
    d = design if design is not None else load_design(design_path, expected_sha256, allow_draft)[0]
    n = d["stages"]["MX"]["fixed_blocks"]
    blocks = list(range(1, n + 1))
    require_complete(records, MAIN_CONDITIONS, blocks)
    return _analyse(records, d, blocks)


def _analyse(records, d, blocks):
    seed, R = d["analysis"]["bootstrap"]["seed"], d["analysis"]["bootstrap"]["resamples"]
    sesoi = d["outcomes"]["sesoi_ms"]
    desc = set((d.get("sample_size") or {}).get("descriptive_contrasts") or [])
    t = _tails(records, MAIN_CONDITIONS)
    fin = [b for b in blocks if all(t[c].get(b) is not None for c in MAIN_CONDITIONS)]
    complete_ok = len(fin) >= d["analysis"]["complete_min_fraction"] * len(blocks) and len(fin) >= 2
    res = {"blocks": len(blocks), "complete_blocks": len(fin), "complete_ok": complete_ok, "sesoi_ms": sesoi}

    def diff(a, b):
        return np.array([t[a][x] - t[b][x] for x in fin], float)
    if len(fin) >= 2:
        m = diff("BW", "C0")
        res["manipulation_bw_minus_c0"] = {"hl_ms": st.paired_hodges_lehmann(m), "ci95": st.block_bootstrap_ci(
            m, resamples=R, seed=seed, level=0.95), "paired_differences_ms": [float(x) for x in m]}
        manip_ok = res["manipulation_bw_minus_c0"]["ci95"][0] > 0
    else:
        res["manipulation_bw_minus_c0"] = {"estimable": False}
        manip_ok = False
    res["manipulation_established"] = manip_ok
    f1, f2, ps = {}, {}, []
    contrasts1 = d["analysis"]["F1_reduction"]["contrasts"]
    contrasts2 = d["analysis"]["F2_non_inferiority"]["contrasts"]
    for i, k in enumerate(FAMILY):
        if len(fin) < 2:
            f1[k] = {"estimable": False}
            ps.append(1.0)
            continue
        x = diff(*contrasts1[k])
        sr = st.signed_rank_exact(x)
        f1[k] = {"contrast": contrasts1[k], "paired_differences_ms": [float(v) for v in x], "signed_rank": sr,
                 "hl_ms": st.paired_hodges_lehmann(x),
                 "familywise_ci": st.block_bootstrap_ci(x, resamples=R, seed=seed + 10 + i, level=1 - ALPHA / 3)}
        ps.append(sr["p"])
        y = diff(*contrasts2[k])
        ci = st.block_bootstrap_ci(y, resamples=R, seed=seed + 20 + i, level=1 - 2 * ALPHA / 3)
        f2[k] = {"contrast": contrasts2[k], "paired_differences_ms": [float(v) for v in y],
                 "hl_ms": st.paired_hodges_lehmann(y), "ci": ci, "upper_bound": ci[1],
                 "signed_rank_descriptive": st.signed_rank_exact(y),
                 "role": "descriptive" if f"F2:{k}" in desc else "confirmatory"}
        f1[k]["role"] = "descriptive" if f"F1:{k}" in desc else "confirmatory"
    adj = st.holm(ps)
    labels = {}
    for k, p in zip(FAMILY, adj):
        if f1[k].get("estimable") is False:
            labels[k] = "descriptive_incomplete"
            continue
        f1[k]["holm_adjusted_p"] = p
        labels[k] = ("descriptive_power" if f"F1:{k}" in desc
                     else label(f1[k], f2[k], manip_ok, complete_ok, f"F2:{k}" not in desc, sesoi))
    res.update(F1_reduction=f1, F2_non_inferiority=f2, labels=labels)
    res["f2_alternative_margins_descriptive"] = {
        str(mg): {k: bool(f2[k]["upper_bound"] < mg) for k in f2} for mg in (0.5, 2.0)}
    res["ranking_descriptive"] = sorted(
        ({"mitigation": k, "residual_hl_ms": f2[k]["hl_ms"]} for k in FAMILY if k in f2), key=lambda r: r["residual_hl_ms"])
    res["secondary"] = secondary(records, blocks, seed, R)
    return res


def secondary(records, blocks, seed, R):
    by = {(r["block"], r["condition"]): r for r in records}
    out = {"tracking_vs_c0": {}, "co_runner_cost_vs_bw": {}, "medians": {}}
    for i, c in enumerate(("BW", "BWRT", "BWREG", "BWRTREG")):
        pairs = [(by[(b, c)], by[(b, "C0")]) for b in blocks if (b, c) in by and (b, "C0") in by]
        lr = [math.log(a["rmse_m"] / z["rmse_m"]) for a, z in pairs
              if a.get("tracking") == "COMPLETE" and z.get("tracking") == "COMPLETE" and _finite(a.get("rmse_m"))
              and _finite(z.get("rmse_m")) and a["rmse_m"] > 0 and z["rmse_m"] > 0]
        if len(lr) >= 2:
            x = np.array(lr)
            ci = st.block_bootstrap_ci(x, resamples=R, seed=seed + 40 + i, level=0.95)
            out["tracking_vs_c0"][c] = {"pairs": len(lr), "hl_log": st.paired_hodges_lehmann(x), "ci95": ci,
                                        "within_10_percent": bool(-TRACKING_SESOI < ci[0] and ci[1] < TRACKING_SESOI)}
        else:
            out["tracking_vs_c0"][c] = {"pairs": len(lr), "estimable": False}
    for i, c in enumerate(("BWRT", "BWREG", "BWRTREG")):
        lr = [math.log(by[(b, c)]["co_stream_GBps"] / by[(b, "BW")]["co_stream_GBps"]) for b in blocks
              if (b, c) in by and (b, "BW") in by and _finite(by[(b, c)].get("co_stream_GBps"))
              and _finite(by[(b, "BW")].get("co_stream_GBps")) and by[(b, c)]["co_stream_GBps"] > 0
              and by[(b, "BW")]["co_stream_GBps"] > 0]
        if len(lr) >= 2:
            x = np.array(lr)
            out["co_runner_cost_vs_bw"][c] = {"pairs": len(lr), "hl_log": st.paired_hodges_lehmann(x),
                                              "hl_ratio": math.exp(st.paired_hodges_lehmann(x)),
                                              "ci95": st.block_bootstrap_ci(x, resamples=R, seed=seed + 50 + i, level=0.95)}
        else:
            out["co_runner_cost_vs_bw"][c] = {"pairs": len(lr), "estimable": False}
    for c in MAIN_CONDITIONS:
        rs = [r for r in records if r["condition"] == c]
        out["medians"][c] = {"actuator_p99_9_ms": _median_or_none([r.get("actuator_p99_9_ms") for r in rs]),
                             "missed_period_rate": _median_or_none([r.get("missed_period_rate") for r in rs]),
                             "co_stream_GBps": _median_or_none([r.get("co_stream_GBps") for r in rs]),
                             "tracking_failures": sum(1 for r in rs if r.get("tracking") == "FAILURE")}
    return out


def analyse_iso(records, design_path=DESIGN_PATH, expected_sha256=DESIGN_SHA256, allow_draft=False, design=None):
    d = design if design is not None else load_design(design_path, expected_sha256, allow_draft)[0]
    cfg = d["stages"]["IS"]
    blocks = list(range(1, cfg["fixed_blocks"] + 1))
    require_complete(records, ISO_CONDITIONS, blocks)
    t = _tails(records, ISO_CONDITIONS)
    state = {b: s["boot_state"] for s in cfg["sessions"] for b in s["blocks"]}
    session = {b: s["session"] for s in cfg["sessions"] for b in s["blocks"]}
    dd = {b: t["BW"][b] - t["C0"][b] for b in blocks if t["BW"].get(b) is not None and t["C0"].get(b) is not None}
    on = [dd[b] for b in sorted(dd) if state[b] == "on"]
    off = [dd[b] for b in sorted(dd) if state[b] == "off"]
    per_session = {str(s["session"]): {"boot_state": s["boot_state"],
                                       "bw_minus_c0_ms": [dd.get(b) for b in s["blocks"]],
                                       "median_ms": _median_or_none([dd.get(b) for b in s["blocks"]]),
                                       "c0_tail_median_ms": _median_or_none([t["C0"].get(b) for b in s["blocks"]])}
                   for s in cfg["sessions"]}
    res = {"role": "secondary, descriptive (plan 48.6, review r1): two boots per state; the sessions are the units, so "
                   "block-level statistics pseudo-replicate them and carry no inference", "blocks": len(blocks),
           "finite_blocks": len(dd), "per_session": per_session}
    if len(on) < 2 or len(off) < 2:
        res.update(label="not_estimable")
        return res
    mw = st.mann_whitney(on, off)
    shift = st.hodges_lehmann(on, off)
    on_m = [per_session[k]["median_ms"] for k in per_session if per_session[k]["boot_state"] == "on"]
    off_m = [per_session[k]["median_ms"] for k in per_session if per_session[k]["boot_state"] == "off"]
    consistent = None not in on_m + off_m and max(on_m) < min(off_m)
    res.update(shift_on_minus_off_ms=shift, mann_whitney_descriptive=mw, session_consistent=consistent,
               label="consistent_reduction_descriptive" if (shift < 0 and consistent) else "not_consistent")
    return res
