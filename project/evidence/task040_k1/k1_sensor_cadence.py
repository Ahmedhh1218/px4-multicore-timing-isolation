#!/usr/bin/env python3
"""K1 (TASK-040): target-observed HIL_SENSOR cadence in the RQ4 MX runs. Read-only and exploratory.

Method and predeclared criteria: README.md in this directory (committed in 5d736ee, before this computation).
The script reads only the preserved raw MX attempts. It verifies each ULog against its attempt's hash record,
and writes one JSON document. It never writes into the raw tree or into any frozen evidence.

Usage: python3 evidence/task040_k1/k1_sensor_cadence.py --root evidence/runs/task035/mx1-mx --out evidence/task040_k1/k1_result.json
"""
import argparse
import gzip
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from pyulog import ULog

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from common_pil.membw import stats  # frozen statistical primitives, imported unchanged  # noqa: E402

OFFBOARD, LAND = 14, 18
MATERIAL = {"rate_hl_hz": 1.0, "rate_same_sign_blocks": 7, "p999_hl_ms": 2.2, "rate_lo_hz": 95.0, "rate_hi_hz": 101.0}


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def quantile(x, q):
    return float(np.quantile(np.asarray(x, float), q, method="inverted_cdf"))


def interval_stats(ts_us):
    """Rate and interval statistics of a sorted microsecond timestamp series (Pi clock)."""
    ts = np.asarray(ts_us, np.int64)
    d_ms = np.diff(ts) / 1e3
    return {"n_samples": int(len(ts)), "span_s": float((ts[-1] - ts[0]) / 1e6),
            "rate_hz": float((len(ts) - 1) / ((ts[-1] - ts[0]) / 1e6)),
            "interval_median_ms": float(np.median(d_ms)), "interval_p99_ms": quantile(d_ms, 0.99),
            "interval_p99_9_ms": quantile(d_ms, 0.999), "interval_max_ms": float(d_ms.max()),
            "intervals_over_15ms": int((d_ms > 15).sum()), "intervals_over_50ms": int((d_ms > 50).sum()),
            "backward_steps": int((d_ms <= 0).sum())}


def offboard_window(ulog):
    """First OFFBOARD span that ends in LAND, intersected with the armed span (review round 2: enforce 'while armed')."""
    vs = ulog.get_dataset("vehicle_status").data
    t, ns = vs["timestamp"], vs["nav_state"]
    idx = np.where(ns == OFFBOARD)[0]
    if not len(idx):
        raise ValueError("no OFFBOARD state in vehicle_status")
    start = int(t[idx[0]])
    after = np.where((t > start) & (ns != OFFBOARD))[0]
    end = int(t[after[0]]) if len(after) else int(t[-1])
    if not len(after) or int(ns[after[0]]) != LAND:
        raise ValueError("OFFBOARD span does not end in LAND")
    return start, end


def armed_window(ulog):
    aa = ulog.get_dataset("actuator_armed").data
    t, armed = aa["timestamp"], aa["armed"].astype(bool)
    idx = np.where(armed)[0]
    return int(t[idx[0]]), int(t[idx[-1]])


def host_rate(events_gz):
    """Host-clock HIL_SENSOR send rate over the host's TRACK..LAND phases (descriptive)."""
    sends, phases = [], {}
    with gzip.open(events_gz, "rt") as f:
        for line in f:
            e = json.loads(line)
            if e["kind"] == "hil_sensor_sent":
                sends.append(e["t_monotonic"])
            elif e["kind"] == "phase":
                phases.setdefault(e["name"], e["t_monotonic"])
    a, b = phases["TRACK"], phases["LAND"]
    s = np.asarray(sends)
    s = s[(s >= a) & (s < b)]
    return {"host_window_s": float(b - a), "host_sends": int(len(s)),
            "host_send_rate_hz": float((len(s) - 1) / (s[-1] - s[0]))}


def one_run(attempt_dir):
    res = json.loads((attempt_dir / "attempt_result.json").read_text())
    hashes = res["artifacts_sha256"]
    ulgs = [k for k in hashes if k.endswith(".ulg")]
    out = {"attempt": attempt_dir.name, "block": res["block"], "condition": res["condition"], "status": res["status"]}
    if len(ulgs) != 1:
        return {**out, "excluded": f"expected one hash-listed ULog, found {len(ulgs)}"}
    path = attempt_dir / ulgs[0]
    digest = sha256(path)
    out.update({"ulog": ulgs[0], "ulog_sha256": digest, "hash_match": digest == hashes[ulgs[0]]})
    if not out["hash_match"]:
        return {**out, "excluded": "ULog sha256 differs from attempt_result.json"}
    ulog = ULog(str(path))
    sc = ulog.get_dataset("sensor_combined").data
    ts, gdt = sc["timestamp"].astype(np.int64), sc["gyro_integral_dt"].astype(np.int64)
    oa, ob = offboard_window(ulog)
    aa, ab = armed_window(ulog)
    for name, (a, b) in (("w_offboard", (max(oa, aa), min(ob, ab))), ("w_armed", (aa, ab))):
        sel = (ts >= a) & (ts <= b)
        w = ts[sel]
        st = interval_stats(w)
        # Integration-span consistency (review round 2: this does NOT prove one HIL_SENSOR per published sample).
        mism = np.abs(gdt[sel][1:] - np.diff(w)) > 2000
        st.update({"window_start_us": a, "window_end_us": b, "window_s": (b - a) / 1e6,
                   "integration_span_fraction_mismatch": float(mism.mean()),
                   "integration_span_ok": bool(mism.mean() <= 0.01),
                   # interval overlap: a dropout [ts, ts + duration_ms] that intersects [a, b] (pyulog duration is in ms)
                   "dropouts_in_window": [(int(d.timestamp), int(d.duration)) for d in ulog.dropouts
                                          if d.timestamp <= b and d.timestamp + 1000 * d.duration >= a]})
        out[name] = st
    out["host"] = host_rate(attempt_dir / "live" / "events.jsonl.gz")
    out["pi_over_host_rate_ratio"] = out["w_offboard"]["rate_hz"] / out["host"]["host_send_rate_hz"]
    return out


def paired(runs, key, sub):
    by = {c: {r["block"]: r[sub][key] for r in runs if r["condition"] == c and "excluded" not in r} for c in ("C0", "BW")}
    blocks = sorted(set(by["C0"]) & set(by["BW"]))
    d = np.array([by["BW"][b] - by["C0"][b] for b in blocks])
    return {"blocks": blocks, "paired_differences": d.tolist(), "hodges_lehmann": stats.paired_hodges_lehmann(d),
            "signed_rank": stats.signed_rank_exact(d), "blocks_positive": int((d > 0).sum()),
            "blocks_negative": int((d < 0).sum()),
            "c0_median": float(np.median(list(by["C0"].values()))), "bw_median": float(np.median(list(by["BW"].values())))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()
    runs = [one_run(p) for p in sorted(args.root.iterdir()) if p.is_dir()]
    # Fail closed (review round 1, finding 14): a run with a dropout in, or a failed 1:1 check on, its primary window is not assessable.
    for r in runs:
        if "excluded" not in r and (r["w_offboard"]["dropouts_in_window"] or not r["w_offboard"]["integration_span_ok"]):
            r["excluded"] = "dropout in W-offboard or failed integration-span check"
    ok = [r for r in runs if "excluded" not in r]
    rate = paired(runs, "rate_hz", "w_offboard")
    p999 = paired(runs, "interval_p99_9_ms", "w_offboard")
    rates = [r["w_offboard"]["rate_hz"] for r in ok]
    same_sign = max(rate["blocks_positive"], rate["blocks_negative"])
    flags = {
        "M_a_input_confound": abs(rate["hodges_lehmann"]) > MATERIAL["rate_hl_hz"] and same_sign >= MATERIAL["rate_same_sign_blocks"],
        "M_b_mechanism": p999["hodges_lehmann"] >= MATERIAL["p999_hl_ms"],
        "M_c_validity": (len(ok) != len(runs)
                         or any(not (MATERIAL["rate_lo_hz"] <= x <= MATERIAL["rate_hi_hz"]) for x in rates)
                         or any(r["w_offboard"]["dropouts_in_window"] or not r["w_offboard"]["integration_span_ok"] for r in ok)),
    }
    doc = {"schema": "task040-k1-1", "status": "exploratory, post hoc; frozen analyses unchanged",
           "criteria_commit": "5d736ee", "criteria": MATERIAL, "runs": runs,
           "paired_bw_minus_c0": {"w_offboard_rate_hz": rate, "w_offboard_interval_p99_9_ms": p999},
           "summary": {"runs": len(runs), "assessable": len(ok), "w_offboard_rate_min_hz": min(rates),
                       "w_offboard_rate_max_hz": max(rates)},
           "material_flags": flags, "material_change": any(flags.values())}
    args.out.write_text(json.dumps(doc, indent=1, sort_keys=True) + "\n")
    print(json.dumps({"summary": doc["summary"], "flags": flags,
                      "rate": {k: rate[k] for k in ("c0_median", "bw_median", "hodges_lehmann", "blocks_positive", "blocks_negative")},
                      "p999": {k: p999[k] for k in ("c0_median", "bw_median", "hodges_lehmann", "blocks_positive")}}, indent=1))


if __name__ == "__main__":
    main()
