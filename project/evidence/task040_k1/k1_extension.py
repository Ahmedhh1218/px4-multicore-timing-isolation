#!/usr/bin/env python3
"""K1 post-hoc extension (TASK-040), added AFTER seeing k1_result.json. Read-only, exploratory, not predeclared.

E1 (Study B): in the same Pi-clock OFFBOARD window, compare PX4's actuator publications (HIL_ACTUATOR_CONTROLS time_usec, logged as target_time_usec
from the host's raw log; the Pi clock) with the sensor_combined stamps (ULog; the Pi clock). For every sensor-stamp gap
> 15 ms, record the actuator interval that spans it. This asks whether the sensor-stamp tail maps onto the actuator tail.
E2 (Study A): a proxy for the Pi-clock input cadence from the frozen matrix4 per_run.csv (n_intervals over the 280 s
host-clock window; the Pi-clock median actuator interval). It is valid as a proxy only because E1 shows actuator output paced
one-to-one by input in Study B. That is an assumption for Study A, not a measurement.

Usage: python3 evidence/task040_k1/k1_extension.py --root evidence/runs/task035/mx1-mx --k1 evidence/task040_k1/k1_result.json \
           --per-run evidence/task034/matrix_v4/per_run.csv --out evidence/task040_k1/k1_extension_result.json
"""
import argparse
import csv
import gzip
import json
import statistics
from pathlib import Path

import numpy as np
from pyulog import ULog


def p999(d):
    return float(np.quantile(d, 0.999, method="inverted_cdf"))


def e1_run(root, run):
    a, b = run["w_offboard"]["window_start_us"], run["w_offboard"]["window_end_us"]
    adir = root / run["attempt"]
    act = []
    with gzip.open(adir / "live" / "events.jsonl.gz", "rt") as f:
        for line in f:
            e = json.loads(line)
            if e["kind"] == "actuator_received":
                act.append(e["target_time_usec"])
    act = np.unique(np.asarray(act, np.int64))
    act = act[(act >= a) & (act <= b)]
    ulog = ULog(str(adir / run["ulog"]), message_name_filter_list=["sensor_combined"])
    ts = ulog.get_dataset("sensor_combined").data["timestamp"].astype(np.int64)
    ts = ts[(ts >= a) & (ts <= b)]
    da, ds = np.diff(act) / 1e3, np.diff(ts) / 1e3
    gap_ends = ts[1:][ds > 15]
    spanning = []
    for t in gap_ends:
        i = int(np.searchsorted(act, t))
        if 0 < i < len(act):
            spanning.append(float(da[i - 1]))
    return {"attempt": run["attempt"], "block": run["block"], "condition": run["condition"],
            "actuator_n": int(len(act)), "sensor_n": int(len(ts)),
            "actuator_rate_hz": float((len(act) - 1) / ((act[-1] - act[0]) / 1e6)),
            "actuator_p99_9_ms": p999(da), "actuator_over_15ms": int((da > 15).sum()),
            "sensor_p99_9_ms": p999(ds), "sensor_over_15ms": int((ds > 15).sum()),
            "actuator_intervals_spanning_sensor_gaps_over_15ms_ms": spanning,
            "spanning_intervals_over_15ms": int(sum(x > 15 for x in spanning))}


def e2(per_run_csv):
    rows = list(csv.DictReader(open(per_run_csv)))
    out = {}
    for c in ("C0", "CPU", "BW"):
        r = [x for x in rows if x["condition"] == c]
        n = [int(x["n_intervals"]) for x in r]
        p50 = [float(x["p50_ms"]) for x in r]
        out[c] = {"runs": len(r), "n_intervals_median": statistics.median(n), "n_intervals_min": min(n), "n_intervals_max": max(n),
                  "pi_clock_median_interval_ms_median": statistics.median(p50), "min": min(p50), "max": max(p50)}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True, type=Path)
    ap.add_argument("--k1", required=True, type=Path)
    ap.add_argument("--per-run", required=True, type=Path)
    ap.add_argument("--out", required=True, type=Path)
    args = ap.parse_args()
    k1 = json.loads(args.k1.read_text())
    runs = [e1_run(args.root, r) for r in k1["runs"] if "excluded" not in r]
    gaps = sum(r["sensor_over_15ms"] for r in runs)
    spanned_long = sum(r["spanning_intervals_over_15ms"] for r in runs)
    doc = {"schema": "task040-k1-ext-1", "status": "post hoc, exploratory, added after k1_result.json; frozen analyses unchanged",
           "e1_study_b": {"runs": runs, "total_sensor_gaps_over_15ms": gaps,
                          "of_which_spanned_by_actuator_interval_over_15ms": spanned_long,
                          "count_ratio_actuator_over_sensor_min": min(r["actuator_n"] / r["sensor_n"] for r in runs),
                          "count_ratio_actuator_over_sensor_max": max(r["actuator_n"] / r["sensor_n"] for r in runs)},
           "e2_study_a_proxy": e2(args.per_run)}
    args.out.write_text(json.dumps(doc, indent=1, sort_keys=True) + "\n")
    print(json.dumps({k: v for k, v in doc["e1_study_b"].items() if k != "runs"}, indent=1))
    print(json.dumps(doc["e2_study_a_proxy"], indent=1))


if __name__ == "__main__":
    main()
