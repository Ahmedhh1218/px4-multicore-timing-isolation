"""Regulator metrics from a memreg log (TASK-041, design mb-5): recomputed from the raw log, never taken from a manifest.

The log (memreg 1.2.0) is one JSON header line followed by one CSV line per regulation period:
    k,late_us,thr_us,r_0..r_{n-1},a_0..a_{n-1}
r_c is the regulating counter of CPU c (it stops at the budget when it overflows), a_c the accounting counter (true
events in the period, including the overshoot between the overflow and the co-runner actually stopping).
Period k starts go_offset_s + k * period after the co-runner's GO; the analysis window is the frozen 20-300 s window.
"""
import hashlib
import json
from pathlib import Path

METRICS_VERSION = "memreg-metrics-1.0.0"
LINE_BYTES = 64  # one l2d_cache_refill = one 64-byte line fill


class RegLog:
    def __init__(self, header, rows, sha256):
        self.header, self.rows, self.sha256 = header, rows, sha256


def load_log(path):
    raw = Path(path).read_bytes()
    lines = raw.decode().splitlines()
    header = json.loads(lines[0])
    n = len(header["cpus"])
    rows = []
    for ln in lines[1:]:
        f = [int(x) for x in ln.split(",")]
        if len(f) != 3 + 2 * n:
            raise ValueError(f"memreg log row has {len(f)} fields, expected {3 + 2 * n}")
        rows.append((f[0], f[1], f[2], tuple(f[3:3 + n]), tuple(f[3 + n:])))
    if [r[0] for r in rows] != list(range(len(rows))):
        raise ValueError("memreg log period indices are not 0..n-1 in order")
    if header.get("periods_done") != len(rows):
        raise ValueError("memreg header periods_done differs from the number of rows")
    return RegLog(header, rows, hashlib.sha256(raw).hexdigest())


def _q(sorted_vals, p):
    """Nearest-rank percentile of an already sorted list (p in [0, 1])."""
    if not sorted_vals:
        return None
    k = max(1, -(-int(round(p * 1e6)) * len(sorted_vals) // 1000000))
    return sorted_vals[min(k, len(sorted_vals)) - 1]


def window_metrics(log, go_offset_s, warmup_s=20.0, measure_s=280.0):
    """Metrics over the periods that lie entirely inside [warmup_s, warmup_s + measure_s] after GO."""
    h = log.header
    period_s = h["period_us"] / 1e6
    lo, hi = warmup_s, warmup_s + measure_s
    rows = [r for r in log.rows if go_offset_s + r[0] * period_s >= lo and go_offset_s + (r[0] + 1) * period_s <= hi]
    expected = int(round(measure_s / period_s))
    late = sorted(r[1] for r in rows)
    acc_core = [a for r in rows for a in r[4]]
    acc_sorted = sorted(acc_core)
    total_events = sum(acc_core)
    secs = len(rows) * period_s
    return {
        "metrics_version": METRICS_VERSION, "budget": h["budget"], "period_us": h["period_us"], "event": h["event"],
        "cpus": h["cpus"], "go_offset_s": go_offset_s,
        "window": {"warmup_s": warmup_s, "measure_s": measure_s, "periods_expected": expected, "periods_in_window": len(rows),
                   "covered": len(rows) >= expected - 1, "log_periods_done": h["periods_done"],
                   "log_end_s": go_offset_s + h["periods_done"] * period_s},
        "throttled_fraction": (sum(1 for r in rows if r[2] > 0) / len(rows)) if rows else None,
        "stopped_fraction_of_time": (sum(r[2] for r in rows) / (len(rows) * h["period_us"])) if rows else None,
        "lateness_us": {"p50": _q(late, .5), "p99": _q(late, .99), "p99_9": _q(late, .999), "max": late[-1] if late else None},
        "true_events_per_cpu_period": {"mean": (total_events / len(acc_core)) if acc_core else None,
                                       "p99": _q(acc_sorted, .99), "max": acc_sorted[-1] if acc_sorted else None},
        "true_events_per_s": (total_events / secs) if secs else None,
        "true_GBps": (total_events * LINE_BYTES / secs / 1e9) if secs else None,
        "vanished": bool(h.get("vanished")),
        "counter_control_failed": bool(h.get("counter_control_failed", True)),
        "arming": arming(rows, h["budget"]),
    }


def arming(rows, budget, factor=1.2):
    """Evidence that the regulating counters were armed at the declared budget (independent review r1, finding 2): in
    every period in which a CPU's true traffic exceeded factor x budget, that CPU's regulating counter must have reached
    the budget (it overflowed). A counter left disabled or armed at another budget shows up as a violation."""
    checked = violations = 0
    for r in rows:
        for reg, acc in zip(r[3], r[4]):
            if acc >= factor * budget:
                checked += 1
                violations += int(reg < budget)
    return {"factor": factor, "cpu_periods_checked": checked, "violations": violations}


def stop_delivery_metrics(log, go_offset_s, warmup_s=20.0, measure_s=280.0, factor=3.0):
    """TASK-043 plan 41.23 (board regulator memreg 2.5.0-imx; used only when the regulator spec declares
    `stop_delivery`): the stop-delivery record from the log header, and the fraction of CPU-periods in the analysis window
    whose true traffic exceeded factor x budget (a stop that did not take effect shows up as a full-speed period)."""
    h = log.header
    period_s = h["period_us"] / 1e6
    lo, hi = warmup_s, warmup_s + measure_s
    rows = [r for r in log.rows if go_offset_s + r[0] * period_s >= lo and go_offset_s + (r[0] + 1) * period_s <= hi]
    accs = [a for r in rows for a in r[4]]
    over = sum(1 for a in accs if a > factor * h["budget"])
    return {"stop_delivery": h.get("stop_delivery"), "tids_seen": h.get("tids_seen"), "tid_overflow": h.get("tid_overflow"),
            "overrun_factor": factor, "overrun_cpu_periods": over, "cpu_periods": len(accs),
            "overrun_period_fraction": (over / len(accs)) if accs else None}


def stop_delivery_errors(sd, want):
    """Fail-closed checks of stop_delivery_metrics against the spec's `stop_delivery` block (review r7 of 41.23)."""
    if not sd:
        return ["regulator stop-delivery record missing"]
    errs = []
    if sd.get("stop_delivery") != want["header_value"]:
        errs.append(f"regulator stop delivery {sd.get('stop_delivery')!r} is not {want['header_value']!r}")
    if sd.get("tid_overflow") is not False:
        errs.append("regulator thread list overflowed or was not recorded")
    if not isinstance(sd.get("tids_seen"), int) or sd["tids_seen"] < want["min_tids"]:
        errs.append(f"regulator saw {sd.get('tids_seen')} target threads (at least {want['min_tids']} required: the "
                    "scanner did not cover the co-runner)")
    if sd.get("overrun_factor") != want["overrun_factor"]:
        errs.append("overrun fraction computed with an undeclared factor")
    f = sd.get("overrun_period_fraction")
    if f is None or f > want["overrun_period_fraction_max"]:
        errs.append(f"{f} of CPU-periods exceeded {want['overrun_factor']} x the budget (at most "
                    f"{want['overrun_period_fraction_max']}): stops did not take effect")
    return errs
