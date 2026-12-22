"""Host-plant timing record of a run (TASK-041 Experiment 3b amendment 1, design mb-7).

The HIL plant runs on the host (WSL2) and sends HIL_SENSOR at a fixed 100 Hz schedule. If the host itself is descheduled
(observed 2026-12-02: the Windows hypervisor pausing the WSL VM), sensor frames leave late and PX4's actuator interval
inherits the stall in lockstep, in every condition alike. This record summarises the host's own send intervals over the
frozen analysis window (same window definition as common_pil/membw/analysis.run_outcomes) from the raw events.jsonl, so it
is replayable and never reads the target clock or any PX4 outcome. In mb-5 (165 healthy runs) its P99.9 was 11.4-11.7 ms
(median per condition, no condition dependence) and at most 12.92 ms over the window (evidence/task041b/host_timing_basis); in the failed mb-6 pilot it was 19-27 ms.
"""
import math
from pathlib import Path

from common_pil import metrics as cwm
from common_pil.events import load_event_log

HOST_TIMING_VERSION = "host-timing-1.0.0"
GAP_MS = 15.0


def host_timing(events_path, warmup_s, measure_s):
    log = load_event_log(Path(events_path))
    ev = log.events
    sent = [e["t_monotonic"] for e in ev if e["kind"] == "hil_sensor_sent"]
    return summarise(sent, ev[-1]["t_monotonic"] if ev else None, warmup_s, measure_s, log.source_sha256)


def summarise(sent, t_last, warmup_s, measure_s, events_sha256=None):
    """Send-interval summary over [first send + warm-up, min(first send + warm-up + measure, last event)]."""
    out = {"metrics_version": HOST_TIMING_VERSION, "events_sha256": events_sha256}
    if len(sent) < 2:
        return {**out, "available": False, "sensor_send_interval_ms": None, "gaps_over_15ms": None}
    lo = sent[0] + warmup_s
    hi = min(sent[0] + warmup_s + measure_s, t_last)
    w = [t for t in sent if lo <= t <= hi]
    iv = [(b - a) * 1e3 for a, b in zip(w, w[1:])]
    d = cwm.distribution(iv)
    return {**out, "available": d is not None, "sensor_send_interval_ms": d,
            "gaps_over_15ms": sum(1 for x in iv if x > GAP_MS)}


def host_timing_blockers(ht, gate):
    """gate = design["host_timing_gate"]: {"sensor_send_interval_p99_9_max_ms": ...}. Fails closed on any malformed record."""
    if not isinstance(ht, dict) or ht.get("metrics_version") != HOST_TIMING_VERSION or ht.get("available") is not True:
        return ["host plant timing record missing or unavailable"]
    d = ht.get("sensor_send_interval_ms")
    p = d.get("p99_9") if isinstance(d, dict) else None
    lim = gate["sensor_send_interval_p99_9_max_ms"]
    if isinstance(p, bool) or not isinstance(p, (int, float)) or not math.isfinite(p) or p < 0 or p > lim:
        return [f"host plant HIL_SENSOR send interval P99.9 {p} ms exceeds {lim} ms (host descheduled; not a valid run)"]
    return []


def host_probe(duration_s=20.0, period_s=0.01):
    """Preflight probe on the host, outside any run: a 100 Hz absolute-deadline sleep loop (the plant's own cadence).
    Diagnostic only: it decides whether to start the next attempt, never whether a run is valid."""
    import time
    n = int(duration_s / period_s)
    ts, nxt = [], time.monotonic()
    for _ in range(n):
        nxt += period_s
        d = nxt - time.monotonic()
        if d > 0:
            time.sleep(d)
        ts.append(time.monotonic())
    iv = [(b - a) * 1e3 for a, b in zip(ts, ts[1:])]
    d = cwm.distribution(iv)
    return {"p50_ms": d["p50"], "p99_ms": d["p99"], "p99_9_ms": d["p99_9"], "max_ms": d["max"],
            "gaps_over_15ms": sum(1 for x in iv if x > GAP_MS), "duration_s": duration_s}
