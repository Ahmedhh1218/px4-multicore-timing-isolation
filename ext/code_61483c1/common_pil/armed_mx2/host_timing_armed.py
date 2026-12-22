"""Host-plant timing record of an ARMED run over its TRACK span (TASK-042; review r1 of the plan, M4).

The mb-7/mb-8 record (common_pil/membw/host_timing.py) reads S1 event logs; armed logs (cw-armed-events-1) are read here
through the pinned `armed_events.load_armed_log`. The window is the TRACK phase: from the first `phase` event named
TRACK to the next phase event (LAND, ABORTING, ...) or the log end. Host stalls outside TRACK are summarised separately
and never gate a run. Basis of the 14.0 ms limit: the 16 rq4-mx-1 MX armed runs had a TRACK-span P99.9 of
11.1-12.4 ms (maximum 12.42 ms).
"""
from pathlib import Path

from common_pil import armed_events
from common_pil import metrics as cwm

VERSION = "armed-host-timing-1.0.0"
GAP_MS = 15.0


def _summary(times):
    iv = [(b - a) * 1e3 for a, b in zip(times, times[1:])]
    d = cwm.distribution(iv)
    return {"sensor_send_interval_ms": d, "gaps_over_15ms": sum(1 for x in iv if x > GAP_MS)} if d else None


def track_span(events):
    """(t_start, t_end) of the TRACK phase on the host clock, or None if TRACK never started."""
    ph = [(e["t_monotonic"], e["name"]) for e in events if e["kind"] == "phase"]
    start = next((t for t, n in ph if n == "TRACK"), None)
    if start is None:
        return None
    end = next((t for t, n in ph if t > start and n != "TRACK"), events[-1]["t_monotonic"])
    return start, end


def from_events(events, source_sha256=None):
    sent = [e["t_monotonic"] for e in events if e["kind"] == "hil_sensor_sent"]
    span = track_span(events)
    out = {"metrics_version": VERSION, "log_sha256": source_sha256, "track_span_s": None, "track": None,
           "outside_track": None, "available": False}
    if span is None or len(sent) < 2:
        return out
    inside = [t for t in sent if span[0] <= t <= span[1]]
    outside = [t for t in sent if t < span[0] or t > span[1]]
    out.update(track_span_s=span[1] - span[0], track=_summary(inside), outside_track=_summary(outside),
               available=_summary(inside) is not None)
    return out


def host_timing_armed(log_path):
    log = armed_events.load_armed_log(Path(log_path))
    events = log.events if hasattr(log, "events") else log
    return from_events(events, getattr(log, "source_sha256", None) or getattr(log, "sha256", None))


def blockers(rec, limit_ms):
    if not isinstance(rec, dict) or rec.get("metrics_version") != VERSION or rec.get("available") is not True:
        return ["armed host timing record missing or unavailable (no TRACK span)"]
    d = (rec.get("track") or {}).get("sensor_send_interval_ms")
    p = d.get("p99_9") if isinstance(d, dict) else None
    if not isinstance(p, (int, float)) or isinstance(p, bool) or p != p or p < 0 or p > limit_ms:
        return [f"host HIL_SENSOR send interval P99.9 over TRACK {p} ms exceeds {limit_ms} ms (host descheduled)"]
    return []
