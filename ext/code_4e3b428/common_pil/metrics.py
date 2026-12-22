"""Replayable metric extraction from a common/legacy host event log.

Metric classes (ADR-010) -- the class is part of every metric's identity and
is never dropped when results are tabulated:

  plant_validity   host plant health: did the *host* hold the configured
                   rate? Says nothing about the target.
  host_observed    what the host sees arriving on the transport. Includes
                   target output timing, target-side queuing, the transport
                   and host receive scheduling; resolution is bounded by
                   `rx_poll_period_s` (or the plant tick, for legacy logs).
  target_reported  values the target itself reports (MAVLink SYS_STATUS,
                   HIL_ACTUATOR_CONTROLS.time_usec on the target's clock).

Deliberately absent: any sensor-to-actuator latency. HIL_ACTUATOR_CONTROLS
carries no echo of the HIL_SENSOR that provoked it (verified in PX4
d6f12ad1: `time_usec` is the target's own hrt time), so pairing a sensor
with the "nearest" actuator frame would be an unverifiable guess. The
extractor reports it under `not_measured` with that reason instead.

Percentiles use nearest-rank, the same definition as
scripts/run_sitl_experiment.py.
"""
import math
import statistics

METRICS_VERSION = "cw-metrics-1.1.0"
METRICS_VERSION_3 = "cw-metrics-1.2.0"   # TASK-034: cw-events-3 logs; adds host_observed.sequence_integrity, target intervals ordered by the target clock
MODERN_SCHEMAS = ("cw-events-2", "cw-events-3")

ESTIMATOR_MIN_SAMPLE_HZ = 0.4  # 80% coverage of the frozen 0.5 Hz evidence stream
ESTIMATOR_MIN_HEALTHY_FRACTION = 0.95
ESTIMATOR_MAX_SAMPLE_GAP_S = 5.0

NOT_MEASURED = [
    {"metric": "sensor_to_actuator_latency",
     "reason": "no source-verified correlation mechanism: HIL_ACTUATOR_CONTROLS.time_usec is the "
               "target's own clock, not an echo of the HIL_SENSOR time_usec; nearest-timestamp "
               "pairing is not accepted as evidence"},
    {"metric": "control_loop_execution_time",
     "reason": "requires target-side instrumentation (DWT/perf/uORB timestamps) not collected by "
               "this host-only protocol phase"},
    {"metric": "tracking_error_position",
     "reason": "scenario S1 is an unarmed hold; no commanded trajectory exists (see protocol doc)"},
]


def percentile(sorted_values, p):
    if not sorted_values:
        raise ValueError("percentile of empty sequence")
    rank = max(1, math.ceil(p / 100.0 * len(sorted_values)))
    return sorted_values[min(rank, len(sorted_values)) - 1]


def distribution(values):
    """Summary of a list of numbers, or None when empty."""
    if not values:
        return None
    v = sorted(values)
    return {"count": len(v), "min": v[0], "p50": percentile(v, 50), "p95": percentile(v, 95),
            "p99": percentile(v, 99), "p99_9": percentile(v, 99.9), "max": v[-1],
            "mean": statistics.fmean(v), "stdev": statistics.pstdev(v) if len(v) > 1 else 0.0}


def _unavailable(reason):
    return {"available": False, "reason": reason}


def _intervals(times):
    return [b - a for a, b in zip(times, times[1:])]


def _max_window_gap(times, lo, hi):
    """Include leading/trailing silence; an empty stream spans the window."""
    return max(_intervals([lo, *times, hi]))


def _in_window(events, kind, lo, hi):
    return [e for e in events if e["kind"] == kind and lo <= e["t_monotonic"] <= hi]


def extract_metrics(log, warmup_s, measure_s, hil_sensor_hz=None,
                    exceedance_bounds_s=(0.1, 0.5), allow_short=False, window_tolerance_s=0.5):
    """Compute all metrics for one run.

    The window is [t_ref + warmup_s, t_ref + warmup_s + measure_s] where t_ref is
    the first hil_sensor_sent event. A log shorter than the window raises
    unless `allow_short` (replay fixtures); the result then records
    `window.truncated = true`.
    """
    ev = log.events
    if not math.isfinite(warmup_s) or warmup_s < 0 or not math.isfinite(measure_s) or measure_s <= 0:
        raise ValueError("warmup must be finite and nonnegative; measurement duration finite and positive")
    sensors = [e for e in ev if e["kind"] == "hil_sensor_sent"]
    if len(sensors) < 2:
        raise ValueError("log has fewer than two hil_sensor_sent events")
    t_ref = sensors[0]["t_monotonic"]
    t_end_log = ev[-1]["t_monotonic"]
    lo, hi = t_ref + warmup_s, t_ref + warmup_s + measure_s
    truncated = t_end_log < hi - window_tolerance_s  # the run ends a moment before t_ref+duration
    if truncated and not allow_short:
        raise ValueError(f"log covers {t_end_log - t_ref:.1f}s but window needs {warmup_s + measure_s:.1f}s")
    hi = min(hi, t_end_log)
    if hi <= lo:
        raise ValueError("log does not cover any of the measurement window")
    hz = hil_sensor_hz if hil_sensor_hz is not None else (log.header or {}).get("hil_sensor_hz")
    if hz is None:
        raise ValueError("hil_sensor_hz unknown: pass it explicitly for legacy logs")
    poll = (log.header or {}).get("rx_poll_period_s")
    resolution = poll if poll is not None else 1.0 / hz  # legacy: quantised to the plant tick

    # ---- plant validity
    s_t = [e["t_monotonic"] for e in _in_window(ev, "hil_sensor_sent", lo, hi)]
    s_iv = _intervals(s_t)
    measured_hz = (len(s_t) - 1) / (s_t[-1] - s_t[0]) if len(s_t) > 1 and s_t[-1] > s_t[0] else None
    fails = (len(_in_window(ev, "write_timeout", lo, hi)) + len(_in_window(ev, "write_error", lo, hi)))
    plant_validity = {
        "actuator_state_samples": sum(e["kind"] == "actuator_received" and "armed" in e for e in ev),
        "armed_actuator_frames": sum(e["kind"] == "actuator_received" and e.get("armed", False) for e in ev),
        "hil_sensor_send_interval_ms": distribution([x * 1e3 for x in s_iv]),
        "hil_sensor_rate_hz": {"configured": hz, "measured": measured_hz},
        "max_sensor_send_gap_s": _max_window_gap(s_t, lo, hi),
        "outbound_write_failures": fails,
        "outbound_write_failure_limit": max(1, len(s_t) // 100),
    }
    # Enforce all frozen input streams, not just IMU traffic. Rates are
    # derived from successful local write completion, not target receipt.
    from common_pil.spec import load_scenario
    expected = load_scenario()["scenario"]
    input_streams = {}
    for name, kind, key in (("sensor", "hil_sensor_sent", "hil_sensor_hz"),
                            ("gps", "hil_gps_sent", "hil_gps_hz"),
                            ("heartbeat", "heartbeat_sent", "heartbeat_hz")):
        times = [e["t_monotonic"] for e in _in_window(ev, kind, lo, hi)]
        rate = ((len(times) - 1) / (times[-1] - times[0])
                if len(times) > 1 and times[-1] > times[0] else None)
        input_streams[name] = {"count": len(times), "configured_hz": expected[key],
                               "declared_hz": (log.header or {}).get(key),
                               "measured_hz": rate,
                               "max_gap_s": _max_window_gap(times, lo, hi)}
    plant_validity["input_streams"] = input_streams

    # ---- host observed
    a_ev = _in_window(ev, "actuator_received", lo, hi)
    a_t = [e["t_monotonic"] for e in a_ev]
    a_iv = _intervals(a_t)
    hb_t = [e["t_monotonic"] for e in _in_window(ev, "heartbeat_received", lo, hi)]
    hb_iv = _intervals(hb_t)
    span = (hi - lo) if hi > lo else None
    exceed = {}
    for b in exceedance_bounds_s:
        n = sum(1 for x in a_iv if x > b)
        exceed[f"{b:g}s"] = {"count": n, "fraction": (n / len(a_iv)) if a_iv else None}
    if log.schema in MODERN_SCHEMAS:
        gaps = _in_window(ev, "inbound_seq_gap", lo, hi)
        inbound_loss = {"available": True, "missing_frames": sum(e["missing"] for e in gaps),
                        "gap_events": len(gaps),
                        "sequence_anomalies": len(_in_window(ev, "inbound_seq_anomaly", lo, hi)),
                        "note": "forward MAVLink sequence gaps across all inbound messages; "
                                "duplicates/backwards packets are excluded and counted as anomalies. "
                                "Reordering, reboot and advances of 128 or more make actual loss ambiguous; "
                                "trailing loss is unobservable. This is sequence-gap evidence, not exact packet loss"}
    else:
        inbound_loss = _unavailable("legacy log has no MAVLink sequence numbers")
    host_observed = {
        "actuator_frame_arrival_interval_ms": distribution([x * 1e3 for x in a_iv]),
        "actuator_frame_rate_hz": (len(a_t) / span) if span else None,
        "actuator_arrival_interval_exceedances": exceed,
        "max_actuator_arrival_gap_s": _max_window_gap(a_t, lo, hi),
        "heartbeat_arrival_interval_s": distribution(hb_iv),
        "max_heartbeat_arrival_gap_s": _max_window_gap(hb_t, lo, hi),
        "inbound_frame_loss": inbound_loss,
        **({"sequence_integrity": sequence_integrity(ev, lo, hi, log.header)} if log.schema == "cw-events-3" else {}),
        "observation_resolution_s": resolution,
        "observation_resolution_note": (
            "arrival timestamps are host poll times; percentiles below this resolution are not meaningful"),
    }

    # ---- target reported
    cpu = [e["cpu_percent"] for e in _in_window(ev, "sys_status", lo, hi)]
    est = [e for e in _in_window(ev, "estimator_status", lo, hi)]
    if log.schema in MODERN_SCHEMAS:
        tt = [e["target_time_usec"] for e in a_ev if "target_time_usec" in e]
        if log.schema == "cw-events-3":
            # Two PX4 threads can put a frame on the wire late; the target clock, not arrival order, orders the frames.
            inversions = sum(1 for a, b in zip(tt, tt[1:]) if b < a)
            tt = sorted(tt)
            tiv = [(b - a) / 1e3 for a, b in zip(tt, tt[1:])]
            target_out = {"available": True, "interval_ms": distribution(tiv),
                          "clock": "target hrt (HIL_ACTUATOR_CONTROLS.time_usec), independent of the host clock; frames ordered by it",
                          "backward_steps": inversions, "arrival_order_inversions": inversions,
                          "duplicate_target_timestamps": sum(1 for x in tiv if x == 0)}
            # An inversion is benign only where a late-arriving actuator frame (seq_event late_arrival) explains it; a target clock
            # that steps backwards while frames arrive in sequence order is a target-time defect and is gated.
            hil_late = sum(1 for e in _in_window(ev, "seq_event", lo, hi)
                           if e["seq_class"] == "late_arrival" and e["message_type"] == "HIL_ACTUATOR_CONTROLS")
            target_out["actuator_late_arrivals_in_window"] = hil_late
            target_out["unexplained_inversions"] = max(0, inversions - hil_late)
        else:
            tiv = [(b - a) / 1e3 for a, b in zip(tt, tt[1:])]
            target_out = {"available": True, "interval_ms": distribution(tiv),
                          "clock": "target hrt (HIL_ACTUATOR_CONTROLS.time_usec), independent of the host clock",
                          "backward_steps": sum(1 for x in tiv if x < 0)}
        flags = sorted({e["flags"] for e in a_ev if "flags" in e})
        lockstep = {"available": True, "flags_observed": flags,
                    "lockstep_bit_set": any(f & 1 for f in flags) if flags else None}
    else:
        target_out = _unavailable("legacy log did not record HIL_ACTUATOR_CONTROLS.time_usec")
        lockstep = _unavailable("legacy log did not record HIL_ACTUATOR_CONTROLS.flags")
    target_reported = {
        "target_cpu_load_percent": (
            {**distribution(cpu), "definition": "MAVLink SYS_STATUS.load/10 (PX4 cpuload.load); measurement "
             "basis differs by OS -- informational, not a cross-platform gate",
             "comparability": "similar_not_identical"} if cpu else _unavailable("no SYS_STATUS samples in window")),
        "target_actuator_output_interval": target_out,
        "lockstep_flag": lockstep,
        "estimator_health": ({"samples": len(est), "healthy_fraction": sum(1 for e in est if e.get("healthy")) / len(est),
                              "max_sample_gap_s": _max_window_gap([e["t_monotonic"] for e in est], lo, hi)}
                             if est else _unavailable("no ESTIMATOR_STATUS samples in window")),
    }

    return {
        "metrics_version": METRICS_VERSION_3 if log.schema == "cw-events-3" else METRICS_VERSION,
        "log_schema": log.schema,
        "window": {"reference": "first hil_sensor_sent", "warmup_s": warmup_s, "measure_s": measure_s,
                   "effective_start_s": lo - t_ref, "effective_end_s": hi - t_ref,
                   "log_duration_s": t_end_log - t_ref, "truncated": truncated},
        "plant_validity": plant_validity,
        "host_observed": host_observed,
        "target_reported": target_reported,
        "not_measured": [dict(x) for x in NOT_MEASURED],
    }


def sequence_integrity(ev, lo, hi, header):
    """Sequence integrity of a cw-events-3 log over the frozen window (reorder-tolerant, digest-aware; see common_pil/seqtrack.py).

    Events outside the window are counted but not gated (a PARAM_VALUE burst about 9-10 s after start is normal). A gap's
    losses belong to the window in which the gap was detected. The log is `closed` only if the session wrote its seq_close.
    """
    from common_pil import seqtrack

    def bucket():
        return {"forward_gap_events": 0, "late_arrivals": 0, "same_seq_distinct_messages": 0, "byte_identical_duplicates": 0,
                "unresolved_backward": 0, "lost_values": 0, "unexplained_by_two_sender_race": 0}
    inside, outside = bucket(), bucket()
    partner_types, opener_types, delays = {}, {}, []
    for e in ev:
        if e["kind"] == "seq_event":
            cls = e["seq_class"]
            t_ref = e.get("gap_detected_t", e["t_monotonic"]) if cls == "loss_expired" else e["t_monotonic"]
            b = inside if lo <= t_ref <= hi else outside
            if cls == "forward_gap":
                b["forward_gap_events"] += 1
            elif cls == "loss_expired":
                b["lost_values"] += 1
            elif cls in ("late_arrival", "same_seq_distinct_message", "byte_identical_duplicate", "unresolved_backward"):
                b[{"late_arrival": "late_arrivals", "same_seq_distinct_message": "same_seq_distinct_messages",
                   "byte_identical_duplicate": "byte_identical_duplicates", "unresolved_backward": "unresolved_backward"}[cls]] += 1
                if cls in ("late_arrival", "same_seq_distinct_message"):
                    other = e.get("partner_type")
                    if not seqtrack.explained_by_two_sender_race(e["message_type"], other):
                        b["unexplained_by_two_sender_race"] += 1
                    if b is inside:
                        key = f"{e['message_type']}|{other}"
                        (opener_types if cls == "late_arrival" else partner_types)[key] = (opener_types if cls == "late_arrival" else partner_types).get(key, 0) + 1
                        if cls == "late_arrival" and "partner_delay_s" in e:
                            delays.append(e["partner_delay_s"])
        elif e["kind"] == "seq_close":
            for src in e["per_source"]:
                for v, t0 in src["pending_gap_detected_t"].items():
                    (inside if lo <= t0 <= hi else outside)["lost_values"] += 1
    gaps = [e for e in ev if e["kind"] == "inbound_seq_gap" and lo <= e["t_monotonic"] <= hi]
    return {"tracker": (header or {}).get("sequence_tracking"), "closed": any(e["kind"] == "seq_close" for e in ev),
            "in_window": inside, "outside_window_not_gated": outside,
            "late_arrival_max_delay_s": max(delays) if delays else None,
            "late_arrival_pairs_message_and_gap_opener": opener_types, "same_seq_distinct_pairs_message_and_earlier_holder": partner_types,
            "frozen_rule_in_window": {"sequence_anomalies": sum(1 for e in ev if e["kind"] == "inbound_seq_anomaly" and lo <= e["t_monotonic"] <= hi),
                                      "missing_frames": sum(e["missing"] for e in gaps)},
            "note": "byte-identical duplicates, unresolved backwards values, unexplained pairs and lost values are all failures; late "
                    "arrivals and distinct shared values are benign only with single-instance evidence from the target"}


def evaluate_gates(m, gates):
    """Protocol validity gates (not performance thresholds). `gates` comes from the scenario spec."""
    pv, ho = m["plant_validity"], m["host_observed"]
    hz = pv["hil_sensor_rate_hz"]
    out = {
        "plant_rate_within_tolerance": (hz["measured"] is not None and abs(hz["measured"] - hz["configured"])
                                        <= gates["sensor_rate_tolerance_fraction"] * hz["configured"]),
        "max_sensor_send_gap_ok": (pv["max_sensor_send_gap_s"] is not None
                                   and pv["max_sensor_send_gap_s"] <= gates["max_sensor_send_gap_s"]),
        "max_actuator_arrival_gap_ok": (ho["max_actuator_arrival_gap_s"] is not None
                                        and ho["max_actuator_arrival_gap_s"] <= gates["max_actuator_arrival_gap_s"]),
        "max_heartbeat_arrival_gap_ok": (ho["max_heartbeat_arrival_gap_s"] is not None
                                         and ho["max_heartbeat_arrival_gap_s"] <= gates["max_heartbeat_arrival_gap_s"]),
        "outbound_write_failures_bounded": pv["outbound_write_failures"] <= pv["outbound_write_failure_limit"],
        "unarmed_throughout": pv.get("actuator_state_samples", 0) > 0 and pv.get("armed_actuator_frames", 1) == 0,
    }
    streams = pv.get("input_streams", {})
    out["frozen_input_streams_ok"] = bool(streams) and all(
        s["declared_hz"] in (None, s["configured_hz"])
        and s["count"] >= 2
        and s["measured_hz"] is not None
        and abs(s["measured_hz"] - s["configured_hz"])
            <= gates["sensor_rate_tolerance_fraction"] * s["configured_hz"]
        and s["max_gap_s"] <= max(gates["max_sensor_send_gap_s"], 2 / s["configured_hz"])
        for s in streams.values()) and set(streams) == {"sensor", "gps", "heartbeat"}
    out["all_pass"] = all(out.values())
    return out


def nominal_estimator_ready(metrics):
    """Primary nominal comparisons need comparable active estimator work.

    This eligibility policy is separate from the frozen S1 transport gates;
    failed/degraded runs remain valid evidence, but never nominal primaries.
    """
    health = metrics["target_reported"].get("estimator_health", {})
    if not isinstance(health, dict):
        return False
    for key in ("samples", "healthy_fraction", "max_sample_gap_s"):
        value = health.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            return False
    window = metrics["window"]
    span = window["effective_end_s"] - window["effective_start_s"]
    return (0 <= health["healthy_fraction"] <= 1 and health["max_sample_gap_s"] >= 0
            and health.get("samples", 0) >= math.ceil(span * ESTIMATOR_MIN_SAMPLE_HZ)
            and health.get("healthy_fraction", 0) >= ESTIMATOR_MIN_HEALTHY_FRACTION
            and health.get("max_sample_gap_s", float("inf")) <= ESTIMATOR_MAX_SAMPLE_GAP_S)
