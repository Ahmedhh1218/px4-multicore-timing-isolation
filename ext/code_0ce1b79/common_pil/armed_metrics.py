"""Metric extraction for armed virtual-plant runs (TASK-035, ``rq4-metrics-1``).

Everything is recomputed from the raw ``cw-armed-events-1`` log plus the frozen
scenario spec; nothing is taken from a live run's in-memory state. Clock
domains are never mixed:

  host      ``t_monotonic`` of the host; truth, references, arrival times.
  target    ``HIL_ACTUATOR_CONTROLS.time_usec`` (target hrt) -- only ever
            differenced against itself (actuator output cadence).

Tracking error is *truth minus commanded reference at the same host time*.
Estimate error uses truth interpolated at the host arrival time of the
estimate, so it includes stream period and transport delay (no compensation).

Deliberately absent: sensor-to-actuator latency (see common_pil/metrics.py) and
any statistical claim -- a single run yields point values only.
"""
import math

import numpy as np

from common_pil import armed_spec
from common_pil.metrics import distribution

METRICS_VERSION = "rq4-metrics-1"
AXES = ("north", "east", "down")


def _first_phase(events, name):
    for e in events:
        if e["kind"] == "phase" and e["name"] == name:
            return e["t_monotonic"]
    return None


def _quat_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


def _stats(err):
    """RMSE/max/mean-abs of an (n,3) error array per axis plus 3D and horizontal norms."""
    if len(err) == 0:
        return {"available": False, "samples": 0}
    e = np.asarray(err, float)
    n3, nh = np.linalg.norm(e, axis=1), np.linalg.norm(e[:, :2], axis=1)
    out = {"available": True, "samples": int(len(e)),
           "rmse_m": {a: float(np.sqrt(np.mean(e[:, i] ** 2))) for i, a in enumerate(AXES)},
           "max_abs_m": {a: float(np.max(np.abs(e[:, i]))) for i, a in enumerate(AXES)},
           "rmse_3d_m": float(np.sqrt(np.mean(n3 ** 2))), "max_3d_m": float(np.max(n3)),
           "rmse_horizontal_m": float(np.sqrt(np.mean(nh ** 2))), "max_horizontal_m": float(np.max(nh)),
           "mean_3d_m": float(np.mean(n3))}
    return out


def _series(events, kind, keys):
    rows = [e for e in events if e["kind"] == kind]
    t = np.array([e["t_monotonic"] for e in rows], float)
    cols = {k: np.array([e[k] for e in rows], float) for k in keys}
    return t, cols


def armed_window(events):
    """(t_armed, t_disarmed) from the raw stream.

    The armed flag of HIL_ACTUATOR_CONTROLS (tens of Hz) is authoritative; the 1 Hz HEARTBEAT flag may lag it by up
    to a second and is only used when no actuator frame exists.
    """
    for kinds in (("actuator_received",), ("vehicle_state",)):
        t_arm = t_dis = None
        for e in events:
            if e["kind"] not in kinds:
                continue
            if t_arm is None:
                if e["armed"]:
                    t_arm = e["t_monotonic"]
            elif not e["armed"]:
                t_dis = e["t_monotonic"]
                break
        if t_arm is not None:
            return t_arm, t_dis
    return None, None


def _windows(spec, t_track0, t_track_end):
    """Absolute host-time windows for the four named tracking windows (clipped to the tracked span)."""
    ref = spec["reference"]
    ev = ref["events"]
    t_step = ev[spec["step_metrics"]["step_event_index"]]["t_s"]
    t_sq0 = next(e["t_s"] for e in ev if e["kind"] == "line")
    end = ref["end_s"]
    rel = {"hold": (0.0, t_step), "step": (t_step, t_sq0), "square": (t_sq0, end - 8.0),
           "final_hold": (end - 8.0, end)}
    span = t_track_end - t_track0
    return {k: (t_track0 + a, t_track0 + min(b, span)) for k, (a, b) in rel.items() if a < span}


def tracking_metrics(events, spec, t_track0, t_track_end):
    t, c = _series(events, "truth", ("pos",))
    if t_track0 is None or len(t) == 0:
        return {"available": False, "reason": "the run never reached the tracking phase"}
    sel = (t >= t_track0) & (t <= t_track_end)
    pos = c["pos"][sel]
    tt = t[sel] - t_track0
    ref = np.array([armed_spec.reference_at(spec, x)[0] for x in tt])
    err = pos - ref
    windows = {}
    for name, (a, b) in _windows(spec, t_track0, t_track_end).items():
        m = (t[sel] >= a) & (t[sel] <= b)
        windows[name] = _stats(err[m])
    out = {"available": True, "overall": _stats(err), "windows": windows,
           "span_s": float(t_track_end - t_track0),
           "truncated": bool(t_track_end - t_track0 < spec["reference"]["end_s"] - 0.5),
           "definition": spec["metrics"]["error_definitions"]["tracking_error"]}
    # consistency: the logged commanded setpoints equal the spec evaluated at their own track time
    sps = [e for e in events if e["kind"] == "setpoint_sent" and e["track_t_s"] is not None]
    worst = 0.0
    for e in sps:
        want = armed_spec.reference_at(spec, e["track_t_s"])[0]
        worst = max(worst, max(abs(a - b) for a, b in zip(e["pos"], want)))
    out["logged_setpoints"] = {"count": len(sps), "max_abs_diff_to_spec_m": worst}
    return out


def step_metrics(events, spec, t_track0, t_track_end):
    t, c = _series(events, "truth", ("pos",))
    if t_track0 is None or len(t) == 0:
        return {"available": False, "reason": "the run never reached the tracking phase"}
    t_step, p_from, p_to = armed_spec.step_event(spec)
    cfg = spec["step_metrics"]
    t_win_end = spec["reference"]["events"][cfg["step_event_index"] + 1]["t_s"]
    if t_track_end - t_track0 < t_win_end - 0.5:
        return {"available": False, "reason": "tracking ended before the step window completed"}
    d = np.array(p_to) - np.array(p_from)
    size = float(np.linalg.norm(d))
    u = d / size
    a, b = t_track0 + t_step, t_track0 + t_win_end
    m = (t >= a) & (t <= b)
    ts, pos = t[m] - a, c["pos"][m]
    s = (pos - np.array(p_from)) @ u
    cross = np.linalg.norm((pos - np.array(p_from)) - np.outer(s, u), axis=1)
    lo, hi = cfg["rise_fractions"]

    def first_cross(frac):
        idx = np.nonzero(s >= frac * size)[0]
        return float(ts[idx[0]]) if len(idx) else None

    t10, t90 = first_cross(lo), first_cross(hi)
    band = cfg["settle_band_m"]
    outside = np.nonzero(np.abs(s - size) > band)[0]
    if len(outside) == 0:
        settle = 0.0
    elif outside[-1] == len(s) - 1:
        settle = None  # still outside the band at the end of the window
    else:
        settle = float(ts[outside[-1] + 1])
    ss_mask = ts >= (ts[-1] - cfg["steady_state_window_s"])
    return {"available": True, "step_size_m": size, "direction_ned": [float(x) for x in u],
            "overshoot_percent": float(max(0.0, np.max(s) - size) / size * 100.0),
            "peak_along_step_m": float(np.max(s)),
            "rise_time_10_90_s": (t90 - t10) if (t10 is not None and t90 is not None) else None,
            "delay_to_10_percent_s": t10,
            "settling_time_s": settle, "settle_band_m": band,
            "settled": settle is not None,
            "steady_state_error_m": float(np.mean(np.abs(size - s[ss_mask]))),
            "max_cross_track_m": float(np.max(cross)),
            "window_s": [t_step, t_win_end]}


def estimate_metrics(events, t_lo, t_hi):
    t, c = _series(events, "truth", ("pos", "vel", "q"))
    lpe_t, lpe = _series(events, "local_position_est", ("pos", "vel"))
    att_t, att = _series(events, "attitude_est", ("roll", "pitch", "yaw"))
    out = {"definition": "estimate minus truth interpolated at the host arrival time of the estimate; "
                         "includes stream period and transport delay"}
    if len(t) < 2 or t_lo is None:
        return {"available": False, "reason": "no truth or no armed window", **out}
    m = (lpe_t >= t_lo) & (lpe_t <= t_hi) & (lpe_t >= t[0]) & (lpe_t <= t[-1])
    if m.any():
        tp = np.column_stack([np.interp(lpe_t[m], t, c["pos"][:, i]) for i in range(3)])
        tv = np.column_stack([np.interp(lpe_t[m], t, c["vel"][:, i]) for i in range(3)])
        out["position"] = _stats(lpe["pos"][m] - tp)
        out["velocity_rmse_mps"] = {a: float(np.sqrt(np.mean((lpe["vel"][m][:, i] - tv[:, i]) ** 2)))
                                    for i, a in enumerate(AXES)}
        out["local_position_rate_hz"] = float((m.sum() - 1) / (lpe_t[m][-1] - lpe_t[m][0])) if m.sum() > 1 else None
    else:
        out["position"] = {"available": False, "samples": 0}
    ma = (att_t >= t_lo) & (att_t <= t_hi) & (att_t >= t[0]) & (att_t <= t[-1])
    if ma.any():
        eul = np.array([_quat_to_euler(q) for q in c["q"]])
        est = np.column_stack([att["roll"][ma], att["pitch"][ma], att["yaw"][ma]])
        tru = np.column_stack([np.interp(att_t[ma], t, eul[:, i]) for i in range(3)])
        diff = est - tru
        diff[:, 2] = (diff[:, 2] + math.pi) % (2 * math.pi) - math.pi
        out["attitude_rmse_deg"] = {n: float(np.degrees(np.sqrt(np.mean(diff[:, i] ** 2))))
                                    for i, n in enumerate(("roll", "pitch", "yaw"))}
        out["attitude_max_abs_deg"] = {n: float(np.degrees(np.max(np.abs(diff[:, i]))))
                                       for i, n in enumerate(("roll", "pitch", "yaw"))}
        out["attitude_samples"] = int(ma.sum())
    out["available"] = True
    return out


def px4_view_metrics(events, spec, t_track0, t_track_end):
    lpe_t, lpe = _series(events, "local_position_est", ("pos",))
    if t_track0 is None or len(lpe_t) == 0:
        return {"available": False}
    m = (lpe_t >= t_track0) & (lpe_t <= t_track_end)
    if not m.any():
        return {"available": False}
    ref = np.array([armed_spec.reference_at(spec, x - t_track0)[0] for x in lpe_t[m]])
    return {**_stats(lpe["pos"][m] - ref), "definition": spec["metrics"]["error_definitions"]["px4_view_error"]}


def control_effort(events, t_lo, t_hi):
    fr = [e for e in events if e["kind"] == "actuator_received" and e.get("armed")
          and t_lo is not None and t_lo <= e["t_monotonic"] <= t_hi]
    if len(fr) < 2:
        return {"available": False, "frames": len(fr)}
    u = np.array([e["controls"][:4] for e in fr], float)
    collective = u.mean(axis=1)
    spread = u - collective[:, None]
    return {"available": True, "frames": len(fr),
            "collective_mean": float(collective.mean()), "collective_max": float(collective.max()),
            "collective_min": float(collective.min()),
            "differential_rms": float(np.sqrt(np.mean(spread ** 2))),
            "mean_abs_frame_delta": float(np.mean(np.abs(np.diff(u, axis=0)))),
            "upper_saturation_fraction": float(np.mean(u.max(axis=1) >= 0.98)),
            "lower_clip_fraction": float(np.mean(u.min(axis=1) <= 0.02)),
            "definition": "controls[0..3] of armed HIL_ACTUATOR_CONTROLS frames inside the stated window; motor signal domain"}


def actuator_timing(events, spec, t_lo, t_hi):
    cfg = spec["metrics"]["actuator_timing"]
    T = cfg["period_ms"]
    fr = [e for e in events if e["kind"] == "actuator_received" and e.get("armed")
          and t_lo is not None and t_lo <= e["t_monotonic"] <= t_hi]
    if len(fr) < 3:
        return {"available": False, "frames": len(fr), "reason": "fewer than three armed actuator frames"}
    tt = np.array([e["target_time_usec"] for e in fr], float)
    iv = np.diff(tt) / 1e3
    fwd = iv[iv > 0]
    host = np.diff([e["t_monotonic"] for e in fr]) * 1e3
    missed = int(np.sum(np.maximum(0, np.round(fwd / T) - 1)))
    exceed = {f"{m:g}x": {"count": int(np.sum(fwd > m * T)), "fraction": float(np.mean(fwd > m * T))}
              for m in cfg["exceedance_multiples"]}
    span = (tt[-1] - tt[0]) / 1e6
    return {"available": True, "clock": cfg["clock"], "frames": len(fr), "period_ms": T,
            "interval_ms": distribution([float(x) for x in fwd]),
            "backward_or_zero_steps": int(np.sum(iv <= 0)),
            "achieved_rate_hz": float((len(fr) - 1) / span) if span > 0 else None,
            "exceedance": exceed,
            "deadline_miss": {"definition": cfg["deadline_miss_definition"],
                              "intervals_over_1p5_periods": int(np.sum(fwd > 1.5 * T)),
                              "missed_periods": missed,
                              "miss_rate": float(missed / (missed + len(fwd)))},
            "host_arrival_interval_ms": distribution([float(x) for x in host]),
            "target_to_host_span_ratio": float(span / (fr[-1]["t_monotonic"] - fr[0]["t_monotonic"]))
            if fr[-1]["t_monotonic"] > fr[0]["t_monotonic"] else None,
            "caveat": cfg["caveat"]}


def vehicle_and_events(events, t_arm):
    states = [e for e in events if e["kind"] == "vehicle_state"]
    transitions, last = [], None
    for e in states:
        key = (e["armed"], e["main_mode"], e["sub_mode"])
        if key != last:
            transitions.append({"t_rel_arm_s": (e["t_monotonic"] - t_arm) if t_arm is not None else None,
                                "armed": e["armed"], "main": e["main_mode"], "sub": e["sub_mode"],
                                "system_status": e["system_status"]})
            last = key
    fs_events, active, dur_max, since = 0, False, 0.0, None
    for e in states:
        crit = e["armed"] and e["system_status"] == 5
        if crit and not active:
            fs_events, since = fs_events + 1, e["t_monotonic"]
        if not crit and active:
            dur_max = max(dur_max, e["t_monotonic"] - since)
        active = crit
    if active and states:
        dur_max = max(dur_max, states[-1]["t_monotonic"] - since)
    sent = [e for e in events if e["kind"] == "command_sent"]
    acks = [e for e in events if e["kind"] == "command_ack"]
    cmds = []
    for s in sent:
        if s.get("attempt", 0) != 0:
            continue
        got = next((a for a in acks if a["command"] == s["command"] and a["t_monotonic"] >= s["t_monotonic"]), None)
        cmds.append({"name": s["name"], "t_rel_arm_s": (s["t_monotonic"] - t_arm) if t_arm is not None else None,
                     "ack_result": got["result"] if got else None,
                     "ack_latency_s": (got["t_monotonic"] - s["t_monotonic"]) if got else None,
                     "note": s.get("note", "")})
    texts = [e for e in events if e["kind"] == "statustext"]
    return {"nav_state_transitions": transitions, "failsafe_activations": fs_events,
            "failsafe_max_duration_s": dur_max, "commands": cmds,
            "statustext": {"count": len(texts),
                           "warnings_or_worse": [{"severity": e["severity"], "text": e["text"][:120]}
                                                 for e in texts if e["severity"] <= 4][:20]},
            "aborts": [{"code": e["code"], "severity": e["severity"], "detail": e["detail"]}
                       for e in events if e["kind"] == "abort"]}


def _rate(times, _expected_hz=None):
    if len(times) < 2 or times[-1] <= times[0]:
        return None
    return (len(times) - 1) / (times[-1] - times[0])


def validity_gates(events, header, spec, m, t_arm, t_end):
    sc = spec["scenario"]
    sensors = [e["t_monotonic"] for e in events if e["kind"] == "hil_sensor_sent"]
    gps = [e["t_monotonic"] for e in events if e["kind"] == "hil_gps_sent"]
    tol = 0.02
    truth = [e for e in events if e["kind"] == "truth"]
    fails = sum(e["kind"] in ("write_timeout", "write_error", "read_error") for e in events)
    lo = t_arm if t_arm is not None else (sensors[0] if sensors else 0.0)
    s_in = [t for t in sensors if lo <= t <= t_end]
    gaps = np.diff(s_in) if len(s_in) > 1 else np.array([0.0])
    rate = _rate(sensors, sc["hil_sensor_hz"])
    end_ev = next((e for e in reversed(events) if e["kind"] == "scenario_end"), None)
    tr = m["tracking"]
    g = {
        "log_matches_scenario_hash": header["scenario_sha256"] == armed_spec.armed_scenario_sha256(spec),
        "log_matches_plant_config": header["plant_config_sha256"] == armed_spec.armed_plant_config_sha256(spec),
        "sensor_rate_within_2pct": rate is not None and abs(rate - sc["hil_sensor_hz"]) <= tol * sc["hil_sensor_hz"],
        "gps_rate_within_2pct": (_rate(gps, sc["hil_gps_hz"]) is not None
                                 and abs(_rate(gps, sc["hil_gps_hz"]) - sc["hil_gps_hz"]) <= tol * sc["hil_gps_hz"]),
        "max_sensor_gap_le_0p5s_while_armed": bool(gaps.max() <= 0.5),
        "write_or_read_failures_le_1pct": fails <= max(1, len(sensors) // 100),
        "truth_logged_every_sensor_tick": len(truth) >= 0.99 * len(sensors) / sc["truth_log_decimation"] - 1,
        "scenario_end_recorded": end_ev is not None,
        "vehicle_disarmed_at_end": end_ev is not None and end_ev["armed_at_end"] is False,
        "no_unacknowledged_commands": all(c["ack_result"] is not None for c in m["vehicle"]["commands"]
                                           if c["note"] in ("", "abort")) if m["vehicle"]["commands"] else True,
        "host_late_ticks_le_20": end_ev is not None and end_ev.get("late_ticks", 0) <= 20,
        "logged_reference_matches_spec": (not tr["available"]) or tr["logged_setpoints"]["max_abs_diff_to_spec_m"] < 1e-5,
    }
    g["all_pass"] = all(g.values())
    return g


def extract_armed_metrics(log, spec):
    """Compute every rq4 metric from a loaded armed log and the frozen scenario spec."""
    ev, hdr = log.events, log.header
    t_arm, t_dis = armed_window(ev)
    t_end = ev[-1]["t_monotonic"]
    t_track0 = _first_phase(ev, "TRACK")
    t_land = _first_phase(ev, "LAND")
    t_abort = next((e["t_monotonic"] for e in ev if e["kind"] == "abort"), None)
    t_track_end = None
    if t_track0 is not None:
        t_track_end = min(x for x in (t_land, t_abort, t_end) if x is not None)
    t_arm_hi = t_dis if t_dis is not None else t_end
    end_ev = next((e for e in reversed(ev) if e["kind"] == "scenario_end"), None)
    m = {
        "metrics_version": METRICS_VERSION,
        "log_schema": log.schema,
        "outcome": {"outcome": end_ev["outcome"] if end_ev else "invalid",
                    "reason": end_ev["reason"] if end_ev else "no scenario_end event",
                    "abort": end_ev.get("abort") if end_ev else None},
        "timeline_host_s": {
            "run_start": ev[0]["t_monotonic"], "armed": t_arm, "track_start": t_track0,
            "track_end": t_track_end, "disarmed": t_dis, "log_end": t_end,
            "armed_duration_s": (t_arm_hi - t_arm) if t_arm is not None else None,
            "phases": {e["name"]: e["t_monotonic"] for e in ev if e["kind"] == "phase"}},
        "tracking": tracking_metrics(ev, spec, t_track0, t_track_end) if t_track0 is not None
        else {"available": False, "reason": "the run never reached the tracking phase"},
        "step_response": step_metrics(ev, spec, t_track0, t_track_end) if t_track0 is not None
        else {"available": False, "reason": "the run never reached the tracking phase"},
        "estimate": estimate_metrics(ev, t_arm, t_arm_hi),
        "px4_view": px4_view_metrics(ev, spec, t_track0, t_track_end),
        "control_effort_tracking": control_effort(ev, t_track0, t_track_end) if t_track0 is not None
        else {"available": False},
        "control_effort_armed": control_effort(ev, t_arm, t_arm_hi),
        "actuator_timing": actuator_timing(ev, spec, t_arm, t_arm_hi),
        "vehicle": vehicle_and_events(ev, t_arm),
        "not_measured": [
            {"metric": "sensor_to_actuator_latency", "reason": "no correlation mechanism; see common_pil/metrics.py"},
            {"metric": "control_loop_execution_time", "reason": "no target-side instrumentation in this run"},
            {"metric": "statistical_performance", "reason": "one run yields point values, not a distribution"}],
    }
    m["gates"] = validity_gates(ev, hdr, spec, m, t_arm, t_arm_hi)
    return m
