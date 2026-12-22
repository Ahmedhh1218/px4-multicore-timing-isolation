"""TASK-043 Experiment 7 (design mb-10), host side: the run's RT evidence block and its validity gates.

Built only from persisted evidence: the target's result.json (written on the Pi by pi_runtime.py + pi_rt.py), the raw
watchdog log (rtwd.jsonl, hash-bound to the record) and the host event log (actuator arrivals). Every rule here is in the
frozen design (px4_scheduling, safety_watchdog, network_validity, env_frozen). A blocker whose text starts with
CAMPAIGN_STOP makes the matrix runner stop the campaign instead of retrying (plan sections 8-10).
"""
import hashlib
import json
from pathlib import Path

from common_pil.events import load_event_log

HERE = Path(__file__).resolve().parent
STOP = "CAMPAIGN_STOP: "
ENV_KEYS = ("kernel_release", "kernel_image_sha256", "cmdline_sha256", "boot_files_sha256", "bootloader_version", "sched_rt_period_us", "sched_rt_runtime_us",
            "sched_cfs_bandwidth_slice_us", "cgroup_controllers")
SCHED_OTHER, SCHED_FIFO = 0, 1


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def watchdog_source_sha256():
    return _sha(HERE / "task043_rtwd.c")


def host_actuator_max_gap_ms(events_path, warmup_s, measure_s):
    log = load_event_log(Path(events_path))
    ev = log.events
    t_ref = next(e["t_monotonic"] for e in ev if e["kind"] == "hil_sensor_sent")
    lo, hi = t_ref + warmup_s, min(t_ref + warmup_s + measure_s, ev[-1]["t_monotonic"])
    t = [e["t_monotonic"] for e in ev if e["kind"] == "actuator_received" and lo <= e["t_monotonic"] <= hi]
    return max((b - a) * 1e3 for a, b in zip(t, t[1:])) if len(t) > 1 else None


FRAME_PERIOD_MS = 10.0   # PX4's HIL actuator output period (100 Hz; mb-10 scenario)
SPAN_SPACING_MAX_MS = 15.0  # plan 41.58: inside the stalled span every frame follows the previous by < 1.5 periods


def transport_stall(events_path, warmup_s, measure_s, target_gap_max_ms):
    """Plan 41.56/41.58 (amendment mb-10i-a1): classify a host-observed actuator gap from the raw event log. A transport
    stall needs ALL of: (1) the host-side gap between two consecutive received frames exceeds target_gap_max_ms (the
    gate's own limit); (2) over the whole window every gap between consecutive received frames on PX4's own clock
    (target_time_usec) is positive and below target_gap_max_ms (no PX4-side pause); (3) the frames PX4 stamped across the
    stalled span, from the frame before the host gap to the first frame read on time again (host spacing back below 1.5
    periods), follow each other by less than SPAN_SPACING_MAX_MS on PX4's clock, i.e. no frame of the delayed burst is
    missing; (4) exactly one such host gap in the window. Returns the measures and "stall": bool."""
    log = load_event_log(Path(events_path))
    ev = log.events
    t_ref = next(e["t_monotonic"] for e in ev if e["kind"] == "hil_sensor_sent")
    lo, hi = t_ref + warmup_s, min(t_ref + warmup_s + measure_s, ev[-1]["t_monotonic"])
    a = [(e["t_monotonic"], e.get("target_time_usec")) for e in ev
         if e["kind"] == "actuator_received" and lo <= e["t_monotonic"] <= hi]
    out = {"host_max_gap_ms": None, "target_max_gap_ms": None, "target_gap_at_host_max_ms": None, "host_gaps_over_limit": None,
           "span_frames": None, "span_max_spacing_ms": None, "stall": False}
    if len(a) < 2 or any(u is None for _, u in a):
        return out
    hg = [((b[0] - x[0]) * 1e3, (b[1] - x[1]) / 1e3) for x, b in zip(a, a[1:])]
    i = max(range(len(hg)), key=lambda k: hg[k][0])
    over = sum(1 for g in hg if g[0] > target_gap_max_ms)
    j = i + 1  # the delayed burst: frames read after the gap until host spacing is back to normal
    while j + 1 < len(a) and (a[j + 1][0] - a[j][0]) * 1e3 < 0.5 * FRAME_PERIOD_MS:
        j += 1
    # review r2: include the boundary pair (last burst frame -> first frame read on time again); without a recovery frame
    # in the window the burst cannot be shown complete, so no stall
    span = [(a[k + 1][1] - a[k][1]) / 1e3 for k in range(i, j + 1)] if j + 1 < len(a) else []
    out.update(host_max_gap_ms=hg[i][0], target_max_gap_ms=max(g[1] for g in hg), target_gap_at_host_max_ms=hg[i][1],
               host_gaps_over_limit=over, span_frames=j - i + 1, span_max_spacing_ms=max(span) if span else None)
    out["stall"] = (hg[i][0] > target_gap_max_ms and over == 1 and min(g[1] for g in hg) > 0
                    and out["target_max_gap_ms"] < target_gap_max_ms and bool(span)
                    and out["span_max_spacing_ms"] < SPAN_SPACING_MAX_MS)
    return out


def _deltas(before, after):
    sb, sa = (before or {}).get("softnet") or [], (after or {}).get("softnet") or []
    soft = [{k: a[k] - b[k] for k in ("processed", "dropped", "time_squeeze")} for b, a in zip(sb, sa)]
    kb, ka = (before or {}).get("ksoftirqd_ticks") or {}, (after or {}).get("ksoftirqd_ticks") or {}
    return {"softnet_delta": soft if len(sb) == len(sa) and sb else None,
            "ksoftirqd_ticks_delta": {k: ka[k] - kb[k] for k in kb if k in ka} or None}


def rt_block(target_result, wd_log_path, events_path, warmup_s, measure_s):
    tr = target_result
    wd = tr.get("rt_watchdog") or {}
    raw = Path(wd_log_path)
    raw_ok = raw.is_file() and _sha(raw) == wd.get("log_sha256")
    records = [json.loads(ln) for ln in raw.read_text().splitlines() if ln.strip()] if raw_ok else None
    eb, ea = tr.get("env_before"), tr.get("env_after")
    wd_bin = raw.with_name("task043_rtwd")
    return {
        "px4_sched_requested": tr.get("px4_sched_requested"),
        "rtprio_set": tr.get("rtprio_set"),
        "threads_before": tr.get("px4_threads_detail_before"),
        "threads_with_co_runner": tr.get("px4_threads_detail_with_co_runner"),
        "watchdog": {"build": tr.get("rt_watchdog_build"), "returncode": wd.get("returncode"), "argv": wd.get("argv"),
                     "timed_out": wd.get("timed_out"), "token": wd.get("token"),
                     "binary_sha256_copied": _sha(wd_bin) if wd_bin.is_file() else None,
                     "log_sha256": wd.get("log_sha256"), "raw_log_bound": raw_ok, "records": records},
        "env_before": {k: (eb or {}).get(k) for k in ENV_KEYS + ("eth_irqs", "user_rt_tasks")
                       + (("eth_irq_label",) if "eth_irq_label" in (eb or {}) else ())},
        "env_after": {k: (ea or {}).get(k) for k in ENV_KEYS + ("eth_irqs",)
                      + (("eth_irq_label",) if "eth_irq_label" in (ea or {}) else ())},
        "network": {**_deltas(eb, ea), "host_actuator_max_gap_ms": host_actuator_max_gap_ms(events_path, warmup_s, measure_s)},
        "user_rt_scans": tr.get("user_rt_scans"), "user_rt_task_violations": tr.get("user_rt_task_violations"),
    }


def _irq_masks(env):
    return {irq: v.get("smp_affinity") for irq, v in ((env or {}).get("eth_irqs") or {}).items()}


def env_block(tr):
    """Plan 41.64 (non-RT designs, mb-11i): the environment identity a run recorded before and after (platform.env_identity)."""
    eb, ea = (tr or {}).get("env_before"), (tr or {}).get("env_after")
    pick = lambda e: None if e is None else {k: e.get(k) for k in ENV_KEYS + ("eth_irqs",)  # noqa: E731
                                              + (("eth_irq_label",) if "eth_irq_label" in e else ())
                                              + (("vcgencmd_sha256",) if "vcgencmd_sha256" in e else ())}
    return {"env_before": pick(eb), "env_after": pick(ea)}


def env_blockers(rec, design):
    """Plan 41.64: the environment part of rt_blockers for a non-RT design; a mismatch STOPs the campaign as in mb-10i."""
    b = []
    frozen = design["env_frozen"]
    for when in ("env_before", "env_after"):
        env = (rec or {}).get(when)
        if not env:
            b.append(STOP + f"environment identity ({when}) was not recorded")
            continue
        for k in ENV_KEYS:
            if frozen.get(k) is None or str(env.get(k)) != str(frozen[k]):
                b.append(STOP + f"environment {k} ({when}) {env.get(k)!r} differs from the frozen {frozen.get(k)!r}")
        label, want_label = env.get("eth_irq_label", "eth0"), design.get("link_interface", "eth0")
        if label != want_label:
            b.append(STOP + f"network record ({when}) is for {label}, the design's link interface is {want_label}")
        if not _irq_masks(env):
            b.append(STOP + f"no {label} IRQ line was found ({when})")
        elif _irq_masks(env) != frozen["eth_irq_affinity"]:
            b.append(STOP + f"{label} IRQ affinity ({when}) {_irq_masks(env)} differs from the frozen {frozen['eth_irq_affinity']}")
        want_tool = (design.get("platform_tools") or {}).get("vcgencmd_sha256")
        if want_tool is not None and env.get("vcgencmd_sha256") != want_tool:  # plan 41.67 (amendment mb-11i-a1)
            b.append(STOP + f"vcgencmd on the target ({when}) {env.get('vcgencmd_sha256')!r} differs from the design's "
                     f"platform_tools.vcgencmd_sha256 {want_tool!r}")
    return b


def rt_blockers(rt, design, condition):
    """Blockers for one mb-10 run (empty list = this part of the run is valid)."""
    b = []
    want = design["conditions"][condition]["px4_sched"]
    arm = design["px4_scheduling"]["arms"][want]
    if rt.get("px4_sched_requested") != want:
        b.append(f"PX4 scheduling arm recorded {rt.get('px4_sched_requested')!r}, condition requires {want!r}")
    lim = ((rt.get("rtprio_set") or {}).get("self_limits") or {})
    if str(lim.get("soft")) != str(arm["runner_soft_rlimit_rtprio"]) or str(lim.get("hard")) != "99":
        b.append(f"runner RLIMIT_RTPRIO {lim} differs from the arm's soft {arm['runner_soft_rlimit_rtprio']} / hard 99")
    for when in ("threads_before", "threads_with_co_runner"):
        th = ((rt.get(when) or {}).get("threads")) or []
        if not th:
            b.append(f"PX4 per-thread scheduling not recorded ({when})")
            continue
        if want == "other" and any(t["policy"] != SCHED_OTHER for t in th):
            b.append(f"OTHER arm: a PX4 thread is not SCHED_OTHER ({when})")
        if want == "rt":
            wq = [t for t in th if t["name"].startswith("wq:")]
            if not wq or any(t["policy"] != SCHED_FIFO for t in wq):
                b.append(f"RT arm: not every wq:* thread is SCHED_FIFO ({when})")
    wd = rt.get("watchdog") or {}
    build = wd.get("build") or {}
    if build.get("source_sha256") != watchdog_source_sha256():
        b.append("safety watchdog was not built from the committed task043_rtwd.c")
    if not build.get("binary_sha256") or wd.get("binary_sha256_copied") != build.get("binary_sha256"):
        b.append(STOP + "the executed safety-watchdog binary is missing or differs from its recorded build")
    if rt.get("user_rt_task_violations") or not rt.get("user_rt_scans"):
        b.append(STOP + f"CPU-2 exclusivity not shown during the run (scans {rt.get('user_rt_scans')}, "
                        f"violations {rt.get('user_rt_task_violations')})")
    recs = wd.get("records")
    if not wd.get("raw_log_bound") or recs is None:
        b.append("safety watchdog raw log missing or not bound to the record")
    else:
        kinds = [r.get("kind") for r in recs]
        if any(k == "stall" for k in kinds):
            b.append(STOP + "the safety watchdog recorded a starvation stall")
        if "armed" not in kinds or "target" not in kinds or recs[-1].get("kind") != "end" or recs[-1].get("reason") != "px4_exited" \
                or wd.get("returncode") != 0:
            b.append(STOP + f"the safety watchdog did not arm and end cleanly (returncode {wd.get('returncode')}, kinds {kinds})")
    if wd.get("timed_out") or (wd.get("token") or {}).get("exe") is None:
        b.append(STOP + "the safety watchdog timed out or was never bound to PX4 by its launch token")
    if (rt.get("env_before") or {}).get("user_rt_tasks"):
        b.append(STOP + f"user-space SCHED_FIFO/RR tasks existed before the run: {rt['env_before']['user_rt_tasks']}")
    frozen = design["env_frozen"]
    for when in ("env_before", "env_after"):
        env = rt.get(when) or {}
        for k in ENV_KEYS:
            if frozen.get(k) is None or str(env.get(k)) != str(frozen[k]):
                b.append(STOP + f"environment {k} ({when}) {env.get(k)!r} differs from the frozen {frozen.get(k)!r}")
        label = env.get("eth_irq_label", "eth0")  # records before the i.MX port carry no label: the Pi's eth0
        want_label = design.get("link_interface", "eth0")
        if label != want_label:
            b.append(STOP + f"network record ({when}) is for {label}, the design's link interface is {want_label}")
        if not _irq_masks(env):
            b.append(STOP + f"no {label} IRQ line was found ({when}): the network-validity record is empty")
        if _irq_masks(env) != frozen["eth_irq_affinity"]:
            b.append(STOP + f"{label} IRQ affinity ({when}) {_irq_masks(env)} differs from the frozen {frozen['eth_irq_affinity']}")
    net = rt.get("network") or {}
    sd = net.get("softnet_delta")
    if not sd:
        b.append(STOP + "softnet counters not recorded before and after the run")
    elif any(x["dropped"] != 0 for x in sd):
        b.append(STOP + f"network packets dropped during the run (softnet dropped deltas {[x['dropped'] for x in sd]})")
    gap = net.get("host_actuator_max_gap_ms")
    lim_gap = design["network_validity"]["gates"]["host_actuator_gap_max_ms"]
    if gap is None or gap > lim_gap:
        b.append(STOP + f"host-observed actuator stream gap {gap} ms exceeds {lim_gap} ms")
    return b
