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
        "env_before": {k: (eb or {}).get(k) for k in ENV_KEYS + ("eth_irqs", "user_rt_tasks")},
        "env_after": {k: (ea or {}).get(k) for k in ENV_KEYS + ("eth_irqs",)},
        "network": {**_deltas(eb, ea), "host_actuator_max_gap_ms": host_actuator_max_gap_ms(events_path, warmup_s, measure_s)},
        "user_rt_scans": tr.get("user_rt_scans"), "user_rt_task_violations": tr.get("user_rt_task_violations"),
    }


def _irq_masks(env):
    return {irq: v.get("smp_affinity") for irq, v in ((env or {}).get("eth_irqs") or {}).items()}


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
        if _irq_masks(env) != frozen["eth_irq_affinity"]:
            b.append(STOP + f"eth0 IRQ affinity ({when}) {_irq_masks(env)} differs from the frozen {frozen['eth_irq_affinity']}")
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
