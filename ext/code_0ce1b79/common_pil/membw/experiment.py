"""cw-1.4.0: memory-bandwidth interference experiment layer on top of the cw-1.2.0 flight side (TASK-034).

The flight side (scenario S1-unarmed-hold-300s-v3, plant, workload W1-bootstrap-corrected, gates, cw-metrics-1.1.0)
is unchanged. cw-1.4.0 adds one required `experiment` block: the condition, platform evidence (quiet-Pi gate,
throttling, PX4 placement, PX4 perf window) and, for load conditions, the MB1 co-runner identity, placement,
lifecycle, correctness and delivered-load accounting. Every threshold and expectation comes from committed files
(mb1_spec.json, the design registries of the manifest's own `matrix_id`, mb1.c, reference.py), never from the manifest
under test. Registries are versioned (`registry.py`): a v1 manifest is validated against the v1 files and a v2 manifest
against the v2 files, and v2 manifests are additionally bound to their design hash, stage, seed, block and scheduled run
order so a stale or foreign manifest cannot be mistaken for a slot of the current design.
"""
import hashlib
import math
import re
from pathlib import Path

from common_pil.membw import metrics as mbm
from common_pil.membw import reference, registry, schedule
from common_pil import targets

HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parents[1]  # plan 41.11: target-specific sources resolve from the repository root (targets.source)
CONTRACT = "cw-1.4.0"
CONTRACTS = ("cw-1.4.0", "cw-1.5.0")  # which one applies is fixed by the design version (registry.CONTRACTS)
THROTTLE_NOW_MASK = 0xF
CONDITIONS = registry.all_conditions()
ROLES = ("pilot", "primary", "secondary", "diagnostic")


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def spec():
    return reference.load_spec()


def spec_sha256():
    return _sha(HERE / "mb1_spec.json")


def load_matrix(matrix_id=registry.CURRENT):
    return registry.matrix(matrix_id)


def placements(matrix_id=registry.CURRENT):
    return registry.placements(matrix_id)


def placements_sha256(matrix_id=registry.CURRENT):
    return registry.placements_sha256(matrix_id)


def condition_table(matrix_id=registry.CURRENT):
    return registry.condition_table(matrix_id)


def manipulation_gates(matrix_id, condition):
    """Spec gates with the design version's per-condition overrides (v2 only) applied on top."""
    g = copy_gates(spec()["gates"])
    if matrix_id != "mb-1":
        for k, v in load_matrix(matrix_id).get("manipulation_gate_overrides", {}).get(condition, {}).items():
            if k == "rationale":
                continue
            if isinstance(v, dict):
                g[k] = {**g[k], **v}
            else:
                g[k] = v
    return g


def copy_gates(g):
    return {k: (dict(v) if isinstance(v, dict) else v) for k, v in g.items()}


def parse_cpu_list(text):
    out = set()
    for part in str(text).split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            lo, hi = part.split("-", 1)
            out.update(range(int(lo), int(hi) + 1))
        else:
            out.add(int(part))
    return out


def parse_throttled(text):
    try:
        return int(str(text), 16)
    except (TypeError, ValueError):
        return None


def parse_temp_c(text):
    try:
        return float(str(text).split("'")[0])
    except (TypeError, ValueError):
        return None


def frozen_identity():
    from common_pil.membw import pi_membw
    return {"source_sha256": _sha(HERE / "mb1.c"), "compiler_flags": " ".join(pi_membw.BUILD_FLAGS),
            "reference_impl_sha256": _sha(HERE / "reference.py")}


_PERF_LINE = re.compile(r"^(?P<name>.+?): (?P<events>\d+) events, (?:(?P<elapsed>\d+)us elapsed, )?(?P<avg>[\d.]+)us avg, "
                        r"min (?P<min>\d+)us max (?P<max>\d+)us (?P<rms>[\d.]+)us rms")


def parse_perf(text):
    """PX4 `perf` output -> {counter name: {events, avg_us, min_us, max_us, rms_us}} for timing counters.

    Counter names are free-form (e.g. "ekf2: EKF update", "mc_rate_control: cycle", "control latency", "sensors").
    Counts without timing (e.g. "ekf2: IMU message missed: 0 events") are ignored.
    """
    out = {}
    for ln in text.splitlines():
        m = _PERF_LINE.match(ln.strip())
        if m:
            out[m["name"]] = {"events": int(m["events"]), "avg_us": float(m["avg"]), "min_us": int(m["min"]),
                              "max_us": int(m["max"]), "rms_us": float(m["rms"])}
    return out


_MAVLINK_TRANSPORT = re.compile(r"transport protocol:\s*(?P<proto>\w+)\s*\((?P<local>\d+),\s*remote port:\s*(?P<remote>\d+)\)")
_MAVLINK_RX = re.compile(r"sysid:\s*(?P<sysid>\d+),\s*compid:\s*(?P<compid>\d+),\s*Total:\s*(?P<total>\d+)\s*\(lost:\s*(?P<lost>\d+)\)")


def parse_mavlink_evidence(commands):
    """Single-instance MAVLink evidence from the target's own command record (`target/commands.json`, cw-1.5.0).

    The frozen sequence tracker cannot see which MAVLink channel or instance a datagram came from, so the run has to prove
    from the target that only one instance (one channel, no forwarding) can be transmitting to the host. Uses the last
    plain `mavlink status`, which the run supervisor takes at the end of the run (after the perf dump); the first one, right after `mavlink start`, is not parsed.
    """
    calls = [c for c in commands if c.get("module") == "mavlink"]
    starts = [c for c in calls if c.get("args") and c["args"][0] == "start"]
    reads = [c for c in calls if c.get("args") == ["status"]]
    out = {"mavlink_start_commands": len(starts), "status_reads": len(reads), "instances_reported": 0, "channels": [],
           "forwarding": None, "transport": None, "local_port": None, "remote_port": None, "partner_ip": None,
           "received_streams": []}
    if not reads:
        return out
    text = reads[-1].get("combined_output") or ""
    out["instances_reported"] = len(re.findall(r"^instance #\d+:", text, re.M))
    out["channels"] = [int(x) for x in re.findall(r"mavlink chan: #(\d+)", text)]
    fwd = re.search(r"Forwarding:\s*(\w+)", text)
    out["forwarding"] = fwd.group(1) if fwd else None
    tr = _MAVLINK_TRANSPORT.search(text)
    if tr:
        out.update(transport=tr["proto"], local_port=int(tr["local"]), remote_port=int(tr["remote"]))
    ip = re.search(r"partner IP:\s*([\d.]+)", text)
    out["partner_ip"] = ip.group(1) if ip else None
    out["received_streams"] = [{"sysid": int(x["sysid"]), "compid": int(x["compid"]), "total": int(x["total"]), "lost": int(x["lost"])}
                               for x in _MAVLINK_RX.finditer(text)]
    return out


def mavlink_blockers(mavlink, expected):
    """Why the run cannot prove a single transmitting MAVLink instance to the host endpoint (empty list = proven)."""
    if not isinstance(mavlink, dict):
        return ["target MAVLink single-instance evidence is missing"]
    b = []
    if mavlink.get("mavlink_start_commands") != 1:
        b.append(f"expected exactly one `mavlink start`, recorded {mavlink.get('mavlink_start_commands')}")
    if mavlink.get("instances_reported") != 1 or mavlink.get("channels") != [0]:
        b.append(f"`mavlink status` did not report exactly one instance on channel 0 ({mavlink.get('instances_reported')} instance(s), channels {mavlink.get('channels')})")
    if mavlink.get("forwarding") != "Off":
        b.append(f"MAVLink forwarding is {mavlink.get('forwarding')!r}, not Off")
    for key in ("transport", "local_port", "remote_port", "partner_ip"):
        if mavlink.get(key) != expected[key]:
            b.append(f"MAVLink {key} {mavlink.get(key)!r} differs from the declared host endpoint {expected[key]!r}")
    return b


APP_MODES = ("vid", "img")       # TASK-041 realistic companion workloads (design mb-5)
PC_DESIGNS = ("mb-4", "mb-5")  # designs whose pilot carries the supervised PC3 positive control
CLOCK_DESIGNS = ("mb-5", "mb-6", "mb-7", "mb-8", "mb-9", "mb-9b", "mb-10", "mb-11", "mb-8i", "mb-10i", "mb-11i")  # designs run under a fixed CPU clock (TASK-041 Experiments 3 and 3b)


def build_experiment_block(*, condition, role, block, run_order, target_result, pi_result, log, artifacts,
                           quiet_gate, perf_text, verify=True, matrix_id=registry.CURRENT, stage=None, commands=None,
                           reg_log=None, app_log_path=None, pmu_log_path=None, events_path=None, rt_wd_log_path=None,
                           l2obs_dir=None):
    """Assemble the manifest experiment block from persisted evidence only.

    target_result is the supervisor's result.json (platform evidence for every condition, C0 included);
    pi_result is the co-runner's own result record (None for C0).
    """
    mode, threads, placement_id = condition_table(matrix_id)[condition]
    sp = spec()
    plc = placements(matrix_id)[placement_id]
    tr = target_result
    hb, ha = tr.get("health_before") or {}, tr.get("health_after") or {}
    platform = {
        "placement_id": placement_id, "registry_sha256": placements_sha256(matrix_id),
        "px4_cpus_expected": plc["px4_cpus"], "px4_threads_observed": tr.get("px4_scheduling_with_co_runner"),
        "quiet_gate": quiet_gate,
        "throttled_before": hb.get("throttled"), "throttled_after": ha.get("throttled"),
        "temp_c_before": parse_temp_c(hb.get("temp_c")), "temp_c_after": parse_temp_c(ha.get("temp_c")),
        "governor": hb.get("governor"), "cpu_freq_khz_before": hb.get("cpu_freq_khz"), "cpu_freq_khz_after": ha.get("cpu_freq_khz"),
        "cpu_freq_khz_samples_during": tr.get("freq_samples_khz", []),
        "cpu_busy_fraction_per_cpu": tr.get("cpu_busy_fraction_per_cpu"),
        "loadavg_before": hb.get("loadavg"),
        "kernel": hb.get("kernel"), "libc": hb.get("libc"), "uptime_s_before": hb.get("uptime_s"),
        "psi_cpu_before": hb.get("psi_cpu"), "psi_cpu_after": ha.get("psi_cpu"),
        "psi_memory_before": hb.get("psi_memory"), "psi_memory_after": ha.get("psi_memory"),
        "mem_available_kb_before": hb.get("mem_available_kb"), "mem_available_kb_after": ha.get("mem_available_kb"),
        "perf_window": {"reset_offset_s": tr.get("perf_reset_offset_s"), "dump_offset_s": tr.get("perf_dump_offset_s"),
                        "counters": parse_perf(perf_text)},
    }
    if matrix_id in PC_DESIGNS:
        platform["positive_control"] = tr.get("positive_control")
    if matrix_id in CLOCK_DESIGNS:
        from common_pil.memreg import pmu_metrics
        pmu = tr.get("px4_pmu") or {}
        platform["px4_pmu"] = pmu_metrics.summary(pmu_log_path, pmu.get("start_offset_s"), pmu.get("source_sha256"),
                                                  pmu.get("returncode"))
        platform["px4_pmu"]["argv"] = [str(x) for x in pmu.get("argv") or []]
        platform["px4_pmu"]["binary_sha256"] = pmu.get("binary_sha256")
        platform["px4_pmu"]["run_dir"] = pmu.get("run_dir")
        platform["clock"] = {"governor_before": hb.get("governor"), "governor_after": ha.get("governor"),
                             "expected": load_matrix(matrix_id)["clock_policy"]}
    if matrix_id in registry.HOST_TIMING_DESIGNS:  # mb-7: the host plant's own send timing (replayable from events.jsonl)
        from common_pil.membw import host_timing as hostt
        if events_path is None:
            raise ValueError(f"design {matrix_id} needs the run's events.jsonl for the host-timing record")
        win = sp["analysis_window"]
        platform["host_timing"] = hostt.host_timing(events_path, win["warmup_s"], win["measure_s"])
    from common_pil import hostclock
    if matrix_id in hostclock.HOSTCLOCK_DESIGNS:  # TASK-043 plan 49.12: host clock rate vs PX4's clock, from the events
        if events_path is None:
            raise ValueError(f"design {matrix_id} needs the run's events.jsonl for the host-clock record")
        platform["host_clock"] = hostclock.host_clock_record(events_path)
        platform["go_alignment"] = hostclock.go_alignment(tr)  # review r2: the host window vs the Pi's GO
    if matrix_id in registry.RT_DESIGNS:  # TASK-043 mb-10: scheduling arm, safety watchdog, environment and network
        from common_pil.rt import rt_evidence
        if rt_wd_log_path is None or events_path is None:
            raise ValueError(f"design {matrix_id} needs the run's watchdog log and events.jsonl for the RT record")
        win = sp["analysis_window"]
        platform["rt"] = rt_evidence.rt_block(tr, rt_wd_log_path, events_path, win["warmup_s"], win["measure_s"])
    if matrix_id in registry.ENV_IDENTITY_DESIGNS:  # plan 41.64 (mb-11i): environment identity before and after
        from common_pil.rt import rt_evidence
        platform["env_identity"] = rt_evidence.env_block(tr)
    if matrix_id in registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: the observer and telemetry, recomputed from raw logs
        from common_pil.memguard import evidence as mge
        if l2obs_dir is None:
            raise ValueError(f"design {matrix_id} needs the run's l2obs directory for the observer record")
        win = sp["analysis_window"]
        go = (tr.get("l2_observer") or {}).get("go_monotonic_s")  # the co-runner's GO (C0: the supervisor's own GO)
        platform["l2_observer"] = mge.observer_block(tr, l2obs_dir, go,
                                                     load_matrix(matrix_id)["clock_policy"]["expected_cpu_freq_khz"] * 1000,
                                                     win["warmup_s"], win["measure_s"])
        platform["l2_observer"]["co_runner_go_monotonic_s"] = (pi_result or {}).get("go_monotonic_s")
    if registry.contract_for(matrix_id) == "cw-1.5.0":
        if commands is None:
            raise ValueError("cw-1.5.0 design needs the target command record to prove a single MAVLink instance")
        platform["mavlink"] = parse_mavlink_evidence(commands)
    co = None
    if mode in APP_MODES:
        co = app_block(mode, pi_result, app_log_path, artifacts)
        budget = registry.regulator_budget(matrix_id, condition)
        if budget is not None:
            co["regulator"] = regulator_block(pi_result.get("regulator") or {}, reg_log, budget,
                                              (pi_result or {}).get("go_monotonic_s"), pi_result)
        if registry.cpu_quota(matrix_id, condition) is not None:
            co["cpu_quota"] = quota_block((pi_result or {}).get("cpu_quota") or {})
    elif mode == "burst":  # TASK-043 mb-9: mb1b, every number recomputable from mb_events.jsonl (burst_metrics)
        co = burst_block(log, pi_result, artifacts, sp, plc, matrix_id, stage, block, verify)
        budget = registry.regulator_budget(matrix_id, condition)
        if budget is not None:
            co["regulator"] = regulator_block(pi_result.get("regulator") or {}, reg_log, budget,
                                              pi_result.get("go_monotonic_s"), pi_result)
        if registry.cpu_quota(matrix_id, condition) is not None:
            co["cpu_quota"] = quota_block(pi_result.get("cpu_quota") or {})
    elif mode is not None:
        build = pi_result["build"]
        co = {
            "id": sp["mb_id"], "spec_version": sp["spec_version"], "spec_sha256": spec_sha256(),
            "source_sha256": build["source_sha256"], "binary_sha256": build["binary_sha256"],
            "compiler": build["compiler"], "compiler_flags": " ".join(build["flags"]),
            "mode": mode, "threads": log.header["threads"],
            "placement": {"co_runner_cpus_expected": plc["co_runner_cpus"], "co_runner_nice_expected": plc["co_runner_nice"],
                          "co_runner_observed": {k: log.header.get(k) for k in ("affinity", "policy", "nice", "online_cpus")}},
            "lifecycle": {"selftest_pass": bool(pi_result.get("selftest_pass")), "clean_exit": bool(pi_result.get("clean_exit")),
                          "returncode": pi_result.get("returncode"), "teardown_error": pi_result.get("teardown_error")},
            "correctness": mbm.verify_checksums(log, sp) if verify else {"threads_checked": 0, "mismatches": 0, "reference_impl_sha256": "0" * 64},
            "metrics": mbm.extract_metrics(log, sp),
            "log_sha256": log.sha256, "source_artifacts": artifacts,
        }
        budget = registry.regulator_budget(matrix_id, condition)
        if budget is not None:
            co["regulator"] = regulator_block(pi_result.get("regulator") or {}, reg_log, budget,
                                              pi_result.get("go_monotonic_s"), pi_result)
        if registry.cpu_quota(matrix_id, condition) is not None:
            co["cpu_quota"] = quota_block(pi_result.get("cpu_quota") or {})
    if co is not None and registry.memguard_budget(matrix_id, condition) is not None:  # TASK-043 mb-11
        from common_pil.memguard import evidence as mge
        co["memguard"] = mge.memguard_block(pi_result)
    exp = {"kind": "mb1", "matrix_id": matrix_id, "condition": condition, "role": role,
           "block": block, "run_order": run_order, "platform": platform, "co_runner": co}
    if matrix_id != "mb-1":  # v2 manifests are bound to the exact design files and schedule they were run under
        st = load_matrix(matrix_id)["stages"][stage]
        exp.update(matrix_sha256=registry.matrix_sha256(matrix_id), stage=stage, schedule_seed=st["seed"])
    return exp


BURST_FLAGS_NOTE = "mb1b is built with MB1's frozen flags (pi_membw.BUILD_FLAGS)"


def burst_duration_s(sp):
    """mb1b's own duration in a PX4 run: the frozen window end + 60 s (pi_runtime: duration_s + 60), so it is still running
    when it is stopped after the window (plan 36.3, 37.1)."""
    win = sp["analysis_window"]
    return int(win["warmup_s"] + win["measure_s"]) + 60


def burst_block(log, pi_result, artifacts, sp, plc, matrix_id, stage, block, verify=True):
    """TASK-043 mb-9: manifest record of the burst co-runner (kind "burst"), recomputed from the raw mb1b log."""
    from common_pil.membw import burst_metrics as bm
    build = pi_result["build"]
    seed = bm.block_seed(stage, block, matrix_id)
    win = sp["analysis_window"]
    return {
        "kind": "burst", "id": "MB1B", "spec_version": pi_result.get("spec_version"),
        "source_sha256": build["source_sha256"], "binary_sha256": build["binary_sha256"],
        "compiler": build["compiler"], "compiler_flags": " ".join(build["flags"]),
        "mode": "burst", "threads": log.header["threads"], "seed_expected": seed,
        "placement": {"co_runner_cpus_expected": plc["co_runner_cpus"], "co_runner_nice_expected": plc["co_runner_nice"],
                      "co_runner_observed": {k: log.header.get(k) for k in ("affinity", "policy", "nice", "online_cpus")}},
        "lifecycle": {"selftest_pass": bool(pi_result.get("selftest_pass")), "clean_exit": bool(pi_result.get("clean_exit")),
                      "returncode": pi_result.get("returncode"), "teardown_error": pi_result.get("teardown_error")},
        "correctness": bm.verify_checksums(log) if verify else {"threads_checked": 0, "mismatches": 0,
                                                                 "reference_impl_sha256": "0" * 64},
        "header_errors": bm.header_errors(log, seed, burst_duration_s(sp), log.header["threads"], plc),
        "metrics": bm.extract_metrics(log, win),
        "log_sha256": log.sha256, "source_artifacts": artifacts,
    }


def burst_blockers(exp):
    """TASK-043 mb-9 gates of the burst co-runner (plan 17.9, 26, 37.8): identity and build, self-test, lifecycle,
    checksums against reference_burst, header arguments (block seed, duration, stream share, cycle range), geometry,
    placement, zero major faults, cycle identity, work in every second, coverage, and CPU demand >= 0.95 for BURST."""
    from common_pil.membw import burst_metrics as bm
    from common_pil.membw import pi_membw
    co, mid, cond = exp["co_runner"], exp["matrix_id"], exp["condition"]
    mode, threads, _pid = condition_table(mid)[cond]
    b = []
    life = co["lifecycle"]
    if not life["selftest_pass"]:
        b.append("mb1b self-test did not match reference_burst")
    if not life["clean_exit"] or life.get("teardown_error") or life.get("returncode") != 0:
        b.append("co-runner lifecycle was not proven clean (exit status, teardown)")
    if co["correctness"]["mismatches"] or co["correctness"]["threads_checked"] != co["threads"]:
        b.append("mb1b final checksums differ from reference_burst (or were not all checked)")
    if co["correctness"]["reference_impl_sha256"] != _sha(HERE / "reference_burst.py"):
        b.append("independent reference differs from the committed reference_burst.py")
    if co["source_sha256"] != _sha(HERE / "mb1_burst.c"):
        b.append("co-runner source differs from the committed mb1_burst.c")
    if co["compiler_flags"] != " ".join(pi_membw.BUILD_FLAGS):
        b.append("co-runner build flags differ from the frozen flags")
    if (co["mode"], co["threads"]) != (mode, threads):
        b.append("co-runner mode/threads differ from the condition definition")
    if co["seed_expected"] != bm.block_seed(exp["stage"], exp["block"], exp["matrix_id"]):
        b.append("recorded block seed differs from the design rule")
    b.extend(co["header_errors"])
    m = co["metrics"]
    win = spec()["analysis_window"]
    if m["metrics_version"] != bm.METRICS_VERSION or (m["window"]["warmup_s"], m["window"]["measure_s"]) != (
            win["warmup_s"], win["measure_s"]):
        b.append("burst metrics version or analysis window differs from the frozen spec")
    b.extend(bm.metric_errors(m, registry.regulator_budget(mid, cond) is None and registry.cpu_quota(mid, cond) is None
                              and registry.memguard_budget(mid, cond) is None))
    plc = co["placement"]
    reg = placements(mid)[condition_table(mid)[cond][2]]
    if (plc["co_runner_cpus_expected"], plc["co_runner_nice_expected"]) != (reg["co_runner_cpus"], reg["co_runner_nice"]):
        b.append("manifest co-runner placement expectations differ from mb_placements.json")
    budget = registry.regulator_budget(mid, cond)
    if budget is not None:  # plan 40.11: the burst design's regulator runs from the design's own Pi stage
        from common_pil import pi_primary_runtime as ppr
        b.extend("regulator: " + x for x in regulator_blockers(co.get("regulator") or {}, budget, ppr.mb_stage_for(mid)))
    b.extend(memguard_co_blockers(exp))
    quota = registry.cpu_quota(mid, cond)
    if quota is not None:  # mb1b's quota is attached at start(), before GO, as MB1's: the MB1 ("bw") attach rule applies
        b.extend("cpu quota: " + x for x in quota_blockers(co.get("cpu_quota") or {}, quota,
                                                            quota_helper_sha256(mid), "bw"))
    return b


def memguard_co_blockers(exp):
    """TASK-043 mb-11: the MemGuard gates of a MemGuard condition (common_pil/memguard/evidence.py)."""
    budget = registry.memguard_budget(exp["matrix_id"], exp["condition"])
    if budget is None:
        return []
    from common_pil.memguard import evidence as mge
    gates = load_matrix(exp["matrix_id"])["memguard"]["gates"]
    return ["memguard: " + x for x in mge.memguard_blockers(exp["co_runner"].get("memguard"), budget, gates,
                                                             exp["platform"].get("l2_observer"))]


def regulator_block(pi_reg, reg_log, budget, go_monotonic_s=None, target=None):
    """Manifest regulator record: identity and lifecycle from the Pi record, all metrics recomputed from the raw log."""
    from common_pil.memreg import metrics as rgm
    rspec = regulator_spec()
    out = {"budget_expected": budget, "budget_used": pi_reg.get("budget"), "spec_version": rspec["spec_version"],
           "spec_sha256": regulator_spec_sha256(), "build": pi_reg.get("build"), "selftest_pass": pi_reg.get("selftest_pass"),
           "perf_event_paranoid": pi_reg.get("perf_event_paranoid"), "policy_verified": pi_reg.get("policy_verified"),
           "argv": [str(x) for x in pi_reg.get("argv") or []],
           "co_runner_pid": (target or {}).get("co_runner_pid"), "co_runner_pgid": (target or {}).get("co_runner_pgid"),
           "policy_observed": pi_reg.get("policy_observed"), "rt_priority_observed": pi_reg.get("rt_priority_observed"),
           "go_offset_s": pi_reg.get("go_offset_s"), "rt_offset_s": pi_reg.get("rt_offset_s"),
           "cpu_time_s": pi_reg.get("cpu_time_s"), "cpu_time_wall_s": pi_reg.get("cpu_time_wall_s"),
           "clean_exit": pi_reg.get("clean_exit"), "returncode": pi_reg.get("returncode"),
           "teardown_error": pi_reg.get("teardown_error"), "log_sha256_recorded": pi_reg.get("log_sha256"),
           "log_sha256": None, "metrics": None}
    if reg_log is not None:
        win = spec()["analysis_window"]
        out["log_sha256"] = reg_log.sha256
        out["log_header"] = reg_log.header
        # Period 0 starts at memreg's own t0 (its log header), aligned to the supervisor's GO on the same CLOCK_MONOTONIC
        # (review r2, finding 20); the launch time is not used.
        t0 = reg_log.header.get("t0_monotonic_ns")
        out["first_period_offset_s"] = (t0 / 1e9 - go_monotonic_s) if (t0 is not None and go_monotonic_s is not None) else None
        out["metrics"] = rgm.window_metrics(reg_log, out["first_period_offset_s"] if out["first_period_offset_s"] is not None
                                            else 0.0, win["warmup_s"], win["measure_s"])
        if rspec.get("stop_delivery"):  # TASK-043 plan 41.23: board regulator only (the Pi spec declares none)
            out["stop_delivery"] = rgm.stop_delivery_metrics(
                reg_log, out["first_period_offset_s"] if out["first_period_offset_s"] is not None else 0.0,
                win["warmup_s"], win["measure_s"], rspec["stop_delivery"]["overrun_factor"])
    return out


QUOTA_METRICS_VERSION = "quota-metrics-1.1.0"
QUOTA_WINDOW_END_S = 300.0      # the frozen 20-300 s window must lie inside the time the quota was attached
QUOTA_ATTACH_MAX_OFFSET_S = 5.0  # VID is attached right after the encoder starts at GO (well before the 20 s warm-up)
QUOTA_ATTACH_MIN_OFFSET_S_VID = -0.05  # clock-call ordering only: VID cannot be attached before its encoder exists
QUOTA_STAT_KEYS = ("usage_usec", "nr_periods", "nr_throttled", "throttled_usec")


def quota_helper_sha256(matrix_id):
    return load_matrix(matrix_id).get("quota_helper", {}).get("sha256")


def quota_block(q):
    """The CPU-quota record of a mb-6 quota condition, from the co-runner's own Pi record (cgroup task041q)."""
    a, z = q.get("cpu_stat_after_attach") or {}, q.get("cpu_stat_before_remove") or {}
    d = {k: z[k] - a[k] for k in QUOTA_STAT_KEYS if k in a and k in z}
    span = None
    if q.get("stop_offset_s") is not None and q.get("attach_offset_s") is not None:
        span = q["stop_offset_s"] - max(q["attach_offset_s"], 0.0)
    return {"metrics_version": QUOTA_METRICS_VERSION,
            **{k: q.get(k) for k in ("quota_us", "period_us", "helper_present", "helper_sha256", "stale_group_before",
                                     "set_returncode", "cpu_max_readback", "cpu_max_before_remove", "co_runner_pid",
                                     "co_runner_pgid", "pids_attached", "add_returncodes", "members_after_attach",
                                     "members_before_remove", "pgid_pids_at_stop", "attach_offset_s", "stop_offset_s",
                                     "attached", "removed", "remove_returncode", "teardown_error",
                                     "cpu_stat_after_attach", "cpu_stat_before_remove")},
            "delta": d,
            "throttled_period_fraction": (d["nr_throttled"] / d["nr_periods"])
            if d.get("nr_periods") and "nr_throttled" in d else None,
            "cores_used_mean": (d["usage_usec"] / 1e6 / span) if ("usage_usec" in d and span) else None,
            "cores_allowed": (q["quota_us"] / q["period_us"]) if q.get("quota_us") and q.get("period_us") else None}


def quota_blockers(q, want, helper_sha256=None, mode=None):
    """A quota run is valid only if the declared cpu.max was set through the frozen helper, read back and still in force
    at the end; the co-runner's whole process group was a member from attach to stop; the attach time is proven (before
    GO for MB1, at most 5 s after GO for VID); the group was really throttled; measured CPU use did not exceed the quota;
    the quota covered the frozen window; and the group was removed without a teardown error. Missing evidence fails."""
    b = []
    if q.get("metrics_version") != QUOTA_METRICS_VERSION:
        b.append("quota record metrics_version unsupported")
    if (q.get("quota_us"), q.get("period_us")) != (want["quota_us"], want["period_us"]):
        b.append("cpu.max quota/period differ from the condition definition")
    line = f"{want['quota_us']} {want['period_us']}"
    if q.get("cpu_max_readback") != line or q.get("cpu_max_before_remove") != line:
        b.append("cpu.max read-back differs from the declared quota (after attach or at stop)")
    if not q.get("attached") or q.get("stale_group_before") is not False or not q.get("helper_present"):
        b.append("quota group was not attached cleanly (helper, stale group or attach verification)")
    if helper_sha256 is not None and q.get("helper_sha256") != helper_sha256:
        b.append("the installed task041-cg helper differs from the frozen helper")
    pid, pgid = q.get("co_runner_pid"), q.get("co_runner_pgid")
    pids = set(q.get("pids_attached") or [])
    if pid is None or pid != pgid:
        b.append("co-runner pid and process group differ (the leader must own its group)")
    if not pids or pid not in pids or len(q.get("add_returncodes") or []) != len(pids) \
            or any(rc != 0 for rc in q.get("add_returncodes") or []):
        b.append("the co-runner's process group was not moved into the quota group")
    at_stop = q.get("pgid_pids_at_stop")
    if not pids <= set(q.get("members_after_attach") or []) or pid not in set(q.get("members_before_remove") or []) \
            or at_stop is None or not set(at_stop) <= set(q.get("members_before_remove") or []):
        b.append("quota group membership was not verified at attach and for the whole process group at stop")
    if not q.get("removed") or q.get("remove_returncode") != 0 or q.get("teardown_error"):
        b.append("quota group was not removed cleanly after the run")
    off = q.get("attach_offset_s")
    if off is None:
        b.append("quota attach time is unproven")
    elif mode == "bw" and off > 0.0:
        b.append("MB1 quota was not attached before GO")
    elif mode == "vid" and not QUOTA_ATTACH_MIN_OFFSET_S_VID <= off <= QUOTA_ATTACH_MAX_OFFSET_S:
        b.append("VID quota attach is outside -0.05..5 s after GO")
    elif mode not in ("bw", "vid"):
        b.append("quota attach policy is undefined for this workload")
    if q.get("stop_offset_s") is None or q["stop_offset_s"] < QUOTA_WINDOW_END_S:
        b.append("quota did not cover the whole analysis window")
    d = q.get("delta") or {}
    if set(d) != set(QUOTA_STAT_KEYS) or any(v < 0 for v in d.values()):
        b.append("cgroup cpu.stat counters missing or not monotonic")
    elif d["nr_throttled"] <= 0 or d["nr_periods"] <= 0:
        b.append("the quota group was never throttled (the quota did not bind)")
    if q.get("cores_used_mean") is None or q.get("cores_allowed") is None or q["cores_used_mean"] > 1.05 * q["cores_allowed"]:
        b.append("measured CPU use exceeds the declared quota (enforcement not shown)")
    return b


def apps_spec():
    import json
    return json.loads((HERE.parent / "memreg" / "apps_spec.json").read_text())


def apps_spec_sha256():
    return _sha(HERE.parent / "memreg" / "apps_spec.json")


def app_block(mode, pi_result, log_path, artifacts):
    """Manifest record of a realistic workload: identity and lifecycle from the Pi record, metrics from the raw log."""
    from common_pil.memreg import app_metrics
    asp = apps_spec()
    win = spec()["analysis_window"]
    pi_result = pi_result or {}
    metrics = None
    if log_path is not None and Path(log_path).is_file():
        metrics = app_metrics.metrics(mode, log_path, asp["workloads"][mode]["nominal_fps"], int(win["warmup_s"]),
                                      int(win["measure_s"]))
    return {"kind": "app", "id": mode.upper(), "mode": mode, "threads": 2, "spec_version": asp["spec_version"],
            "spec_sha256": apps_spec_sha256(), "identity": pi_result.get("identity"), "argv": pi_result.get("argv"),
            "placement_observed": pi_result.get("placement_observed"), "samples_sha256_recorded": pi_result.get("samples_sha256"),
            "stage_dir": pi_result.get("stage_dir"), "run_dir": pi_result.get("run_dir"),
            "lifecycle": {"clean_exit": bool(pi_result.get("clean_exit")), "returncode": pi_result.get("returncode"),
                          "teardown_error": pi_result.get("teardown_error"),
                          "stopped_by_supervisor": pi_result.get("stopped_by_supervisor")},
            "log_sha256_recorded": pi_result.get("log_sha256"), "metrics": metrics, "source_artifacts": artifacts}


def app_argv_errors(co, placement, duration_s):
    """The exact frozen invocation with canonical paths (review r1 finding 5, r2 finding 19): the placement prefix, the
    frozen tool, the script at its exact staged path, every frozen option, and output paths exactly inside this run's
    own co_runner directory, which must itself have the pipeline's run-directory form."""
    import re
    asp = apps_spec()
    argv = co.get("argv") or []
    root = asp["tools_root"].rstrip("/")
    run_dir = co.get("run_dir") or ""
    if co.get("stage_dir") != asp["stage_dir"]:
        return [f"{co['id']} ran from stage {co.get('stage_dir')!r}, not the frozen {asp['stage_dir']!r}"]
    if not re.fullmatch(re.escape(asp["run_root"]) + r"/primary-\d+-r\d+-\d+/co_runner", run_dir):
        return [f"{co['id']} run directory {run_dir!r} is not a pipeline run directory"]
    prefix = (["nice", "-n", str(placement["co_runner_nice"])] if placement["co_runner_nice"] else []) + \
        ["taskset", "-c", placement["co_runner_cpus"]]
    if co["mode"] == "vid":
        tail = list(asp["workloads"]["vid"]["argv_tail"])
        i = tail.index("-c:v")
        want = [*prefix, f"{root}/{asp['tools']['ffmpeg']['path']}", *tail[:i], "-t", str(duration_s), *tail[i:-3],
                "-progress", f"{run_dir}/vid_progress.txt", *tail[-3:]]
    else:
        w = asp["workloads"]["img"]
        want = [*prefix, f"{root}/{asp['tools']['python_venv']['path']}", f"{asp['stage_dir']}/{w['script']}",
                "--duration-s", str(duration_s), "--out", f"{run_dir}/img_events.jsonl", "--workers", str(w["workers"]),
                "--fps", str(w["nominal_fps"])]
    return [] if argv == want else [f"{co['id']} invocation differs from the frozen one: {argv}"]


def app_placement_errors(co, placement):
    tasks = co.get("placement_observed") or []
    if not tasks:
        return [f"{co['id']} placement was not observed"]
    want = parse_cpu_list(placement["co_runner_cpus"])
    bad = [t for t in tasks if parse_cpu_list(t["cpus_allowed"]) != want or t["policy"] != 0
           or t["nice"] != placement["co_runner_nice"]]
    return [f"{len(bad)} of {len(tasks)} {co['id']} threads run outside the declared placement"] if bad else []


def app_blockers(co, regulated, placement=None, duration_s=None):
    b = []
    if placement is not None:
        b.extend(app_argv_errors(co, placement, duration_s))
        b.extend(app_placement_errors(co, placement))
    if co.get("spec_sha256") != apps_spec_sha256():
        b.append("apps spec hash differs from the committed apps_spec.json")
    if not (co.get("identity") or {}).get("matches_spec"):
        b.append(f"{co.get('id')} tool identity was not verified against apps_spec.json")
    life = co["lifecycle"]
    if not life["clean_exit"] or life.get("teardown_error"):
        b.append(f"{co.get('id')} lifecycle was not proven clean")
    m = co.get("metrics")
    if not m:
        b.append(f"{co.get('id')} throughput log missing")
        return b
    if m["log_sha256"] != co.get("log_sha256_recorded"):
        b.append(f"{co.get('id')} log hash differs from the Pi record")
    if co.get("mode") == "vid" and (m.get("samples_sha256") is None or m["samples_sha256"] != co.get("samples_sha256_recorded")):
        b.append("VID supervisor progress samples missing or their hash differs from the Pi record")
    if co.get("mode") == "img":
        w = apps_spec()["workloads"]["img"]
        if any(x.get("check_frames") != w["check_frames"] or x.get("check_sha256") != w["check_sha256"] for x in m["workers"]):
            b.append("IMG output check differs from the frozen deterministic checksum (wrong computation or input)")
    if not m["window"]["covered"]:
        b.append(f"{co.get('id')} was not active over the whole analysis window")
    if not regulated and (m["fps_fraction"] is None or m["fps_fraction"] < apps_spec()["gates"]["min_fps_fraction_unregulated"]):
        b.append(f"unregulated {co.get('id')} did not keep up with its nominal rate (fraction {m['fps_fraction']})")
    return b


def _is_pipeline_run_dir(path):
    import re
    return bool(re.fullmatch(re.escape(apps_spec()["run_root"]) + r"/primary-\d+-r\d+-\d+", path or ""))


def regulator_config_errors(reg, budget, stage_dir=None):
    """The exact regulator configuration (review r3, finding 13): its log header (version, CPUs, event, period, budget,
    target pid) and its complete command line, with the binary bound to the frozen build of memreg.c."""
    rs = regulator_spec()
    h = reg.get("log_header") or {}
    argv = reg.get("argv") or []
    errs = []
    want_h = {"version": rs["memreg_version"], "cpus": [int(x) for x in rs["cpus"].split(",")], "event": int(rs["event"], 16),
              "period_us": rs["period_us"], "budget": budget}
    bad = {k: h.get(k) for k, v in want_h.items() if h.get(k) != v}
    if bad:
        errs.append(f"regulator log header differs from the frozen configuration: {bad}")
    out = argv[argv.index("--out") + 1] if "--out" in argv and argv.index("--out") + 1 < len(argv) else ""
    run_dir = out.rsplit("/co_runner/memreg_log.csv", 1)[0] if out.endswith("/co_runner/memreg_log.csv") else ""
    stage = stage_dir or apps_spec()["stage_dir"]  # plan 40.11: mb-9 stages memreg in its own Pi stage directory
    want = ["taskset", "-c", rs["cpus"], f"{stage}/memreg", "--pid", str(h.get("pid")), "--cpus", rs["cpus"],
            "--budget", str(budget), "--event", rs["event"], "--period-us", str(rs["period_us"]),
            "--duration-s", str(rs["expected_duration_s"]), "--out", f"{run_dir}/co_runner/memreg_log.csv"]
    if not _is_pipeline_run_dir(run_dir) or argv != want:
        errs.append(f"regulator invocation differs from the frozen one: {argv}")
    pid = reg.get("co_runner_pid")  # the co-runner wrapper's own record, independent of memreg (review r4, finding 6)
    if pid is None or reg.get("co_runner_pgid") != pid or h.get("pid") != pid:
        errs.append(f"regulator target (header pid {h.get('pid')}) is not the co-runner's group leader "
                    f"(pid {pid}, pgid {reg.get('co_runner_pgid')})")
    if (reg.get("build") or {}).get("binary_sha256") != rs["binaries"]["memreg_sha256"]:
        errs.append("regulator binary differs from the frozen build of memreg.c")
    return errs


def regulator_spec():
    import json
    return json.loads((REPO_ROOT / targets.source("common_pil/memreg/memreg_spec.json")).read_text())


def regulator_spec_sha256():
    return _sha(REPO_ROOT / targets.source("common_pil/memreg/memreg_spec.json"))


def regulator_blockers(reg, budget, stage_dir=None):
    rs = regulator_spec()
    g = rs["gates"]
    b = []
    if reg.get("budget_expected") != budget or reg.get("budget_used") != budget:
        b.append("regulator budget differs from the condition definition")
    if reg.get("spec_sha256") != regulator_spec_sha256():
        b.append("regulator spec hash differs from the committed memreg_spec.json")
    build = reg.get("build") or {}
    if build.get("source_sha256") != _sha(REPO_ROOT / targets.source("common_pil/memreg/memreg.c")) or build.get("flags") != rs["build_flags"]:
        b.append("regulator source or build flags differ from the committed memreg.c / spec")
    if not reg.get("selftest_pass"):
        b.append("regulator self-test did not pass")
    if reg.get("perf_event_paranoid") is None or reg["perf_event_paranoid"] > g["perf_event_paranoid_max"]:
        b.append("perf_event_paranoid was not opened for the regulator")
    if not reg.get("policy_verified") or reg.get("rt_priority_observed") != rs["rt_priority"]:
        b.append("regulator real-time policy was not verified")
    if not reg.get("clean_exit") or reg.get("returncode") != 0 or reg.get("teardown_error"):
        b.append("regulator lifecycle was not proven clean")
    if reg.get("log_sha256") is None or reg.get("log_sha256") != reg.get("log_sha256_recorded"):
        b.append("regulator log missing or its hash differs from the Pi record")
    b.extend(regulator_config_errors(reg, budget, stage_dir))
    m = reg.get("metrics")
    if not m:
        b.append("regulator metrics were not recomputed from the log")
        return b
    if rs.get("stop_delivery"):  # TASK-043 plan 41.23: board regulator only
        from common_pil.memreg import metrics as rgm
        b.extend(rgm.stop_delivery_errors(reg.get("stop_delivery"), rs["stop_delivery"]))
    off = reg.get("first_period_offset_s")
    if off is None or not 0.0 <= off <= g["first_period_offset_s_max"]:
        b.append(f"regulator's first period started {off} s after GO (allowed 0-{g['first_period_offset_s_max']} s)")
    if m.get("counter_control_failed"):
        b.append("regulator recorded a failed counter control (or the log predates the check)")
    arm = m.get("arming") or {}
    if arm.get("violations") is None or arm["violations"] > g["arming_violation_fraction_max"] * max(1, arm["cpu_periods_checked"]):
        b.append(f"regulating counters were not armed at the budget in {arm.get('violations')} of {arm.get('cpu_periods_checked')} over-budget CPU periods")
    if m.get("budget") != budget:
        b.append(f"regulator log was recorded at budget {m.get('budget')}, not the condition's {budget}")
    if m["vanished"]:
        b.append("regulator lost its target process during the run")
    if not m["window"]["covered"]:
        b.append("regulator log does not cover the 20-300 s window")
    if m["lateness_us"]["p99_9"] is None or m["lateness_us"]["p99_9"] > g["lateness_p99_9_us_max"]:
        b.append(f"regulator period lateness p99.9 {m['lateness_us']['p99_9']} us exceeds {g['lateness_p99_9_us_max']} us")
    if m["true_events_per_cpu_period"]["mean"] is None or \
            m["true_events_per_cpu_period"]["mean"] > g["true_events_per_cpu_period_mean_max_factor"] * budget:
        b.append("true L2 refills per core per period exceed the regulation tolerance")
    return b


def clock_blockers(plat, matrix_id):
    cp = load_matrix(matrix_id)["clock_policy"]
    c = plat.get("clock") or {}
    b = []
    if c.get("governor_before") != cp["governor"] or c.get("governor_after") != cp["governor"]:
        b.append(f"CPU governor was not {cp['governor']} before and after the run")
    samples = [plat.get("cpu_freq_khz_before")] + list(plat.get("cpu_freq_khz_samples_during") or []) + [plat.get("cpu_freq_khz_after")]
    if not plat.get("cpu_freq_khz_samples_during") or any(not s or any(f != cp["expected_cpu_freq_khz"] for f in s) for s in samples):
        b.append(f"a CPU frequency sample differs from the fixed {cp['expected_cpu_freq_khz']} kHz (or none was taken)")
    return b


def pmu_probe_blockers(plat):
    """mb-5: the core-wide PMU probe on PX4's cores is mandatory in every condition (review r1, finding 3), so every
    condition carries the same instrumentation and its log is bound and replayable."""
    p = plat.get("px4_pmu") or {}
    b = []
    if not p.get("present"):
        return ["PX4-core PMU probe log missing"]
    if p.get("source_sha256") != _sha(REPO_ROOT / targets.source("common_pil/memreg/pmuprobe.c")):
        b.append("PMU probe source differs from the committed pmuprobe.c")
    if p.get("probe_returncode") not in (0, -15):
        b.append(f"PMU probe ended with {p.get('probe_returncode')} (expected 0, or -15 when the supervisor stops it)")
    if not p.get("covered"):
        b.append("PMU probe did not cover the 20-300 s window on exactly PX4's cores 0 and 1")
    rs = regulator_spec()
    run_dir = p.get("run_dir") or ""
    want = ["taskset", "-c", "2,3", f"{run_dir}/pmuprobe", "0,1", "1000", str(rs["pmuprobe_intervals"])]
    if not _is_pipeline_run_dir(run_dir) or (p.get("argv") or []) != want:  # exact invocation (review r3, finding 17)
        b.append(f"PMU probe invocation differs from the frozen one: {p.get('argv')}")
    if p.get("binary_sha256") != rs["binaries"]["pmuprobe_sha256"]:
        b.append("PMU probe binary differs from the frozen build of pmuprobe.c")
    return b


def platform_blockers(exp):
    b = []
    plat = exp["platform"]
    mid = exp["matrix_id"]
    if mid in CLOCK_DESIGNS:
        b.extend(clock_blockers(plat, mid))
        b.extend(pmu_probe_blockers(plat))
        tmax = load_matrix(mid)["run_hygiene"]["pi_pre_run_temp_max_c"]
        if plat.get("temp_c_before") is None or plat["temp_c_before"] > tmax:  # review r1, finding 11
            b.append(f"Pi temperature before the run {plat.get('temp_c_before')} C exceeds {tmax} C")
    if mid in registry.RT_DESIGNS:  # TASK-043 mb-10: arm verified per thread, watchdog, environment and network gates
        from common_pil.rt import rt_evidence
        b.extend(rt_evidence.rt_blockers(plat.get("rt") or {}, load_matrix(mid), exp["condition"]))
    if mid in registry.ENV_IDENTITY_DESIGNS:  # plan 41.64 (mb-11i): environment identity against env_frozen (STOP)
        from common_pil.rt import rt_evidence
        b.extend(rt_evidence.env_blockers(plat.get("env_identity"), load_matrix(mid)))
    if mid in registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: observer, telemetry (thermal/clock every second)
        from common_pil.memguard import evidence as mge
        b.extend("l2 observer: " + x for x in mge.observer_blockers(
            plat.get("l2_observer"), registry.memguard_budget(mid, exp["condition"]) is not None,
            load_matrix(mid)["memguard"]["observer_gates"], exp.get("co_runner") is not None))
    if mid in registry.HOST_TIMING_DESIGNS:  # mb-7 amendment: a descheduled host invalidates the run in any condition
        from common_pil.membw import host_timing as hostt
        b.extend(hostt.host_timing_blockers(plat.get("host_timing"), load_matrix(mid)["host_timing_gate"]))
    from common_pil import hostclock
    if mid in hostclock.HOSTCLOCK_DESIGNS:  # plan 49.12: a wrong host clock rate invalidates the run (retryable)
        b.extend("host clock: " + x for x in hostclock.host_clock_blockers(plat.get("host_clock")))
        b.extend("host clock: " + x for x in hostclock.go_alignment_blockers(plat.get("go_alignment")))
    if mid in PC_DESIGNS:
        from common_pil.positive_control import verify_record
        pc = plat.get("positive_control")
        if exp["condition"] == "PC3":
            if not verify_record(pc):
                b.append("PC3 supervised PX4 pause record missing, mistimed, or incomplete")
        elif pc is not None:
            b.append("positive-control pulses are forbidden outside PC3")
    want_pid = condition_table(mid)[exp["condition"]][2]
    plc = placements(mid)[want_pid]
    if plat["placement_id"] != want_pid or plat["px4_cpus_expected"] != plc["px4_cpus"] \
            or plat["registry_sha256"] != placements_sha256(mid):
        b.append("platform placement differs from the registry for this condition")
    q = plat["quiet_gate"]
    if not q or not q.get("quiet"):
        b.append("quiet-Pi gate did not pass before the run")
    before, after = parse_throttled(plat.get("throttled_before")), parse_throttled(plat.get("throttled_after"))
    if before is None or after is None:
        b.append("Pi throttle state unavailable before or after the run")
    elif (after & ~before) or (after & THROTTLE_NOW_MASK) or (before & THROTTLE_NOW_MASK):
        b.append(f"Pi throttling/under-voltage flags changed or active (before {before:#x}, after {after:#x})")
    sched = plat["px4_threads_observed"]
    px4_want = parse_cpu_list(plc["px4_cpus"]) if plc["px4_cpus"] else None
    if not sched or not sched.get("groups"):
        b.append("PX4 thread placement was not observed")
    elif any(parse_cpu_list(g["cpus_allowed"]) != (px4_want if px4_want is not None else parse_cpu_list(g["cpus_allowed"]))
             for g in sched["groups"]):
        b.append("PX4 threads are not confined as the declared placement requires")
    elif px4_want is None and any(len(parse_cpu_list(g["cpus_allowed"])) < 4 for g in sched["groups"]):
        b.append("PX4 threads are unexpectedly restricted in the unpinned placement")
    if registry.contract_for(mid) == "cw-1.5.0":
        b.extend(mavlink_blockers(plat.get("mavlink"), load_matrix(mid)["sequence_integrity"]["expected_endpoint"]))
    pw = plat["perf_window"]
    if pw["reset_offset_s"] is None or pw["dump_offset_s"] is None or not pw["counters"]:
        b.append("PX4 perf window was not captured")
    return b


def co_runner_blockers(exp):
    co = exp["co_runner"]
    if co.get("kind") == "burst":  # TASK-043 mb-9
        return burst_blockers(exp)
    b = []
    if co.get("kind") == "app":
        budget = registry.regulator_budget(exp["matrix_id"], exp["condition"])
        plc = placements(exp["matrix_id"])[condition_table(exp["matrix_id"])[exp["condition"]][2]]
        dur = int(spec()["analysis_window"]["warmup_s"] + spec()["analysis_window"]["measure_s"]) + 60
        quota = registry.cpu_quota(exp["matrix_id"], exp["condition"])
        b.extend(app_blockers(co, budget is not None or quota is not None, plc, dur))
        if budget is not None:
            b.extend("regulator: " + x for x in regulator_blockers(co.get("regulator") or {}, budget))
        if quota is not None:
            b.extend("cpu quota: " + x for x in quota_blockers(co.get("cpu_quota") or {}, quota, quota_helper_sha256(exp["matrix_id"]), co.get("mode")))
        if co.get("mode") != condition_table(exp["matrix_id"])[exp["condition"]][0]:
            b.append("realistic workload differs from the condition definition")
        return b
    sp = spec()
    ident = frozen_identity()
    mid = exp["matrix_id"]
    mode, threads, _pid = condition_table(mid)[exp["condition"]]
    life = co["lifecycle"]
    if not life["selftest_pass"]:
        b.append("MB1 self-test did not match the reference-derived golden values")
    if not life["clean_exit"] or life.get("teardown_error") or life.get("returncode") != 0:
        b.append("co-runner lifecycle was not proven clean (exit status, teardown)")
    if co["correctness"]["mismatches"] or co["correctness"]["threads_checked"] != co["threads"]:
        b.append("MB1 final array checksums differ from the independent reference (or were not all checked)")
    if co["correctness"]["reference_impl_sha256"] != ident["reference_impl_sha256"]:
        b.append("independent reference differs from the committed reference.py")
    if co["source_sha256"] != ident["source_sha256"]:
        b.append("co-runner source differs from the committed mb1.c")
    if co["compiler_flags"] != ident["compiler_flags"]:
        b.append("co-runner build flags differ from the frozen flags")
    if co["spec_sha256"] != spec_sha256():
        b.append("co-runner spec hash differs from the frozen mb1_spec.json")
    if (co["mode"], co["threads"]) != (mode, threads):
        b.append("co-runner mode/threads differ from the condition definition")
    m = co["metrics"]
    win = sp["analysis_window"]
    if (m["window"]["warmup_s"], m["window"]["measure_s"]) != (win["warmup_s"], win["measure_s"]):
        b.append("co-runner analysis window differs from the frozen spec")
    if not m["window"]["covered"] or m["window"]["log_end_s"] < win["warmup_s"] + win["measure_s"]:
        b.append("co-runner was not active over the whole analysis window")
    g = manipulation_gates(mid, exp["condition"])
    if m["cpu_demand"]["min_fraction"] < g["cpu_demand_min_fraction_per_thread"]:
        b.append(f"a co-runner thread got only {m['cpu_demand']['min_fraction']:.3f} of a core (< {g['cpu_demand_min_fraction_per_thread']}): CPU-demand matching failed")
    if mode == "bw" and m["stream_bandwidth_GBps"]["aggregate_mean"] < g["bw_min_aggregate_GBps"][str(threads)]:
        b.append("delivered stream bandwidth below the calibrated minimum for this thread count")
    if mode == "cpu" and m["stream_bandwidth_GBps"]["aggregate_mean"] < g["cpu_control_min_aggregate_GBps"][str(threads)]:
        b.append("compute control delivered less work than its calibrated minimum")
    fp = m["footprint"]
    if fp["total_bytes"] > g["footprint_max_total_bytes"] or fp["minor_faults_during_run"] > g["minor_faults_max"] \
            or fp["major_faults_during_run"] != 0:
        b.append("co-runner memory use or page faults outside the bounded-resource gate")
    plc = co["placement"]
    reg = placements(mid)[condition_table(mid)[exp["condition"]][2]]
    if (plc["co_runner_cpus_expected"], plc["co_runner_nice_expected"]) != (reg["co_runner_cpus"], reg["co_runner_nice"]):
        b.append("manifest co-runner placement expectations differ from mb_placements.json")
    obs = plc["co_runner_observed"]
    online = obs.get("online_cpus")
    want = parse_cpu_list(reg["co_runner_cpus"]) if reg["co_runner_cpus"] else (set(range(online)) if isinstance(online, int) else None)
    if want is None or set(obs.get("affinity") or []) != want or obs.get("nice") != reg["co_runner_nice"] \
            or obs.get("policy") != reg["co_runner_policy"]:
        b.append("co-runner affinity/nice/policy differs from the declared placement")
    budget = registry.regulator_budget(mid, exp["condition"])
    if budget is not None:
        stage_dir = None
        if mid in registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: memreg runs from the design's own Pi stage (as plan 40.11)
            from common_pil import pi_primary_runtime as ppr
            stage_dir = ppr.mb_stage_for(mid)
        b.extend("regulator: " + x for x in regulator_blockers(co.get("regulator") or {}, budget, stage_dir))
    quota = registry.cpu_quota(mid, exp["condition"])
    if quota is not None:
        b.extend("cpu quota: " + x for x in quota_blockers(co.get("cpu_quota") or {}, quota, quota_helper_sha256(exp["matrix_id"]), co.get("mode")))
    b.extend(memguard_co_blockers(exp))
    return b


def binding_errors(m, exp):
    """v2 manifests must be bound to the design files, stage, seed, block and scheduled run order they claim.

    This is what lets resume and analysis reject stale, foreign or re-labelled runs mechanically. v1 manifests predate
    these fields and are validated only against the v1 registry.
    """
    mid = exp["matrix_id"]
    extra = [k for k in ("matrix_sha256", "stage", "schedule_seed") if k in exp]
    if mid == "mb-1":
        return [f"mb-1 manifest carries v2 binding field {k}" for k in extra]
    errs = []
    if (registry.contract_for(mid) == "cw-1.5.0") != ("mavlink" in exp["platform"]):
        errs.append("platform.mavlink evidence is required for cw-1.5.0 designs and only defined for them")
    st = load_matrix(mid)["stages"].get(exp.get("stage"))
    if st is None:
        return [f"experiment.stage {exp.get('stage')!r} is not a stage of design {mid}"]
    if exp.get("matrix_sha256") != registry.matrix_sha256(mid):
        errs.append("experiment.matrix_sha256 differs from the design file (stale or edited design)")
    if exp.get("schedule_seed") != st["seed"]:
        errs.append("experiment.schedule_seed differs from the stage seed")
    if exp["role"] != st["role"]:
        errs.append(f"experiment.role {exp['role']!r} differs from the stage role {st['role']!r}")
    if exp["condition"] not in st["conditions"]:
        errs.append(f"condition {exp['condition']} is not part of stage {exp['stage']}")
    elif not 1 <= exp["block"] <= st["fixed_blocks"]:
        errs.append(f"block {exp['block']} is outside 1..{st['fixed_blocks']} of stage {exp['stage']}")
    else:
        method = load_matrix(mid).get("schedule_method", "shuffle")
        scheduled = schedule.block_order(st["seed"], exp["block"], st["conditions"], method).index(exp["condition"]) + 1
        if exp["run_order"] != scheduled:
            errs.append(f"run_order {exp['run_order']} differs from the scheduled position {scheduled}")
    if m["repetition"] != {"index": exp["block"], "of": st["fixed_blocks"]}:
        errs.append("repetition does not equal (block, fixed_blocks of the stage)")
    return errs


def experiment_errors(m):
    errs = []
    exp = m.get("experiment")
    if m["contract_version"] not in CONTRACTS:
        return errs
    if exp is None or exp.get("kind") != "mb1":
        return [f"{m['contract_version']} requires an experiment block of kind mb1"]
    mid, cond = exp["matrix_id"], exp["condition"]
    try:
        table = condition_table(mid)
    except registry.UnknownDesign:
        return [f"experiment.matrix_id {mid!r} is not a known design version"]
    if registry.contract_for(mid) != m["contract_version"]:
        return [f"design {mid} is validated under {registry.contract_for(mid)}, not {m['contract_version']} (a run cannot be relabelled across design versions)"]
    if cond not in table:
        return [f"condition {cond} is not defined in design {mid}"]
    errs.extend(binding_errors(m, exp))
    mode, threads, _ = table[cond]
    if exp["co_runner"] is not None and (exp["co_runner"].get("kind") == "burst") != (mode == "burst"):
        errs.append(f"condition {cond}: the co-runner block kind does not match the condition's mode")
    if (exp["co_runner"] is None) != (mode is None):
        errs.append(f"condition {cond} must not carry a co-runner" if mode is None else f"condition {cond} requires a co-runner block")
    want_platform = targets.load(registry.target(mid))["platform_id"]  # pi4 designs: raspberry_pi4_linux, as before
    if m["platform"]["id"] != want_platform:
        errs.append(f"design {mid} runs on {want_platform} only, not {m['platform']['id']}")
    co = exp["co_runner"]
    if co is not None and (registry.regulator_budget(mid, cond) is None) == ("regulator" in co):
        errs.append(f"condition {cond} " + ("must not carry" if registry.regulator_budget(mid, cond) is None else "requires")
                    + " a regulator block")
    if co is not None and (registry.cpu_quota(mid, cond) is None) == ("cpu_quota" in co):
        errs.append(f"condition {cond} " + ("must not carry" if registry.cpu_quota(mid, cond) is None else "requires")
                    + " a cpu_quota block")
    if co is not None and (registry.memguard_budget(mid, cond) is None) == ("memguard" in co):
        errs.append(f"condition {cond} " + ("must not carry" if registry.memguard_budget(mid, cond) is None else "requires")
                    + " a memguard block")
    if (mid in registry.MEMGUARD_DESIGNS) != ("l2_observer" in exp["platform"]):
        errs.append("platform.l2_observer is required for, and only for, MemGuard designs (mb-11)")
    if (mid in registry.ENV_IDENTITY_DESIGNS) != ("env_identity" in exp["platform"]):
        errs.append("platform.env_identity is required for, and only for, env-identity designs (mb-11i)")
    if (mid in registry.RT_DESIGNS) != ("rt" in exp["platform"]):
        errs.append("an RT record is required for, and only for, design mb-10 runs")
    if (mid in CLOCK_DESIGNS) != ("clock" in exp["platform"]):
        errs.append("platform.clock evidence is required for fixed-clock designs and only defined for them")
    if (mid in registry.HOST_TIMING_DESIGNS) != ("host_timing" in exp["platform"]):
        errs.append("platform.host_timing is required for host-timing designs and only defined for them")
    from common_pil import hostclock
    if (mid in hostclock.HOSTCLOCK_DESIGNS) != ("host_clock" in exp["platform"]):
        errs.append("platform.host_clock is required for host-clock designs (plan 49.12) and only defined for them")
    if (mid in hostclock.HOSTCLOCK_DESIGNS) != ("go_alignment" in exp["platform"]):
        errs.append("platform.go_alignment is required for host-clock designs (plan 49.12) and only defined for them")
    if mid in hostclock.HOSTCLOCK_DESIGNS:  # plan 49.14 review r2: the bracket samples file is bound by its hash
        errs.extend(hostclock.bracket_binding_errors(m))
    if co is not None and co.get("kind") != "app":
        acc = co["metrics"]["stream_bandwidth_GBps"]
        if len(acc["per_thread"]) != co["threads"] or len(co["metrics"]["cpu_demand"]["per_thread_fraction"]) != co["threads"]:
            errs.append("per-thread arrays differ from the thread count")
        if not math.isclose(acc["aggregate_mean"], sum(acc["per_thread"]), rel_tol=1e-9, abs_tol=1e-12):
            errs.append("aggregate bandwidth differs from the sum of per-thread values")
        cd = co["metrics"]["cpu_demand"]
        if not math.isclose(cd["total_cores"], sum(cd["per_thread_fraction"]), rel_tol=1e-9, abs_tol=1e-12) \
                or cd["min_fraction"] != min(cd["per_thread_fraction"]):
            errs.append("cpu_demand aggregates differ from per-thread values")
        w = co["metrics"]["window"]
        if w["covered"] != (w["log_end_s"] >= w["warmup_s"] + w["measure_s"]):
            errs.append("co-runner window.covered contradicts log_end_s")
        if co.get("kind") == "burst":
            from common_pil.membw import burst_metrics as bm
            if mid not in registry.BURST_DESIGNS or co["metrics"]["metrics_version"] != bm.METRICS_VERSION:
                errs.append("burst co-runner block outside a burst design or with an unsupported metrics_version")
        elif co["metrics"]["metrics_version"] != mbm.MB_METRICS_VERSION:
            errs.append("co-runner metrics_version unsupported")
    return errs


def eligibility_blockers_for_experiment(m):
    exp = m.get("experiment")
    if m["contract_version"] not in CONTRACTS or exp is None or exp.get("kind") != "mb1":
        return []
    try:
        table = condition_table(exp["matrix_id"])
    except registry.UnknownDesign:
        return ["design version unknown"]
    if registry.contract_for(exp["matrix_id"]) != m["contract_version"]:
        return ["contract does not match the design version"]
    if exp["condition"] not in table:
        return ["condition not defined in this design version"]
    out = ["platform: " + x for x in platform_blockers(exp)]
    out += ["binding: " + x for x in binding_errors(m, exp)]
    if exp["co_runner"] is not None:
        out += ["co-runner: " + x for x in co_runner_blockers(exp)]
    return out
