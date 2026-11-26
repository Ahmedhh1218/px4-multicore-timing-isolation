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

HERE = Path(__file__).resolve().parent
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


def build_experiment_block(*, condition, role, block, run_order, target_result, pi_result, log, artifacts,
                           quiet_gate, perf_text, verify=True, matrix_id=registry.CURRENT, stage=None, commands=None):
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
    if matrix_id == "mb-4":
        platform["positive_control"] = tr.get("positive_control")
    if registry.contract_for(matrix_id) == "cw-1.5.0":
        if commands is None:
            raise ValueError("cw-1.5.0 design needs the target command record to prove a single MAVLink instance")
        platform["mavlink"] = parse_mavlink_evidence(commands)
    co = None
    if mode is not None:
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
    exp = {"kind": "mb1", "matrix_id": matrix_id, "condition": condition, "role": role,
           "block": block, "run_order": run_order, "platform": platform, "co_runner": co}
    if matrix_id != "mb-1":  # v2 manifests are bound to the exact design files and schedule they were run under
        st = load_matrix(matrix_id)["stages"][stage]
        exp.update(matrix_sha256=registry.matrix_sha256(matrix_id), stage=stage, schedule_seed=st["seed"])
    return exp


def platform_blockers(exp):
    b = []
    plat = exp["platform"]
    mid = exp["matrix_id"]
    if mid == "mb-4":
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
    b = []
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
        scheduled = schedule.block_order(st["seed"], exp["block"], st["conditions"]).index(exp["condition"]) + 1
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
    if (exp["co_runner"] is None) != (mode is None):
        errs.append(f"condition {cond} must not carry a co-runner" if mode is None else f"condition {cond} requires a co-runner block")
    if m["platform"]["id"] != "raspberry_pi4_linux":
        errs.append("TASK-034 runs on the Raspberry Pi only")
    co = exp["co_runner"]
    if co is not None:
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
        if co["metrics"]["metrics_version"] != mbm.MB_METRICS_VERSION:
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
