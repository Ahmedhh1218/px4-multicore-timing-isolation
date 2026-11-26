"""Per-attempt evidence of the `rq4-mx-1` experiment: mechanical validity gates, STOP detection and the hash-linked
`attempt_result.json`, all as pure functions of the files in one attempt directory.

Attempt directory layout (written by `stage.py`, the same shape as a TASK-035 stage directory plus two additions):

    stage_summary.json  preflight_report_input.json  pi_evidence_raw.json  pi_mavlink_streams.txt
    live/               armed_live output (events.jsonl.gz, run_summary.json, manifest.json, ...)
    pi_run/             the Pi runner's px4.log, commands.json, result.json, ULog
    platform/platform_session.json          Pi-side platform evidence (schema rq4-platform-1)
    co_runner/mb_events.jsonl               BW only: the MB1 raw log
    attempt_result.json                     this module's verdict, bound to the SHA-256 of every file above

`verify_attempt` recomputes the whole result from the raw files and refuses any difference, so a status cannot be
edited without the raw evidence disagreeing. Every file in the attempt directory (except `attempt_result.json`) is
hashed into the result.
"""
import copy
import json
import math
import time
from pathlib import Path

from common_pil import armed_pi_stage as aps
from common_pil import armed_spec, armed_stage0
from common_pil.armed_events import load_armed_log
from common_pil.armed_manifest import verify_against_log
from common_pil.armed_metrics import extract_armed_metrics
from common_pil.armed_matrix import design
from common_pil.membw import metrics as mbm
from common_pil.membw import pi_membw

PLATFORM_SCHEMA = "rq4-platform-1"
PX4_CPUS = {0, 1}
CO_RUNNER_CPUS = {2, 3}


def _json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def parse_cpu_list(text):
    out = set()
    for part in str(text).split(","):
        part = part.strip()
        if "-" in part:
            a, b = part.split("-", 1)
            out |= set(range(int(a), int(b) + 1))
        elif part:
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


# ------------------------------------------------------------------------------------------------ platform gates
def platform_findings(ps, condition, hygiene, co_runner_duration_s=240):
    """(stop_reasons, blockers) from the Pi-side platform session. Throttling, a reset or a surviving process are
    STOP conditions (design stop_rules); everything else is a per-run validity blocker. A matrix attempt must have run
    the frozen co-runner duration cap (design co_runner.duration_cap_s, 240 s); only the A2 L3 soak passes its own."""
    stop, block = [], []
    if not isinstance(ps, dict) or ps.get("schema") != PLATFORM_SCHEMA:
        return ["platform session evidence is missing or has the wrong schema"], []
    if ps.get("condition") != condition:
        block.append(f"platform session is for condition {ps.get('condition')!r}, not {condition!r}")
    if ps.get("co_runner_duration_s", 240) != co_runner_duration_s:
        block.append(f"platform session ran the co-runner duration cap {ps.get('co_runner_duration_s')!r}, "
                     f"not {co_runner_duration_s!r}")
    q = ps.get("quiet_gate") or {}
    if not q.get("quiet"):
        block.append("quiet-Pi gate did not pass before the run")
    before, after = ps.get("before") or {}, ps.get("after") or {}
    temp = parse_temp_c(before.get("temp_c"))
    if temp is None or temp > hygiene["pi_pre_run_temp_max_c"]:
        block.append(f"Pi pre-run temperature unavailable or above {hygiene['pi_pre_run_temp_max_c']} C ({temp})")
    tb, ta = parse_throttled(before.get("throttled")), parse_throttled(after.get("throttled"))
    mask = hygiene["throttle_now_mask"]
    if ta is None or ps.get("after_error"):
        stop.append("the Pi's post-run state (throttle flags, uptime) is unreadable: a throttle or reset cannot be excluded")
    elif tb is None:
        block.append("Pi throttle state unavailable before the run")
    elif (ta & ~tb) or (ta & mask) or (tb & mask):
        stop.append(f"Pi throttling or under-voltage flags active or new (before {tb:#x}, after {ta:#x})")
    if before.get("uptime_s") is None or after.get("uptime_s") is None:
        stop.append("the Pi uptime before or after the run is unreadable: a reset cannot be excluded")
    elif after["uptime_s"] < before["uptime_s"]:
        stop.append("Pi uptime decreased during the run (reset)")
    if any(not before.get(k) for k in ("kernel", "libc", "governor")):
        block.append("kernel, libc or governor was not recorded")
    left = ps.get("left") or {}
    if left.get("px4") or left.get("mb1"):
        stop.append(f"a process survived on the Pi after the run: {left}")
    groups = ((ps.get("px4") or {}).get("threads") or {}).get("groups") or []
    if not groups:
        block.append("PX4 thread placement was not observed")
    elif any(parse_cpu_list(g["cpus_allowed"]) != PX4_CPUS for g in groups):
        block.append("PX4 threads are not confined to CPUs 0-1")
    co = ps.get("co_runner")
    if condition == "C0" and co is not None:
        block.append("a C0 run must not have a co-runner")
    if condition == "BW" and not co:
        block.append("a BW run has no co-runner record")
    return stop, block


# ------------------------------------------------------------------------------------------------ co-runner gates
def activity_span_host(log, run_mode):
    """(lo, hi) on the host monotonic clock over which the co-runner must be active and healthy: the armed span of an
    armed run, or GO-to-scenario-end of a dry run (which never arms)."""
    from common_pil.armed_metrics import armed_window
    ev = log.events
    end = next((e for e in reversed(ev) if e["kind"] == "scenario_end"), None)
    if end is None:
        return None
    if run_mode == "armed":
        t_arm, t_dis = armed_window(ev)
        if t_arm is None:
            return None
        return t_arm, (t_dis if t_dis is not None else end["t_monotonic"])
    return None, end["t_monotonic"]


def co_runner_findings(attempt_dir, ps, summary, log, spec, run_mode):
    """Blockers for a BW attempt, replayed from the raw MB1 log (not from the Pi's own summary)."""
    b = []
    co = (ps or {}).get("co_runner") or {}
    if not co:
        return ["no co-runner record"]
    cfg = spec["co_runner"]
    mspec = json.loads((design.REPO / "common_pil/membw/mb1_spec.json").read_text())
    gates = mspec["gates"]
    if not co.get("selftest_pass"):
        b.append("MB1 self-test did not match the reference-derived golden values")
    if not co.get("clean_exit") or co.get("teardown_error") or co.get("returncode") != 0:
        b.append("co-runner lifecycle was not proven clean (exit status, teardown)")
    want_src = design.sha256_file(design.REPO / "common_pil/membw/mb1.c")
    if (co.get("build") or {}).get("source_sha256") != want_src:
        b.append("co-runner source differs from the committed mb1.c")
    if (co.get("build") or {}).get("flags") != pi_membw.BUILD_FLAGS:
        b.append("co-runner build flags differ from the frozen flags")
    bw = spec["conditions"]["BW"]
    if (co.get("mode"), co.get("threads")) != (bw["mode"], bw["threads"]):
        b.append("co-runner mode/threads differ from the condition definition (Pi self-report)")
    if co.get("placement") != spec["conditions"]["BW"]["placement"]:
        b.append("co-runner placement id differs from the condition definition")
    log_path = Path(attempt_dir) / "co_runner" / "mb_events.jsonl"
    try:
        mb = mbm.load_log(log_path)
    except (OSError, mbm.MbLogError) as exc:
        return b + [f"raw co-runner log unusable: {exc}"]
    if mb.sha256 != co.get("log_sha256"):
        b.append("raw co-runner log SHA-256 differs from the platform session record")
    chk = mbm.verify_checksums(mb, mspec)
    if chk["mismatches"] or chk["threads_checked"] != spec["conditions"]["BW"]["threads"]:
        b.append("MB1 final array checksums differ from the independent reference (or were not all checked)")
    hdr = mb.header
    if (hdr.get("mode"), hdr.get("threads")) != (bw["mode"], bw["threads"]):
        return b + ["raw co-runner log mode/threads differ from the condition definition"]
    if set(hdr.get("affinity") or []) != CO_RUNNER_CPUS or hdr.get("nice") != 0:
        b.append("co-runner affinity/nice differs from the declared placement (CPUs 2-3, nice 0)")
    span = activity_span_host(log, run_mode)
    go_sent, go_ack = summary.get("go_sent_host_monotonic"), summary.get("go_acked_host_monotonic")
    if span is None or go_sent is None or go_ack is None:
        return b + ["cannot align the co-runner window: missing scenario span or GO timestamps"]
    lo_host, hi_host = span
    if lo_host is not None and lo_host - go_ack < cfg["go_must_precede_arm_by_s"]:
        b.append("the co-runner GO was acknowledged less than 5 s before arming")
    min_window = cfg["min_window_s"][run_mode]
    # The co-runner's T0 is its GO receipt plus START_DELAY_NS, and the GO receipt lies between the host's send and
    # acknowledgement timestamps. Bin b covers host [T0 + b, T0 + b + 1), so a bin lies inside the span for certain
    # only if b >= span_start - (go_sent + delay) and b + 1 <= span_end - (go_ack + delay): both bounds are
    # conservative, and bins straddling the edges are excluded.
    delay = mspec["params"]["START_DELAY_NS"] / 1e9
    margin = cfg["armed_span_margin_s"]
    lo_rel = math.ceil((lo_host if lo_host is not None else go_ack + cfg["dry_run_settle_s"]) - go_sent - delay) + margin
    hi_rel = math.floor(hi_host - go_ack - delay) - margin
    if hi_rel - lo_rel < min_window:
        return b + [f"the co-runner window is too short to assess ({hi_rel - lo_rel} s, need {min_window})"]
    wspec = copy.deepcopy(mspec)
    wspec["analysis_window"] = {"warmup_s": lo_rel, "measure_s": hi_rel - lo_rel}
    m = mbm.extract_metrics(mb, wspec)
    if not m["window"]["covered"]:
        b.append("co-runner was not active over the whole armed span")
    if m["cpu_demand"]["min_fraction"] < gates["cpu_demand_min_fraction_per_thread"]:
        b.append(f"a co-runner thread got only {m['cpu_demand']['min_fraction']:.3f} of a core")
    if m["stream_bandwidth_GBps"]["aggregate_mean"] < gates["bw_min_aggregate_GBps"][str(bw["threads"])]:
        b.append("delivered stream bandwidth below the calibrated minimum for this thread count")
    fp = m["footprint"]
    if fp["total_bytes"] > gates["footprint_max_total_bytes"] or fp["minor_faults_during_run"] > gates["minor_faults_max"] \
            or fp["major_faults_during_run"] != 0:
        b.append("co-runner memory use or page faults outside the bounded-resource gate")
    return b


# ------------------------------------------------------------------------------------------------ classification
def _abort_code(log):
    for e in log.events:
        if e["kind"] == "abort":
            return e.get("code")
    return None


def _preflight_replay_findings(d, run_mode):
    """STOP reasons from re-deriving the containment verdict from the Pi's raw answers (never from the recorded verdict)."""
    raw = _json(d / "pi_evidence_raw.json")
    rec = _json(d / "preflight_report_input.json")
    if not isinstance(raw, dict) or not isinstance(rec, dict):
        return ["the raw preflight answers or the recorded preflight report are missing: containment cannot be replayed"]
    try:
        rep = aps.evaluate_for(run_mode, aps.rebuild_evidence(raw))
    except Exception as e:  # noqa: BLE001
        return [f"the preflight could not be replayed from the raw answers: {type(e).__name__}: {e}"]
    if json.loads(json.dumps(rep, sort_keys=True)) != json.loads(json.dumps(rec, sort_keys=True)):
        return ["the recorded preflight report differs from a replay of the raw answers"]
    if not rep["passed"]:
        return ["the containment preflight replayed to FAILED"]
    return []


def classify(attempt_dir, spec, stage, row=None, attempt_n=None, digest=None):
    """(status, blockers, stop_reasons, detail) for one attempt directory. Pure function of its files.

    A STOP is never downgraded: anything that leaves an armed flight of unknown outcome, an unconfirmed teardown, a
    surviving process, a throttle or reset, a control-outcome abort or an unclassified condition is STOPPED, whether or
    not the attempt counts as measured."""
    d = Path(attempt_dir)
    cfg = design.stage_cfg(spec, stage)
    run_mode = cfg["run_mode"]
    summary = _json(d / "stage_summary.json")
    if not isinstance(summary, dict):
        return "STOPPED", [], ["stage_summary.json is missing or unreadable"], {}
    if row is not None:
        want = {"stage": stage, "slot": row["slot"], "condition": row["condition"], "attempt": attempt_n}
        if digest is not None:
            want["spec_sha256"] = digest
        bad = {k: [summary.get(k), v] for k, v in want.items() if summary.get(k) != v}
        if bad:
            return "STOPPED", [], [f"the attempt's files do not belong to this slot ([found, expected]: {bad})"], {}
    condition = row["condition"] if row is not None else summary.get("condition")
    measured = "armed_live_exit_code" in summary
    started = "armed_live_started_host_monotonic" in summary
    runner_started = bool(summary.get("runner_started"))
    stop, block, detail = [], [], {}
    metrics = None
    pr = summary.get("pi_result") or {}
    rs = _json(d / "live" / "run_summary.json") or {}
    rs = rs if isinstance(rs, dict) else {}

    if summary.get("armed_live_exit_code") == 3 or rs.get("armed_at_end"):
        stop.append("the vehicle may still be armed at the end of the run")
    if runner_started or pr:
        if not pr:
            stop.append("the Pi runner started but reported no RESULT")
        elif not (pr.get("clean_exit") and pr.get("final_disarmed")) or pr.get("px4_running_after", False) \
                or pr.get("teardown_error"):
            stop.append("PX4 teardown was not confirmed clean and Disarmed")
    if (summary.get("gates") or {}).get("containment_preflight_passed") is False:
        stop.append("the orchestrator recorded a failed containment preflight")
    if runner_started or pr or measured or started:
        stop += _preflight_replay_findings(d, run_mode)
    blocked = rs.get("guard_blocked") or []
    if run_mode == "armed" and blocked:
        stop.append(f"the arm guard refused frames: {blocked}")
    if run_mode == "dry-run" and any("arm frame withheld" not in b for b in blocked):
        stop.append(f"the arm guard refused something other than the withheld arm frame: {blocked}")
    if started and not measured:
        stop.append("armed_live was started but left no exit code (timeout, crash or interrupt): outcome unknown")

    ps = _json(d / "platform" / "platform_session.json")
    if ps is not None or runner_started or pr or measured or started:
        pstop, pblock = platform_findings(ps, condition, spec["run_hygiene"], spec["co_runner"]["duration_cap_s"])
        stop += pstop
        block += pblock
        if isinstance(ps, dict):
            if ps.get("teardown_error"):
                stop.append(f"the platform session reports a teardown error: {ps['teardown_error']}")
            if ps.get("error") and measured:
                block.append(f"the platform session ended in error during the run: {ps['error']}")

    log = None
    if measured:
        if not rs.get("log") or not (d / "live" / str(rs.get("log"))).is_file():
            stop.append("armed_live ran but left no usable run_summary/log: the run's outcome is unknown")
        else:
            try:
                log = load_armed_log(str(d / "live" / rs["log"]))
            except Exception as e:  # noqa: BLE001
                stop.append(f"armed_live's raw log is unusable ({type(e).__name__}: {e}): the run's outcome is unknown")
    if log is not None:
        code = _abort_code(log)
        detail["abort_code"] = code
        control = spec["stop_rules"]["control_outcome_abort_codes"]
        harness = spec["stop_rules"]["harness_abort_codes"]
        if run_mode == "armed":
            if code in control:
                stop.append(f"control-outcome abort: {code}")
            elif code in harness:
                block.append(f"harness abort: {code}")
            elif code is not None:
                stop.append(f"abort with an unclassified code: {code}")
            end = next((e for e in reversed(log.events) if e["kind"] == "scenario_end"), None)
            if code is None and (end is None or end.get("outcome") != "completed"):
                stop.append("the scenario did not complete and no abort was recorded")
            try:
                metrics = extract_armed_metrics(log, armed_spec.load_armed_scenario())
                fs = metrics["vehicle"].get("failsafe_activations")
            except Exception as e:  # noqa: BLE001
                fs = None
                stop.append(f"metrics could not be recomputed from the raw log: {type(e).__name__}: {e}")
            if fs:
                stop.append(f"failsafe activated {fs} time(s) during the run")
            tgt = [st for st in pr.get("states") or [] if not st.get("failsafe_no", True)
                   or st.get("arm_state_known") is False]
            if tgt:
                stop.append(f"the target itself reported a failsafe or an unknown arm state in {len(tgt)} sample(s)")
        elif code not in (None, "operator_abort") and code in control:
            stop.append(f"control-outcome abort during a dry run: {code}")

    if not measured and not stop:
        return "ABORTED", [summary.get("error") or "the attempt ended before any measured run", *block], [], detail
    if stop:
        return "STOPPED", block, stop, {**detail, "measured": measured}

    # ---- validity of a measured attempt
    try:
        flight = armed_stage0.evaluate_stage1(d) if run_mode == "armed" else armed_stage0.evaluate(d)
        failed = [k for k, v in flight["gates"].items() if not v["passed"]]
        detail["flight_gates_failed"] = failed
        block += [f"flight gate failed: {k}" for k in failed]
    except Exception as e:  # noqa: BLE001
        block.append(f"flight gates could not be evaluated: {type(e).__name__}: {e}")
    if run_mode == "armed":
        tr = (metrics or {}).get("tracking") or {}
        if not tr.get("available") or tr.get("truncated"):
            block.append("the tracking span is unavailable or truncated")
        man = _json(d / "live" / "manifest.json")
        if not man:
            block.append("no manifest")
        else:
            try:
                problems = verify_against_log(man, d / "live" / rs["log"], armed_spec.load_armed_scenario())
            except Exception as e:  # noqa: BLE001
                problems = [f"{type(e).__name__}: {e}"]
            block += [f"manifest replay: {p}" for p in problems]
    if condition == "BW":
        block += co_runner_findings(d, ps, summary, log, spec, run_mode)
    if condition == "C0" and (d / "co_runner").exists():
        block.append("a C0 run has co-runner artifacts")
    return ("INVALID" if block else "ACCEPTED"), block, [], {**detail, "measured": True}


def _artifact_hashes(d):
    d = Path(d)
    return {p.relative_to(d).as_posix(): design.sha256_file(p) for p in sorted(d.rglob("*"))
            if p.is_file() and p.relative_to(d).as_posix() != design.RESULT_NAME}


def build_attempt_result(attempt_dir, spec, spec_digest, stage, row, attempt_n):
    """The hash-linked verdict of one attempt. Everything except `created_unix` is a pure function of the files."""
    status, blockers, stop, detail = classify(attempt_dir, spec, stage, row, attempt_n, spec_digest)
    return {"schema": "rq4-mx-attempt-1", "spec_sha256": spec_digest, "stage": stage, "slot": row["slot"],
            "block": row["block"], "position": row["position"], "condition": row["condition"], "attempt": attempt_n,
            "status": status, "measured": bool(detail.get("measured", status in ("ACCEPTED", "INVALID"))),
            "blockers": blockers, "stop_reasons": stop, "detail": detail,
            "artifacts_sha256": _artifact_hashes(attempt_dir), "created_unix": time.time()}


def write_attempt_result(attempt_dir, spec, spec_digest, stage, row, attempt_n):
    res = build_attempt_result(attempt_dir, spec, spec_digest, stage, row, attempt_n)
    (Path(attempt_dir) / design.RESULT_NAME).write_text(json.dumps(res, indent=1, sort_keys=True) + "\n")
    return res


def verify_attempt(attempt_dir, spec, spec_digest, stage, row, attempt_n):
    """Recompute the result from the raw files and require it to equal the recorded one (ignoring created_unix)."""
    have = _json(Path(attempt_dir) / design.RESULT_NAME)
    if not isinstance(have, dict):
        raise design.Stop(f"{Path(attempt_dir).name}: no readable {design.RESULT_NAME}")
    want = build_attempt_result(attempt_dir, spec, spec_digest, stage, row, attempt_n)
    for r in (have, want):
        r.pop("created_unix", None)
    if json.loads(json.dumps(have)) != json.loads(json.dumps(want)):
        diff = sorted(k for k in set(have) | set(want) if have.get(k) != want.get(k))
        raise design.Stop(f"{Path(attempt_dir).name}: recorded result differs from a replay of its raw files in {diff}")
    return want
