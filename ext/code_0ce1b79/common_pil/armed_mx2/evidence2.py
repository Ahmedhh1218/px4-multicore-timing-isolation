"""Per-attempt evidence of TASK-042 (design mx2-1): STOP detection, validity gates, the tracking outcome and the
hash-linked attempt_result.json, as pure functions of the files of one attempt directory (plan §8-§9).

Layout (written by stage2): stage_summary.json, preflight_report_input.json, pi_evidence_raw.json,
pi_mavlink_streams.txt, live/ (live2 output), pi_run/, platform/platform_session.json (schema mx2-platform-1),
co_runner/ (BW, BWRH, BWQ only). Every file is hashed into the result; `verify_attempt` recomputes it.

Statuses: STOPPED (safety: campaign stops), ABORTED (ended before a measured run; does not use the slot budget),
INVALID (measured, a validity gate failed), ACCEPTED. An ACCEPTED attempt carries `outcome.tracking` COMPLETE (with the
TRACK-span 3-D RMSE) or FAILURE (an abort or failsafe during TRACK; plan §6).
"""
import json
import math
import time
from pathlib import Path

from common_pil.armed_events import load_armed_log
from common_pil.armed_manifest import verify_against_log
from common_pil.armed_metrics import actuator_timing, extract_armed_metrics
from common_pil.armed_mx2 import host_timing_armed, live2, stage0_2
from common_pil.armed_matrix import design as rq4design  # pure helpers only (sha256_file)

PLATFORM_SCHEMA = "mx2-platform-1"
RESULT_NAME = "attempt_result.json"
PX4_CPUS, FREQ_KHZ = {0, 1}, 1800000
HYGIENE = {"pi_pre_run_temp_max_c": 45.0, "throttle_now_mask": 0xF}
PAUSE_CONDITIONS = {"P20": 20, "P40": 40, "P80": 80}
CO_RUNNER_CONDITIONS = {"BW": "bw", "BWRH": "reg", "BWQ": "quota"}
HELPER_SHA256 = "51d34b2360511971f32bda40042cffcb39cf6416e6fe47ced83ce211d053e888"


def _finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def _json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def _cpus(text):
    if isinstance(text, (list, tuple)):  # MB1 headers record affinity as a JSON list (M0 finding, 2026-12-04)
        return {int(x) for x in text}
    out = set()
    for part in str(text or "").split(","):
        if "-" in part:
            a, b = part.split("-")
            out.update(range(int(a), int(b) + 1))
        elif part.strip():
            out.add(int(part))
    return out


def _throttled(text):
    try:
        return int(str(text).split("=")[-1], 16)
    except (TypeError, ValueError):
        return None


def platform_findings(ps, condition, schema=PLATFORM_SCHEMA, pause_conditions=PAUSE_CONDITIONS,
                      co_runner_conditions=CO_RUNNER_CONDITIONS):
    """Defaults = Experiment 4 (mx2-2); TASK-043 Experiment 6 passes its own schema and pause-condition table."""
    stop, block = [], []
    if not isinstance(ps, dict) or ps.get("schema") != schema:
        return ["platform session evidence is missing or has the wrong schema"], []
    if ps.get("safety_stop"):
        stop.append(f"SAFETY STOP on the Pi: {ps['safety_stop']}")
    if ps.get("condition") != condition:
        block.append(f"platform session is for {ps.get('condition')!r}, not {condition!r}")
    if not (ps.get("quiet_gate") or {}).get("quiet"):
        block.append("quiet-Pi gate did not pass")
    before, after = ps.get("before") or {}, ps.get("after") or {}
    try:
        temp = float(str(before.get("temp_c")).split("'")[0])
    except ValueError:
        temp = None
    if temp is None or temp > HYGIENE["pi_pre_run_temp_max_c"]:
        block.append(f"pre-run temperature unavailable or above 45 C ({temp})")
    tb, ta = _throttled(before.get("throttled")), _throttled(after.get("throttled"))
    if ta is None or tb is None or ps.get("after_error"):
        stop.append("throttle state before/after unreadable: throttling or a reset cannot be excluded")
    elif (ta & ~tb) or (ta & HYGIENE["throttle_now_mask"]) or (tb & HYGIENE["throttle_now_mask"]):
        stop.append(f"throttle or under-voltage flags active or new ({tb:#x} -> {ta:#x})")
    if before.get("uptime_s") is None or after.get("uptime_s") is None or after["uptime_s"] < before["uptime_s"]:
        stop.append("Pi uptime unreadable or decreased (reset)")
    left = ps.get("left") or {}
    if left.get("px4") or left.get("mb1") or left.get("memreg"):
        stop.append(f"a process survived on the Pi: {left}")
    if ps.get("teardown_error"):
        stop.append(f"platform teardown error: {ps['teardown_error']}")
    for k, h in (("before", before), ("after", after)):  # fixed clock (plan §3)
        if h.get("governor") != "performance":
            block.append(f"governor {k} the run was {h.get('governor')!r}, not performance")
    samples = ps.get("frequency_samples") or []
    if not samples or any(list(s.get("khz") or []) != [FREQ_KHZ] * 4 for s in samples):
        block.append("a CPU frequency sample differs from the fixed 1.8 GHz (or none was taken)")
    groups = ((ps.get("px4") or {}).get("threads") or {}).get("groups") or []
    if not groups or any(_cpus(g.get("cpus_allowed")) != PX4_CPUS for g in groups):
        block.append("PX4 threads not observed confined to CPUs 0-1")
    co = ps.get("co_runner")
    if (condition in co_runner_conditions) != bool(co):
        block.append(f"co-runner record {'missing' if condition in co_runner_conditions else 'present'} for {condition}")
    if (condition in pause_conditions) != (ps.get("pause") is not None):
        block.append(f"pause record {'missing' if condition in pause_conditions else 'present'} for {condition}")
    return stop, block


CONTROL_ABORTS = ("attitude_tilt", "body_rate", "speed", "altitude_high", "horizontal_radius", "tracking_error",
                  "estimate_divergence", "estimator_unhealthy", "estimator_silent", "actuator_silent", "failsafe_active",
                  "unexpected_nav_state", "heartbeat_lost", "command_rejected", "command_ack_timeout", "phase_timeout",
                  "armed_deadline", "run_deadline")  # = rq4-mx-1 stop_rules.control_outcome_abort_codes
HARNESS_ABORTS = ("host_stall", "operator_abort")
BW_MIN_GBPS = 1.7  # TASK-041 manipulation gate for 2 MB1 threads
MX2I = "mx2i-1"  # TASK-043 plan 41.70: R3, Experiment 4 on the i.MX 8M Plus


def _co_only(kw):
    """The co-runner arguments of mx2_params (its ELF pin is checked separately)."""
    return {k: v for k, v in kw.items() if k in ("reg_budget", "quota")}


def mx2_params(version, digest=None):
    """The BWRH budget and BWQ quota an Experiment 4-path attempt must show: mx2-2 = 10000 and 9800/10000 us (the
    defaults); mx2i-1 = the board design's own conditions, read from its design file and, if `digest` is given, only if
    that file hashes to it (plan 41.70)."""
    if version in (None, "mx2-2"):
        return {}
    if version != MX2I:
        raise ValueError(f"{version!r} is not an Experiment 4-path design")
    import hashlib
    from common_pil.armed_mx2 import analysis2
    raw = analysis2.MX2I_DESIGN_PATH.read_bytes()
    if digest is not None and hashlib.sha256(raw).hexdigest() != digest:
        raise ValueError("the mx2i-1 design file differs from the attempt's design digest")
    doc = json.loads(raw)
    c = doc["conditions"]
    return {"elf": doc["platform"]["w1h_elf_sha256"], "reg_budget": int(c["BWRH"]["regulator_budget"]),
            "quota": {k: int(c["BWQ"]["cpu_quota"][k]) for k in ("quota_us", "period_us")}}


def _activity_window(summary, metrics, run_mode):
    """(offset of the window start after GO, window length, GO round trip) from host times: the armed span of an armed
    run, GO to the log end for a dry run. The Pi received GO between the host's send and its GO_ACK receipt, so the
    true Pi-side offset is (offset - d) with 0 <= d <= rtt; callers widen coverage windows by rtt (review impl r2, M2)."""
    t = metrics["timeline_host_s"]
    go_host, go_ack = summary.get("go_sent_host_monotonic"), summary.get("go_acked_host_monotonic")
    if go_host is None or go_ack is None or go_ack < go_host:
        return None
    rtt = go_ack - go_host
    if run_mode == "armed":
        if t.get("armed") is None:
            return None
        hi = t["disarmed"] if t.get("disarmed") is not None else t["log_end"]
        return t["armed"] - go_host, hi - t["armed"], rtt
    # dry run: from GO + the frozen start-up allowance (memreg_spec gates.first_period_offset_s_max = 1.0 s; the
    # regulator's first period starts up to 1 s after GO) to the log end (M0 finding, 2026-12-04)
    return 1.0, t["log_end"] - go_host - 1.0, rtt


ARMED_CO_RUNNER_DURATION_S = 240  # = pi_session2.DURATION_CAP_S


def armed_regulator_invocation_errors(rb, attempt_dir, run_prefix="task042", budget=10000):
    """The frozen TASK-041 invocation check expects the disarmed pipeline's 360 s duration and run directory; an armed
    session runs memreg for 240 s under its own platform directory (M0 finding, 2026-12-04). Every other element of
    the command line must equal the frozen one exactly."""
    from common_pil.membw import experiment as mbx
    rs = mbx.regulator_spec()
    argv = rb.get("argv") or []
    h = rb.get("log_header") or {}
    out = argv[argv.index("--out") + 1] if "--out" in argv and argv.index("--out") + 1 < len(argv) else ""
    import re
    m = re.fullmatch(r"/home/user1/px4-build/task028-runs/" + re.escape(run_prefix)  # plan 48: task043 for mx5-1
                     + r"-(?P<slot>[a-z0-9]+-b\d\d-[A-Z0-9]+)-a(?P<n>\d+)-\d{8}T\d{6}Z"
                     r"-platform/co_runner/memreg_log\.csv", out)
    want = ["taskset", "-c", rs["cpus"], f"{mbx.apps_spec()['stage_dir']}/memreg", "--pid", str(h.get("pid")),
            "--cpus", rs["cpus"], "--budget", str(budget), "--event", rs["event"], "--period-us", str(rs["period_us"]),
            "--duration-s", str(ARMED_CO_RUNNER_DURATION_S), "--out", out]
    errs = []
    if argv != want:
        errs.append(f"regulator invocation differs from the armed one: {argv}")
    if not m or f"{m['slot']}-a{m['n']}" != Path(attempt_dir).name:
        errs.append(f"regulator log path does not belong to this attempt: {out}")
    return errs


def co_runner_findings(d, ps, condition, summary, metrics, run_mode, run_prefix="task042", collect=None,
                       reg_budget=10000, quota=None):
    """TASK-041's co-runner contracts over the armed (or dry-run) activity window (implementation review r1, B2/M1/M2).
    reg_budget / quota: Experiment 4's 10000 and 9800/10000 us by default; TASK-043 plan 41.70 (mx2i-1) passes the
    board design's own values (mx2_params)."""
    quota = quota or {"quota_us": 9800, "period_us": 10000}
    from common_pil.membw import experiment as mbx
    from common_pil.membw import metrics as mbm
    block = []
    kind = CO_RUNNER_CONDITIONS.get(condition)
    cdir = Path(d) / "co_runner"
    if kind is None:
        if cdir.exists() and any(cdir.iterdir()):
            block.append(f"{condition} has co-runner artifacts")
        return block
    co = (ps or {}).get("co_runner") or {}
    win = _activity_window(summary, metrics, run_mode)
    if win is None:
        return block + ["activity window (armed span / GO) unknown: co-runner coverage cannot be checked"]
    off, length, rtt = win
    # MB1: raw log replay, identity, placement, coverage and delivered bandwidth
    if not co.get("selftest_pass") or not co.get("clean_exit") or co.get("teardown_error"):
        block.append("MB1 self-test, clean exit or teardown failed")
    try:
        log = mbm.load_log(cdir / "mb_events.jsonl")
        if log.sha256 != co.get("log_sha256"):  # the copied log must be the one the Pi recorded (review impl r2, M1)
            block.append("MB1 log hash differs from the Pi record")
        sp = mbx.spec()
        chk = mbm.verify_checksums(log, sp)
        if chk["mismatches"] or chk["threads_checked"] != 2:
            block.append(f"MB1 checksums failed ({chk})")
        build = co.get("build") or {}
        if build.get("source_sha256") != rq4design.sha256_file(Path(__file__).parents[1] / "membw" / "mb1.c"):
            block.append("MB1 source differs from the committed mb1.c")
        if log.header.get("threads") != 2 or log.header.get("mode") != "bw" or _cpus(log.header.get("affinity")) != {2, 3}:
            block.append(f"MB1 threads/mode/affinity not 2/bw/2-3: {log.header.get('threads')}, "
                         f"{log.header.get('mode')}, {log.header.get('affinity')}")
        t0 = log.header.get("t0_monotonic_ns")
        go_pi = co.get("go_monotonic_s")
        if t0 is None or go_pi is None:
            raise ValueError("MB1 t0 or the Pi GO time is missing")
        base = go_pi - t0 / 1e9 + off  # window start on the MB1 timeline (up to rtt too late)
        wlo, whi = math.floor(base - rtt), math.ceil(base + length)  # widened: COVERAGE only (review impl r3, M1)
        wide = mbm.extract_metrics(log, {"analysis_window": {"warmup_s": max(0, wlo), "measure_s": max(0, whi - max(0, wlo))}})
        elo, ehi = math.ceil(base), math.floor(base + length)  # exact mapped span, whole seconds inside it: METRICS
        m = mbm.extract_metrics(log, {"analysis_window": {"warmup_s": max(0, elo), "measure_s": max(0, ehi - max(0, elo))}})
        if not wide["window"]["covered"] or base < -1.0:  # MB1 starts timing just after GO (M0: +0.1 s); clamp at 0
            block.append("MB1 log does not cover the activity window")
        bw = m["stream_bandwidth_GBps"]["aggregate_mean"]
        if collect is not None:  # plan 48 (mx5-1 only): the co-runner's delivered bandwidth for the cost analysis
            collect["stream_GBps"] = bw
        if bw is None or bw <= 0 or (kind == "bw" and bw < BW_MIN_GBPS):
            block.append(f"MB1 delivered {bw} GB/s over the activity window")
    except Exception as e:  # noqa: BLE001
        block.append(f"MB1 raw log unusable: {type(e).__name__}: {e}")
    if kind == "reg":  # the frozen TASK-041 regulator contract, metrics over the activity window
        try:
            from common_pil.memreg import metrics as reg_metrics
            reg_log = reg_metrics.load_log(cdir / "memreg_log.csv")
            rb = mbx.regulator_block(co.get("regulator") or {}, reg_log, reg_budget, co.get("go_monotonic_s"), co)
            off0 = rb.get("first_period_offset_s") or 0.0
            exact = reg_metrics.window_metrics(reg_log, off0, warmup_s=off, measure_s=length)  # METRICS
            # coverage window = the union of the possible Pi-side spans [off - rtt, off + length], widened OUTWARD onto
            # the regulator's 1 ms period grid, so whole periods are counted and float edges cannot cost periods
            # (MX finding 2026-12-05: a non-aligned window lost a partial period at each end, 2 > the 1-period tolerance)
            per = reg_log.header["period_us"] / 1e6
            k_lo = math.floor((max(0.0, off - rtt) - off0) / per)
            k_hi = math.ceil((off + length - off0) / per)
            wide = reg_metrics.window_metrics(reg_log, off0, warmup_s=off0 + k_lo * per, measure_s=(k_hi - k_lo) * per)
            # COVERAGE from the widened window only (as the plan states; the exact window loses partial 1 ms periods at
            # both float edges, M0 finding 2026-12-04); metrics stay on the exact window
            exact["window"]["covered"] = bool(wide["window"]["covered"])
            exact["window"]["exact_window_periods"] = [exact["window"]["periods_in_window"], exact["window"]["periods_expected"]]
            exact["window"]["coverage_window_widened_by_go_rtt_s"] = rtt
            rb["metrics"] = exact
            if rb.get("stop_delivery") is not None:  # plan 41.82 (board regulator only; the Pi spec declares none): the
                # stop-delivery overrun fraction over the same exact activity window, not the disarmed 20-300 s default
                rs_sd = mbx.regulator_spec()["stop_delivery"]
                rb["stop_delivery"] = reg_metrics.stop_delivery_metrics(reg_log, off0, warmup_s=off, measure_s=length,
                                                                        factor=rs_sd["overrun_factor"])
            rblk = [x for x in mbx.regulator_blockers(rb, reg_budget)
                    if not x.startswith("regulator invocation differs from the frozen one")]
            rblk += armed_regulator_invocation_errors(rb, d, run_prefix, reg_budget)
            block += [("regulator: " + x).replace("20-300 s window", "activity window") for x in rblk]
        except Exception as e:  # noqa: BLE001
            block.append(f"regulator evidence unusable: {type(e).__name__}: {e}")
    if kind == "quota":  # the frozen TASK-041 quota contract; only its 300 s window rule is replaced
        raw_q = co.get("cpu_quota") or {}
        q = mbx.quota_block(raw_q)
        att, sto, cores = q.get("attach_offset_s"), q.get("stop_offset_s"), q.get("cores_used_mean")
        if not (_finite(att) and _finite(sto) and _finite(cores) and att <= sto):  # review impl r4, M2
            block.append(f"quota: attach/stop offsets or CPU use missing, non-finite or reversed ({att}, {sto}, {cores})")
            return block
        qb = mbx.quota_blockers(q, dict(quota), HELPER_SHA256, "bw")
        qb = [x for x in qb if x != "quota did not cover the whole analysis window"]
        stop_off = q.get("stop_offset_s")
        if stop_off is None or stop_off < off + length:
            qb.append("quota was not attached until the end of the activity window")
        block += ["quota: " + x for x in qb]
    return block


def pause_findings(ps, condition, summary, run_mode="armed", pause_conditions=PAUSE_CONDITIONS):
    """(stop, block): the pause record and the host/Pi handshake (plan §5, §9). A dry run (M0) never reaches TRACK, so
    a pause condition there must show the controller's clean lifecycle (PX4 identified, watchdog closed normally) and
    no pulse and no PULSE_ON at all."""
    stop, block = [], []
    hs = summary.get("handshake") or {}
    prot = (ps or {}).get("pulse_protocol") or []
    if condition not in pause_conditions:
        if (ps or {}).get("pause") is not None or any(e.get("accepted") for e in prot):
            stop.append(f"a non-pause condition {condition} has pause evidence")
        return stop, block
    rec = (ps or {}).get("pause") or {}
    if rec.get("pause_ms") != pause_conditions[condition]:
        block.append(f"pause record is {rec.get('pause_ms')} ms, not {pause_conditions[condition]}")
    if run_mode == "dry-run":
        if prot or rec.get("pulses"):
            stop.append("pulse protocol or pulses in a dry run (no TRACK exists)")
        if rec.get("watchdog_exit") != 0 or rec.get("error") or not rec.get("resumed"):  # review impl r4, M1
            stop.append(f"pause safety backstop not intact in the dry run (watchdog exit {rec.get('watchdog_exit')}, "
                        f"error {rec.get('error')}, resumed {rec.get('resumed')})")
        if not rec.get("identity"):
            block.append("pause controller did not identify PX4 in the dry run")
        return stop, block
    on = [e for e in prot if e.get("cmd") == "PULSE_ON"]
    offs = [e for e in prot if e.get("cmd") == "PULSE_OFF"]
    if len(on) != 1 or on[0].get("seq") != 1 or not on[0].get("accepted"):
        block.append("no single accepted PULSE_ON 1")
        return stop, block
    seqs = [e.get("seq") for e in prot]
    if seqs != list(range(1, len(seqs) + 1)):
        block.append(f"pulse command sequence has a gap or reorder: {seqs}")
    ho = hs.get("pulse_on") or {}
    if ho.get("ack", {}).get("deadline") != on[0].get("deadline") or ho.get("seq") != 1:
        block.append("host PULSE_ON record does not match the Pi acknowledgement")
    sent_h, ack_h, rtt = ho.get("sent_host"), ho.get("ack_host"), ho.get("rtt_s")
    if not (_finite(sent_h) and _finite(ack_h) and _finite(rtt) and 0.0 <= rtt <= 1.0
            and abs((ack_h - sent_h) - rtt) <= 1e-6):  # review impl r4, M3
        block.append(f"PULSE_ACK host timing missing, non-finite, inconsistent or round trip {rtt} s outside [0, 1.0] s")
    if ho.get("ack_after_track_end"):
        stop.append("a PULSE_ACK arrived after TRACK had ended")
    if not offs:
        block.append("no PULSE_OFF was received")
    if rec.get("watchdog_exit") != 0:
        stop.append(f"the pause watchdog exited {rec.get('watchdog_exit')} (backstop not intact)")
    def finite(x):
        return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)
    if not (finite(on[0].get("ack_sent_mono")) and finite(on[0].get("deadline")) and finite(on[0].get("t_mono"))
            and on[0]["t_mono"] <= on[0]["ack_sent_mono"] < on[0]["deadline"]):
        stop.append("ACK-boundary evidence missing, non-finite or out of order: no proof that no pulse preceded "
                    "PULSE_ACK")  # reviews impl r2 M3, r3 B2
        return stop, block
    if any(not finite(e.get("t_mono")) for e in offs):
        stop.append("a PULSE_OFF receipt time is missing or non-finite")
        return stop, block
    deadline, t_on = on[0]["deadline"], on[0].get("ack_sent_mono", math.inf)  # no pulse may precede the ACK
    t_off = offs[0]["t_mono"] if offs else math.inf
    for p in rec.get("pulses") or []:
        if not (finite(p.get("start_s")) and finite(p.get("end_s")) and p["start_s"] <= p["end_s"]):
            stop.append("a pulse has missing, non-finite or reversed times")
            continue
        if not p.get("stopped_verified"):
            stop.append("a pulse was not verified stopped")
        if p["start_s"] < t_on or p["start_s"] > t_off or p["end_s"] > deadline:
            stop.append("a pulse lies outside [PULSE_ACK sent, PULSE_OFF] or past the deadline")
    if not rec.get("pulses"):
        block.append("no pulse was delivered")
    if not rec.get("resumed") or rec.get("error"):
        stop.append(f"pause controller error or PX4 not resumed: {rec.get('error')}")
    for e in offs:
        if not (e.get("ack") or {}).get("resumed_verified"):
            stop.append("a PULSE_OFF acknowledgement lacks a verified resume")
    return stop, block


def outcome(log, spec, metrics):
    """(tracking status, detail, stop_reason). Implementation review r1, B3: classified by TIME, not by an abort field.
    - a control-outcome abort (rq4 class) at a time inside [track_start, track_end], or a failsafe (armed vehicle_state
      with system_status CRITICAL) inside TRACK -> FAILURE (an outcome, ranked worst);
    - a control-outcome abort outside TRACK -> STOP (as rq4-mx-1: a treatment-plausible abort is never retried);
    - a harness abort (host_stall, operator_abort) anywhere -> no outcome (INVALID, retryable);
    - otherwise COMPLETE with the TRACK RMSE, actuator P99.9 and missed-period rate."""
    ev = log.events
    tl = metrics["timeline_host_s"]
    t0, t1 = tl.get("track_start"), tl.get("track_end")
    aborts = [e for e in ev if e["kind"] == "abort"]
    for a in aborts:
        code = a.get("code")
        if code in HARNESS_ABORTS:
            return None, {"reason": f"harness abort {code}"}, None
        if code not in CONTROL_ABORTS:
            return None, {"reason": f"unclassified abort {code}"}, f"abort with an unclassified code: {code}"
        if t0 is not None and t0 <= a["t_monotonic"] <= (t1 if t1 is not None else math.inf):
            return "FAILURE", {"abort": code, "t_after_track_start_s": a["t_monotonic"] - t0}, None
        return None, {"reason": f"control-outcome abort {code} outside TRACK"}, f"control-outcome abort outside TRACK: {code}"
    if t0 is None:
        return None, {"reason": "the run never reached TRACK"}, "the run never reached TRACK without a classified abort"
    fs = [e for e in ev if e["kind"] == "vehicle_state" and e.get("armed") and e.get("system_status") == 5
          and t0 <= e["t_monotonic"] <= t1]
    if fs:
        return "FAILURE", {"failsafe": True, "t_after_track_start_s": fs[0]["t_monotonic"] - t0}, None
    tr = metrics["tracking"]
    if not tr.get("available") or tr.get("truncated"):
        return None, {"reason": "tracking span unavailable or truncated"}, None
    at = actuator_timing(ev, spec, t0, t1)
    if not at.get("available"):
        return None, {"reason": "actuator timing unavailable over TRACK"}, None
    iv = at["interval_ms"]
    n = iv.get("count") or 0
    return "COMPLETE", {"rmse_m": tr["overall"]["rmse_3d_m"], "actuator_p99_9_ms": iv.get("p99_9"),
                        "missed_period_rate": (at["deadline_miss"]["intervals_over_1p5_periods"] / n) if n else None}, None


def nav_guard_findings(attempt_dir, summary):
    """Plan 46: an attempt that names a nav guard must name the pinned g2 and carry its proof in the raw flight log (the
    operator note live2 writes before the first tick) and in live2's own report; an attempt without a nav_guard record is
    an rq4-live-1 attempt (exp8b) and is verified as before (never pooled with g2 attempts: evidence3.nav_guard_ref)."""
    from common_pil.armed_mx2 import evidence3, nav_guard2
    ng = summary.get("nav_guard")
    if ng is None:
        return []
    if ng != evidence3.NAV_GUARD2:
        return [f"nav guard {ng} is not the pinned {evidence3.NAV_GUARD2} (plan 46)"]
    d = Path(attempt_dir)
    if "armed_live_started_host_monotonic" not in summary:
        return []  # no flight: nothing to prove (the attempt is classified by its other findings)
    note = f"{nav_guard2.NOTE}; sha256={ng['sha256']}"
    try:
        import gzip
        with gzip.open(d / "live" / "events.jsonl.gz", "rt", encoding="utf-8") as f:
            seen = any(json.loads(line).get("text") == note for line in f if '"operator_note"' in line)
    except (OSError, ValueError):
        seen = False
    out = [] if seen else ["the flight log does not show the g2 nav guard being applied (plan 46)"]
    try:  # live2 prints its check report, then its run summary (the object with run_id), each as one JSON document
        text, dec, i, docs = (d / "live2_run.txt").read_text(), json.JSONDecoder(), 0, []
        while True:
            j = text.find("{", i)
            if j < 0:
                break
            try:
                obj, i = dec.raw_decode(text, j)
                docs.append(obj)
            except ValueError:
                i = j + 1
        run = [x for x in docs if isinstance(x, dict) and "run_id" in x]
        ok = len(run) == 1 and run[0].get("nav_guard") == evidence3.NAV_GUARD2
    except OSError:
        ok = False
    return out + ([] if ok else ["live2's run summary does not name the pinned g2 nav guard (plan 46)"])


def plant_floor_findings(attempt_dir, summary, want):
    """Plan 48.18: an mx5-1 attempt from Experiment 9 try 4 on must name the pinned plant floor f2 (`want`, the design's
    and evidence3's pin) and carry its proof in the raw flight log (live2's operator note before the first tick) and in
    live2's own run summary. An attempt without a flight has nothing to prove."""
    from common_pil.armed_mx2 import live2 as _l2, plant_floor2
    if _l2.plant_floor_ref() != want:  # review r1: the module verifying the attempt is the pinned one
        return [f"plant_floor2.py as it is now is not the pinned {want} (plan 48.18)"]
    pf = summary.get("plant_floor")
    if pf != want:
        return [f"plant floor {pf} is not the pinned {want} (plan 48.18)"]
    d = Path(attempt_dir)
    if "armed_live_started_host_monotonic" not in summary:
        return []
    note = f"{plant_floor2.NOTE}; sha256={pf['sha256']}"
    try:
        import gzip
        with gzip.open(d / "live" / "events.jsonl.gz", "rt", encoding="utf-8") as f:
            seen = any(json.loads(line).get("text") == note for line in f if '"operator_note"' in line)
    except (OSError, ValueError):
        seen = False
    out = [] if seen else ["the flight log does not show the f2 plant floor being applied (plan 48.18)"]
    try:
        text, dec, i, docs = (d / "live2_run.txt").read_text(), json.JSONDecoder(), 0, []
        while True:
            j = text.find("{", i)
            if j < 0:
                break
            try:
                obj, i = dec.raw_decode(text, j)
                docs.append(obj)
            except ValueError:
                i = j + 1
        run = [x for x in docs if isinstance(x, dict) and "run_id" in x]
        ok = len(run) == 1 and run[0].get("plant_floor") == want
    except OSError:
        ok = False
    return out + ([] if ok else ["live2's run summary does not name the pinned f2 plant floor (plan 48.18)"])


def classify(attempt_dir, spec, stage, run_mode, row=None, attempt_n=None, digest=None):
    live2.require_a2(spec)
    d = Path(attempt_dir)
    summary = _json(d / "stage_summary.json")
    if not isinstance(summary, dict):
        return "STOPPED", [], ["stage_summary.json missing or unreadable"], {}
    if row is not None:
        want = {"stage": stage, "slot": row["slot"], "condition": row["condition"], "attempt": attempt_n,
                "scenario_sha256": live2.A2_SHA256}
        if digest is not None:
            want["design_sha256"] = digest
        bad = {k: [summary.get(k), v] for k, v in want.items() if summary.get(k) != v}
        if bad:
            return "STOPPED", [], [f"attempt files do not belong to this slot: {bad}"], {}
    condition = row["condition"] if row is not None else summary.get("condition")
    measured = "armed_live_exit_code" in summary
    started = "armed_live_started_host_monotonic" in summary
    pr = summary.get("pi_result") or {}
    rs = _json(d / "live" / "run_summary.json") or {}
    stop, block, detail = [], [], {}
    if summary.get("safety_stop"):
        stop.append(f"host safety stop: {summary['safety_stop']}")
    if summary.get("armed_live_exit_code") == 3 or rs.get("armed_at_end"):
        stop.append("the vehicle may still be armed at the end of the run")
    if summary.get("runner_started") or pr:
        if not pr or not (pr.get("clean_exit") and pr.get("final_disarmed")) or pr.get("px4_running_after", False) \
                or pr.get("teardown_error"):
            stop.append("PX4 teardown not confirmed clean and Disarmed")
    if started and not measured:
        stop.append("live2 started but left no exit code: outcome unknown")
    blocked = rs.get("guard_blocked") or []
    if run_mode == "armed" and blocked:
        stop.append(f"the arm guard refused frames: {blocked}")
    if run_mode == "dry-run" and any("arm frame withheld" not in b for b in blocked):
        stop.append(f"the arm guard refused something other than the withheld arm frame: {blocked}")
    ps = _json(d / "platform" / "platform_session.json")
    version = summary.get("design_version")  # TASK-043: mx3-1 (Experiment 6), mx4-1 (Experiment 8); absent for mx2-2
    mx3 = version == "mx3-1"
    mx4 = version == "mx4-1"
    mx5 = version == "mx5-1"  # TASK-043 Experiment 9 (plan 48): no pauses, no controller; RT and boot-state gates
    mx2i = version == MX2I  # TASK-043 plan 41.70 (R3): Experiment 4's path with the board design's BWRH/BWQ values
    co_kw = {}
    if mx2i:
        try:
            co_kw = mx2_params(MX2I, digest)
        except Exception as e:  # noqa: BLE001
            return "STOPPED", [], [f"{MX2I} design not verifiable: {e}"], {}
    co_condition = condition
    d5 = None
    if mx5:
        from common_pil.armed_mx2 import evidence5
        try:
            evidence5.check_design(digest)
            d5 = json.loads(evidence5.DESIGN_PATH.read_text())
        except Exception as e:  # noqa: BLE001
            return "STOPPED", [], [f"mx5-1 design not verifiable: {e}"], {}
        co_condition = evidence5.co_condition(condition)
    if mx3 or mx4:
        from common_pil.armed_mx2 import evidence3, evidence4
        ev = evidence3 if mx3 else evidence4
        try:
            entry = ev.frozen_train(digest, row["slot"] if row is not None else summary.get("slot"), condition)
        except Exception as e:  # noqa: BLE001
            return "STOPPED", [], [f"{version} design or frozen train not verifiable: {e}"], {}
        if mx4:
            co_condition = evidence4.co_condition(condition)
    if ps is not None or measured or started:
        if mx3:
            s1, b1 = platform_findings(ps, condition, evidence3.SCHEMA, evidence3.PAUSE_LENGTH_MS)
            s2, b2 = pause_findings(ps, condition, summary, run_mode, evidence3.PAUSE_LENGTH_MS)
            s3, b3, detail["train"] = evidence3.train_findings(ps, condition, summary, run_mode, entry)
            amend = None
            if summary.get("controller") is not None:  # plan 42: the frozen controller amendment the attempt names
                try:
                    amend = evidence3.controller_amendment()
                except Exception as e:  # noqa: BLE001
                    return "STOPPED", [], [f"controller amendment not verifiable: {e}"], {}
            s4, b4, detail["controller"] = evidence3.controller_findings(ps, condition, summary, run_mode, amend)
            stop += s1 + s2 + s3 + s4
            block += b1 + b2 + b3 + b4
        elif mx4:
            s1, b1 = platform_findings(ps, condition, evidence4.SCHEMA, evidence4.PAUSE_TABLE, evidence4.CO_TABLE)
            s2, b2 = pause_findings(ps, condition, summary, run_mode, evidence4.PAUSE_TABLE)
            s3, b3, detail["train"] = evidence4.train_findings(ps, condition, summary, run_mode, entry)
            # plan 43 (option A), plans 45/47: Experiment 8 runs only under its current frozen amendment, mx4-1/c6.
            # Attempt 1 (exp8, c4) replays with the code of campaign commit 535d224 (plan 45.6); attempts 2-3 (exp8b,
            # exp8c, c5) with the code of campaign commit 5d3a548 (plan 47.6): the current code verifies c6 attempts only.
            if summary.get("controller") is None:
                return "STOPPED", [], ["Experiment 8 attempt not made under its controller amendment (plan 43/45)"], {}
            try:
                amend = evidence3.controller_amendment(name=evidence3.MX4_AMENDMENT)
            except Exception as e:  # noqa: BLE001
                return "STOPPED", [], [f"controller amendment not verifiable: {e}"], {}
            s4, b4, detail["controller"] = evidence3.controller_findings(ps, condition, summary, run_mode, amend,
                                                                         pause_conditions=evidence4.PAUSE_TABLE)
            s4 = s4 + nav_guard_findings(d, summary)  # plan 46
            ref = {"id": amend["id"], "sha256": amend["sha256"]}
            pi_ref = ps.get("controller") if isinstance(ps, dict) else None
            if condition not in evidence4.PAUSE_TABLE and (summary.get("controller") != ref or pi_ref != ref):
                s4 = s4 + [f"controller amendment mismatch: summary {summary.get('controller')}, Pi {pi_ref}, frozen {ref}"]
            stop += s1 + s2 + s3 + s4
            block += b1 + b2 + b3 + b4
        elif mx5:
            s1, b1 = platform_findings(ps, condition, evidence5.SCHEMA, {}, evidence5.CO_TABLE)
            s2, b2 = pause_findings(ps, condition, summary, run_mode, {})
            s3, b3 = evidence5.rt_findings(ps, condition, run_mode)
            s4, b4, detail["boot"] = evidence5.boot_findings(ps, d5, stage,
                                                             row["block"] if row is not None else summary.get("block"))
            s5 = nav_guard_findings(d, summary)
            want_ng = {k: ((d5 or {}).get("nav_guard") or {}).get(k) for k in ("version", "sha256")}
            if summary.get("nav_guard") != want_ng:  # plan 48: g2 is required, as for mx4-1
                s5 = s5 + [f"mx5-1 attempt not made under the pinned nav guard g2: {summary.get('nav_guard')}"]
            if summary.get("controller") is not None or (isinstance(ps, dict) and ps.get("controller") is not None):
                s5 = s5 + ["mx5-1 has no controller amendment, but one is named"]
            from common_pil.armed_mx2 import evidence3 as _ev3
            want_pf = (d5 or {}).get("plant_floor")  # plan 48.18: f2 is required by the mx5-1 design from try 4 on
            if want_pf != _ev3.PLANT_FLOOR2:
                s5 = s5 + [f"the mx5-1 design names plant floor {want_pf}, not the pinned {_ev3.PLANT_FLOOR2}"]
            else:
                s5 = s5 + plant_floor_findings(d, summary, want_pf)
            want_rt = condition in evidence5.RT_ARMS
            cmd = summary.get("runner_command")
            if summary.get("rt_runner") is not want_rt or (  # reviews r2/r3: required once the runner was started
                    (cmd is not None or summary.get("runner_started"))
                    and not evidence5.runner_command_ok(summary, d.name, run_mode, want_rt)):
                s5 = s5 + [f"runner command {cmd!r} is not the canonical command for this attempt (RT {want_rt})"]
            stop += s1 + s2 + s3 + s4 + s5
            block += b1 + b2 + b3 + b4
        else:
            s1, b1 = platform_findings(ps, condition)
            if mx2i:  # freeze review r1 (plan 41.81): the preflight saw exactly the design's board ELF
                evd = _json(d / "live" / "preflight_evidence.json") or {}
                if evd.get("binary_sha256") != co_kw.get("elf"):
                    b1 = b1 + [f"preflight binary {evd.get('binary_sha256')!r} is not the design's board ELF"]
            if mx2i and isinstance(ps, dict) and (ps.get("design_version"), ps.get("target_profile")) != (MX2I, "W1H-imx8mp"):
                b1 = b1 + [f"platform session ran {ps.get('design_version')!r} on {ps.get('target_profile')!r}, "
                           f"not {MX2I} on the board (plan 41.71)"]
            stop += s1
            block += b1
            s2, b2 = pause_findings(ps, condition, summary, run_mode)
            stop += s2
            block += b2
    if rs.get("phase_observer_failure"):
        block.append(f"phase observer failure: {rs['phase_observer_failure']}")
    if isinstance(ps, dict) and (ps.get("error") or ps.get("after_error")) and not ps.get("safety_stop"):
        block.append(f"the platform session ended in error: {ps.get('error') or ps.get('after_error')}")
    log = metrics = None
    if measured:
        try:
            log = load_armed_log(str(d / "live" / rs["log"]))
            metrics = extract_armed_metrics(log, spec)
        except Exception as e:  # noqa: BLE001
            stop.append(f"the raw armed log is unusable: {type(e).__name__}: {e}")
    if not measured and not stop:
        return "ABORTED", [summary.get("error") or "ended before a measured run", *block], [], detail
    if stop:
        return "STOPPED", block, stop, {**detail, "measured": measured}
    ht = host_timing_armed.host_timing_armed(d / "live" / rs["log"])
    detail["host_timing"] = ht
    block += host_timing_armed.blockers(ht, 14.0) if run_mode == "armed" else []
    if run_mode == "armed":
        status_t, od, ostop = outcome(log, spec, metrics)
        detail["outcome"] = {"tracking": status_t, **od}
        if ostop:
            return "STOPPED", block, [ostop], {**detail, "measured": True}
        if status_t is None:
            block.append(f"no tracking outcome: {od.get('reason')}")
        if status_t == "COMPLETE":
            try:
                g = stage0_2.evaluate_stage1(d, spec)
                failed = [k for k, v in g["gates"].items() if not v["passed"]]
                block += [f"flight gate failed: {k}" for k in failed]
            except Exception as e:  # noqa: BLE001
                block.append(f"flight gates not evaluable: {type(e).__name__}: {e}")
            man = _json(d / "live" / "manifest.json")
            if not man:
                block.append("no manifest")
            else:
                block += [f"manifest replay: {p}" for p in verify_against_log(man, d / "live" / rs["log"], spec)]
        co = {} if mx5 else None  # plan 48 (mx5-1 only): the co-runner's delivered bandwidth, for the cost analysis
        block += co_runner_findings(d, ps, co_condition, summary, metrics, run_mode,
                                    "task043" if (mx5 or mx2i) else "task042", co, **_co_only(co_kw))
        if mx5:
            detail["co_runner"] = co
    else:
        block += co_runner_findings(d, ps, co_condition, summary, metrics, run_mode,
                                    "task043" if (mx5 or mx2i) else "task042", **_co_only(co_kw))
        try:
            g = stage0_2.evaluate(d, spec)
            block += [f"stage-0 gate failed: {k}" for k, v in g["gates"].items() if not v["passed"]]
        except Exception as e:  # noqa: BLE001
            block.append(f"stage-0 gates not evaluable: {type(e).__name__}: {e}")
    return ("INVALID" if block else "ACCEPTED"), block, [], {**detail, "measured": True}


def _artifact_hashes(d):
    d = Path(d)
    return {p.relative_to(d).as_posix(): rq4design.sha256_file(p) for p in sorted(d.rglob("*"))
            if p.is_file() and p.relative_to(d).as_posix() != RESULT_NAME}


def build_attempt_result(attempt_dir, spec, design_digest, stage, run_mode, row, attempt_n):
    status, blockers, stop, detail = classify(attempt_dir, spec, stage, run_mode, row, attempt_n, design_digest)
    return {"schema": "mx2-attempt-1", "design_sha256": design_digest, "scenario_sha256": live2.A2_SHA256,
            "stage": stage, "slot": row["slot"], "block": row["block"], "position": row["position"],
            "condition": row["condition"], "attempt": attempt_n, "status": status,
            "measured": bool(detail.get("measured", status in ("ACCEPTED", "INVALID"))), "blockers": blockers,
            "stop_reasons": stop, "detail": detail, "artifacts_sha256": _artifact_hashes(attempt_dir),
            "created_unix": time.time()}


def write_attempt_result(attempt_dir, spec, design_digest, stage, run_mode, row, attempt_n):
    res = build_attempt_result(attempt_dir, spec, design_digest, stage, run_mode, row, attempt_n)
    (Path(attempt_dir) / RESULT_NAME).write_text(json.dumps(res, indent=1, sort_keys=True, default=str) + "\n")
    return res


def verify_attempt(attempt_dir, spec, design_digest, stage, run_mode, row, attempt_n):
    have = _json(Path(attempt_dir) / RESULT_NAME)
    if not isinstance(have, dict):
        raise RuntimeError(f"{Path(attempt_dir).name}: no readable {RESULT_NAME}")
    want = build_attempt_result(attempt_dir, spec, design_digest, stage, run_mode, row, attempt_n)
    for r in (have, want):
        r.pop("created_unix", None)
    if json.loads(json.dumps(have, default=str)) != json.loads(json.dumps(want, default=str)):
        raise RuntimeError(f"{Path(attempt_dir).name}: recorded result differs from a replay of its raw files")
    return want
