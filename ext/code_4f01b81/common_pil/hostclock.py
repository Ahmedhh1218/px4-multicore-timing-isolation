"""Host clock for the HIL plant, and the host-clock rate gates (TASK-043 plan 49.12; design mb-11 and later).

The host plant (WSL2) paces HIL_SENSOR at 100 Hz, times the 300-s measurement window and stamps its event log with its
own clock. Until plan 49.12 that clock was CLOCK_MONOTONIC, whose rate under WSL2 is slewed by the guest kernel's tick
adjustment and was found to differ from real time by -8 % to +2.7 % between WSL boots (clock audit,
evidence/task043/clock_audit, 1425 runs; 2026-12-16: tick 9834, monotonic 1.0234x the Pi's clock). CLOCK_MONOTONIC_RAW
is not slewed; it measured 1.0001x the Pi's clock the same day. Its rate is a property of the WSL boot's TSC calibration,
so it is not assumed: the pre-run gate measures it against the Pi, and the post-run gate re-measures it from the run's
own events against PX4's clock.

Designs keyed in HOSTCLOCK_DESIGNS use CLOCK_MONOTONIC_RAW and both gates; every other design keeps CLOCK_MONOTONIC and
behaves exactly as before (old evidence is read unchanged: the event-log header names its clock).
"""
import math
import subprocess
import time

HOSTCLOCK_VERSION = "host-clock-1.0.0"  # the plant clock and its event-log header (unchanged by plan 49.14)
# Plan 49.14: the post-run rate record's own version (lower-envelope estimator); the plant header keeps HOSTCLOCK_VERSION.
RATE_METRICS_VERSION = "host-clock-rate-1.1.0"
ENVELOPE_WINDOW_S = 10.0  # plan 49.14: each end of the actuator stream, in host seconds
# Plan 49.14 review r1: an independent rate measurement bracketing every run (host raw clock vs the Pi's CLOCK_MONOTONIC,
# minimum-round-trip ssh samples before the target starts and after its teardown). Delivery delay of PX4's messages
# cannot affect it; a delay that ramps through a run can bias the actuator-stream estimate, so both must pass.
BRACKET_FILE = "host_clock_bracket.json"
BRACKET_MIN_SPAN_S = 250.0
BRACKET_MAX_RTT_S = 0.05     # each end; the rate error from the round trips is <= (rtt_a + rtt_b) / 2 / span ~ 2e-4
MAX_TARGET_TIME_USEC = 2 ** 62
# Review r3: the end-to-end estimates average a mid-run excursion away (0.997x then 1.003x reads 1.000), so the
# actuator stream is also cut into SEGMENT_S host-second segments, each with its own lower-envelope rate (envelope
# points: the first/last ENVELOPE_WINDOW_S of the stream, and +-ENVELOPE_WINDOW_S/2 around each interior boundary);
# every segment must be within the same limit. On CLOCK_MONOTONIC_RAW runs every 50-s segment measured within 5e-5 of 1
# (Exp 10 tries 2-3).
SEGMENT_S = 50.0
MIN_SEGMENTS = 5
HOSTCLOCK_DESIGNS = ("mb-11", "mb-8i", "mb-10i", "mb-11i")  # plan 41.10: the board designs (DRAFT, before any board data)
CLOCK_ID_LEGACY = "host_monotonic_s"
CLOCK_ID_RAW = "host_monotonic_raw_s"

# Plan 49.12 gate (declared before any further mb-11 data). |ratio - 1| <= 0.002 shifts the 10-ms HIL period by at most
# 0.02 ms (2 % of mb-11's 0.5-ms SESOI... of the period, not of the outcome) and the 300-s window by at most 0.6 s.
MAX_ABS_RATIO_ERROR = 0.002
PREFLIGHT_SPAN_S = 30.0
PREFLIGHT_SAMPLES = 5  # per end; the minimum-round-trip sample is used
PREFLIGHT_WAIT_MAX_S = 1800.0
PREFLIGHT_RETRY_S = 60.0
MIN_ACTUATOR_SPAN_S = 250.0  # post-run: the actuator stream must span most of the 300-s run
# Plan 49.12 item 4: the Pi-side tools (co-runner, PMU probe, L2 observer) are windowed on the Pi's GO, which follows the
# host's session start; with a 2-s grace a C0 run ends about 0.2 s after GO+300 at ratio 1.000 (Exp 7 evidence), less
# than one observer interval. mb-11 keeps the tools alive 8 s after the host window instead.
STOP_GRACE_S = 8.0


def now_raw():
    return time.clock_gettime(time.CLOCK_MONOTONIC_RAW)


def clock_for(matrix_id):
    """(clock function, clock id) of the host plant for a design."""
    if matrix_id in HOSTCLOCK_DESIGNS:
        return now_raw, CLOCK_ID_RAW
    return time.monotonic, CLOCK_ID_LEGACY


def stop_grace_s(matrix_id, legacy_grace_s):
    return STOP_GRACE_S if matrix_id in HOSTCLOCK_DESIGNS else legacy_grace_s


def plant_session(matrix_id, *args, **kwargs):
    """The host plant session of a design. Host-clock designs get a PlantSession paced and stamped with
    CLOCK_MONOTONIC_RAW whose log header names that clock; common_pil/session.py itself is unchanged (it is part of the
    plant implementation hash every earlier design and the armed harness record), so every other design is untouched."""
    from common_pil.session import PlantSession
    if matrix_id not in HOSTCLOCK_DESIGNS:
        return PlantSession(*args, **kwargs)

    class RawClockPlantSession(PlantSession):
        def header(self):
            h = super().header()
            h["clock"] = CLOCK_ID_RAW
            h["host_clock_version"] = HOSTCLOCK_VERSION
            return h

    kwargs["clock"] = now_raw
    return RawClockPlantSession(*args, **kwargs)


# ---------------------------------------------------------------- pre-run gate, waiting form (runner)

class ClockNotReady(RuntimeError):
    """The host clock rate never came within the gate: raised before any target interaction (not an attempt)."""


def wait_for_clock_rate(log_path, sid, attempt, host, measure=None, sleep=time.sleep, clock=time.monotonic,
                        wait_max_s=PREFLIGHT_WAIT_MAX_S, retry_s=PREFLIGHT_RETRY_S):
    """Before every attempt: measure the host raw clock against the Pi's clock until |ratio - 1| <= the gate, logging
    every measurement to log_path (jsonl); after wait_max_s without a passing measurement raise ClockNotReady."""
    import json

    def default_measure():
        pc = PiClock(host)
        try:
            return measure_ratio(pc.read)
        finally:
            pc.close()

    measure = measure or default_measure
    t0 = clock()
    while True:
        try:
            r = measure()
            ok = ratio_ok(r.get("ratio"))
        except Exception as exc:  # an unreachable Pi or a broken session is a failed measurement, never a pass
            r, ok = {"error": f"{type(exc).__name__}: {exc}"}, False
        rec = {"utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "slot": sid, "attempt": attempt,
               "version": HOSTCLOCK_VERSION, "ok": ok, "max_abs_ratio_error": MAX_ABS_RATIO_ERROR, **r}
        with open(log_path, "a") as fh:
            fh.write(json.dumps(rec, sort_keys=True) + "\n")
        if ok:
            return rec
        if clock() - t0 >= wait_max_s:
            raise ClockNotReady(f"host clock rate not within 1 +- {MAX_ABS_RATIO_ERROR} for {wait_max_s} s before {sid} "
                                f"(last {r.get('ratio', r.get('error'))})")
        print(f"[{time.strftime('%H:%M:%S')}] WAIT host clock rate {r.get('ratio', r.get('error'))} before {sid}",
              flush=True)
        sleep(retry_s)


# ---------------------------------------------------------------- pre-run gate (host raw clock vs the Pi's clock)

PI_CLOCK_LOOP = ("import sys,time\n"
                 "for _ in sys.stdin:\n"
                 "    print(repr(time.clock_gettime(time.CLOCK_MONOTONIC)), flush=True)\n")


class PiClock:
    """A persistent ssh session that answers each request line with the Pi's CLOCK_MONOTONIC (PX4's clock base). Every
    request/response is bounded by `timeout_s` (review r1): a wedged session raises and is killed, never hangs."""

    def __init__(self, host, popen=subprocess.Popen, timeout_s=10.0):
        self.timeout_s = timeout_s
        self.proc = popen(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=10", "-o", "ServerAliveInterval=5",
                           host, "python3", "-u", "-c", f"'{PI_CLOCK_LOOP}'"],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
        self._buf = b""

    def read(self):
        import os
        import select
        try:
            self.proc.stdin.write(b"t\n")
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            self.close()
            raise RuntimeError(f"Pi clock session write failed: {exc}") from exc
        deadline = time.monotonic() + self.timeout_s
        fd = self.proc.stdout.fileno()
        while b"\n" not in self._buf:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([fd], [], [], left)[0]:
                self.close()
                raise RuntimeError("Pi clock session timed out")
            chunk = os.read(fd, 4096)
            if not chunk:
                self.close()
                raise RuntimeError("Pi clock session ended")
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return float(line)

    def close(self):
        if self.proc.poll() is None:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            try:
                self.proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=5)


def best_sample(read_pi, host_clock=now_raw, n=PREFLIGHT_SAMPLES):
    """(host midpoint, pi time, round trip) of the minimum-round-trip of n request/response pairs."""
    best = None
    for _ in range(n):
        a = host_clock()
        p = read_pi()
        b = host_clock()
        if best is None or b - a < best[2]:
            best = ((a + b) / 2, p, b - a)
    return best


def measure_ratio(read_pi, host_clock=now_raw, span_s=PREFLIGHT_SPAN_S, n=PREFLIGHT_SAMPLES, sleep=time.sleep):
    a = best_sample(read_pi, host_clock, n)
    while host_clock() - a[0] < span_s:  # the span is measured on the raw clock (time.sleep runs on the slewed one)
        sleep(min(1.0, max(0.01, span_s - (host_clock() - a[0]))))
    b = best_sample(read_pi, host_clock, n)
    host_s, pi_s = b[0] - a[0], b[1] - a[1]
    if not (host_s > 0 and pi_s > 0):
        raise RuntimeError(f"clock samples are not increasing (host {host_s}, pi {pi_s})")
    return {"ratio": host_s / pi_s, "host_elapsed_s": host_s, "pi_elapsed_s": pi_s,
            "rtt_ms": [a[2] * 1e3, b[2] * 1e3], "samples_per_end": n, "pi_clock": "CLOCK_MONOTONIC"}


def ratio_ok(ratio, max_err=MAX_ABS_RATIO_ERROR):
    return isinstance(ratio, (int, float)) and not isinstance(ratio, bool) and math.isfinite(ratio) \
        and abs(ratio - 1.0) <= max_err


# ---------------------------------------------------------------- post-run gate (from the run's own event log)

def events_ratio(events):
    """Host-clock elapsed / PX4-clock elapsed between two lower-envelope points of the actuator stream (plan 49.14).

    Each actuator_received carries PX4's send time (target_time_usec) and the host's receive time; their difference is
    the clock offset plus a non-negative delivery delay. A single delayed message at either end (Exp 10 try 3
    BWG6: the first message arrived 1.9 s after its PX4 stamp) biased the 49.12 first-to-last estimate. The estimate now
    uses, in each of the first and the last ENVELOPE_WINDOW_S host seconds, the message with the smallest
    host-minus-PX4 offset (the least-delayed one); the delay can only raise an offset, so the minimum bounds it.
    Messages are taken in log order; ties keep the earliest."""
    act = [e for e in events if e.get("kind") == "actuator_received"]
    if len(act) < 2:
        return {"available": False, "n_actuator": len(act)}
    # Review r2: every actuator message must carry an exact-int PX4 stamp; none is silently dropped (809 earlier
    # campaign logs: no message without one).
    if any(not isinstance(e.get("target_time_usec"), int) or isinstance(e.get("target_time_usec"), bool) for e in act):
        return {"available": False, "n_actuator": len(act)}
    # Review r1: fail closed (unavailable, a retryable rejection) on any malformed or out-of-order timestamp, so a
    # stray future or huge PX4 stamp can never be picked as an envelope point.
    for a, b in zip(act, act[1:] + [None]):
        if not _num(a.get("t_monotonic")) or not 0 <= a["target_time_usec"] < MAX_TARGET_TIME_USEC:
            return {"available": False, "n_actuator": len(act)}
        if b is not None and (not _num(b.get("t_monotonic")) or b["t_monotonic"] < a["t_monotonic"]
                              or b["target_time_usec"] <= a["target_time_usec"]):
            return {"available": False, "n_actuator": len(act)}
    t_first, t_last = act[0]["t_monotonic"], act[-1]["t_monotonic"]
    off = lambda e: e["t_monotonic"] - e["target_time_usec"] / 1e6
    head = [e for e in act if e["t_monotonic"] <= t_first + ENVELOPE_WINDOW_S]
    tail = [e for e in act if e["t_monotonic"] >= t_last - ENVELOPE_WINDOW_S]
    i, j = min(head, key=off), min(tail, key=off)
    host_s = j["t_monotonic"] - i["t_monotonic"]
    tgt_s = (j["target_time_usec"] - i["target_time_usec"]) / 1e6
    if not (host_s > 0 and tgt_s > 0):
        return {"available": False, "n_actuator": len(act)}
    # Review r3: per-segment rates between envelope points at SEGMENT_S boundaries (the last segment absorbs a
    # remainder shorter than half a segment).
    import bisect
    ts = [e["t_monotonic"] for e in act]
    bounds = [t_first + k * SEGMENT_S for k in range(int((t_last - t_first) // SEGMENT_S) + 1)]
    if t_last - bounds[-1] > SEGMENT_S / 2:
        bounds.append(t_last)
    else:
        bounds[-1] = t_last
    pts = [i]
    for b in bounds[1:-1]:
        lo, hi = bisect.bisect_left(ts, b - ENVELOPE_WINDOW_S / 2), bisect.bisect_right(ts, b + ENVELOPE_WINDOW_S / 2)
        if lo >= hi:
            return {"available": False, "n_actuator": len(act)}
        pts.append(min(act[lo:hi], key=off))
    pts.append(j)
    seg = []
    for a, b in zip(pts, pts[1:]):
        dh, dt = b["t_monotonic"] - a["t_monotonic"], (b["target_time_usec"] - a["target_time_usec"]) / 1e6
        if not (dh > 0 and dt > 0):
            return {"available": False, "n_actuator": len(act)}
        seg.append(dh / dt)
    return {"available": True, "n_actuator": len(act), "host_elapsed_s": host_s, "target_elapsed_s": tgt_s,
            "ratio": host_s / tgt_s, "segment_s": SEGMENT_S, "segment_ratios": seg}


def host_clock_record(events_path, bracket_path=None):
    """The post-run rate record: the actuator-stream estimate from events.jsonl and (plan 49.14 review r1) the
    bracket measurement from the run's host_clock_bracket.json (default: next to events.jsonl)."""
    from pathlib import Path
    from common_pil.events import load_event_log
    log = load_event_log(events_path)
    hdr = log.header or {}
    bracket_path = Path(bracket_path) if bracket_path is not None else Path(events_path).parent / BRACKET_FILE
    return {"metrics_version": RATE_METRICS_VERSION, "clock": hdr.get("clock"), "header_version": hdr.get("host_clock_version"),
            "events_sha256": log.source_sha256,
            "max_abs_ratio_error": MAX_ABS_RATIO_ERROR, **events_ratio(log.events),
            "bracket": bracket_record(bracket_path)}


def _is_sha256(x):
    return isinstance(x, str) and len(x) == 64 and all(c in "0123456789abcdef" for c in x)


def bracket_binding_errors(manifest):
    """Review r2: an available bracket must be bound exactly once in the manifest's source_artifacts, by its hash."""
    hc = ((manifest.get("experiment") or {}).get("platform") or {}).get("host_clock") or {}
    br = hc.get("bracket") or {}
    if br.get("available") is not True:
        return []
    arts = [a for a in manifest.get("source_artifacts") or [] if isinstance(a, dict) and a.get("name") == BRACKET_FILE]
    if len(arts) != 1 or not _is_sha256(br.get("sha256")) or arts[0].get("sha256") != br.get("sha256"):
        return [f"platform.host_clock.bracket is not bound exactly once in source_artifacts ({BRACKET_FILE})"]
    return []


def bracket_sample(host, popen=subprocess.Popen):
    """One minimum-round-trip (host raw, Pi CLOCK_MONOTONIC) sample; never raises (an error is recorded instead)."""
    pc = None
    try:
        pc = PiClock(host, popen=popen)
        h, p, rtt = best_sample(pc.read)
        return {"host_raw_s": h, "pi_s": p, "rtt_s": rtt, "utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())}
    except Exception as exc:  # an unreachable Pi is a missing measurement, never a pass
        return {"error": f"{type(exc).__name__}: {exc}"}
    finally:
        if pc is not None:
            try:
                pc.close()
            except Exception:
                pass


def write_bracket(path, pre, post):
    import json
    from pathlib import Path
    Path(path).write_text(json.dumps({"version": RATE_METRICS_VERSION, "pi_clock": "CLOCK_MONOTONIC",
                                      "pre": pre, "post": post}, indent=2, sort_keys=True) + "\n")


def bracket_record(path):
    """Rate between the pre-run and post-run samples of host_clock_bracket.json; fails closed (available False)."""
    import hashlib
    import json
    try:
        raw = path.read_bytes()
        d = json.loads(raw)
    except (OSError, ValueError) as exc:
        return {"available": False, "error": f"{type(exc).__name__}"}
    rec = {"available": False, "sha256": hashlib.sha256(raw).hexdigest()}
    try:
        pre, post = d["pre"], d["post"]
        vals = [pre["host_raw_s"], pre["pi_s"], pre["rtt_s"], post["host_raw_s"], post["pi_s"], post["rtt_s"]]
    except (KeyError, TypeError):
        return {**rec, "error": "incomplete bracket samples"}
    if d.get("version") != RATE_METRICS_VERSION or not all(_num(v) for v in vals):
        return {**rec, "error": "malformed bracket samples"}
    host_s, pi_s = post["host_raw_s"] - pre["host_raw_s"], post["pi_s"] - pre["pi_s"]
    rtt = [pre["rtt_s"], post["rtt_s"]]
    if not (host_s > 0 and pi_s > 0 and min(rtt) >= 0):
        return {**rec, "error": "bracket samples are not increasing"}
    return {**rec, "available": True, "host_elapsed_s": host_s, "pi_elapsed_s": pi_s, "ratio": host_s / pi_s,
            "rtt_s": rtt}


def host_clock_blockers(rec):
    """Retryable rejections (a wrong host clock invalidates this run only); fails closed on a malformed record."""
    if not isinstance(rec, dict) or rec.get("metrics_version") != RATE_METRICS_VERSION:
        return ["host clock rate record unavailable"]
    if rec.get("clock") != CLOCK_ID_RAW or rec.get("header_version") != HOSTCLOCK_VERSION:
        return [f"host plant clock is {rec.get('clock')!r} ({rec.get('header_version')!r}), not {CLOCK_ID_RAW} "
                f"({HOSTCLOCK_VERSION})"]
    if rec.get("available") is not True or not (rec.get("target_elapsed_s") or 0) >= MIN_ACTUATOR_SPAN_S:
        return ["host clock rate could not be measured from the run's actuator stream"]
    if not ratio_ok(rec.get("ratio")):
        return [f"host clock rate {rec.get('ratio')} vs the PX4 clock is outside 1 +- {MAX_ABS_RATIO_ERROR}"]
    seg = rec.get("segment_ratios")
    if rec.get("segment_s") != SEGMENT_S or not (isinstance(seg, list) and len(seg) >= MIN_SEGMENTS):
        return ["host clock rate segments unavailable"]
    bad = [x for x in seg if not ratio_ok(x)]
    if bad:
        return [f"host clock rate segment {bad[0]} vs the PX4 clock is outside 1 +- {MAX_ABS_RATIO_ERROR} "
                f"({len(bad)} of {len(seg)} {SEGMENT_S:g}-s segments)"]
    br = rec.get("bracket")
    if not isinstance(br, dict) or br.get("available") is not True:
        return ["host clock rate bracket measurement unavailable"]
    if not _is_sha256(br.get("sha256")):  # review r2: an available bracket names the file it came from
        return ["host clock rate bracket is not bound to its samples file"]
    if not (_num(br.get("pi_elapsed_s")) and br["pi_elapsed_s"] >= BRACKET_MIN_SPAN_S):
        return ["host clock rate bracket spans too little of the run"]
    rtt = br.get("rtt_s")
    if not (isinstance(rtt, list) and len(rtt) == 2 and all(_num(x) and 0 <= x <= BRACKET_MAX_RTT_S for x in rtt)):
        return [f"host clock rate bracket round trip {rtt} exceeds {BRACKET_MAX_RTT_S} s"]
    if not ratio_ok(br.get("ratio")):
        return [f"host clock rate bracket {br.get('ratio')} vs the Pi clock is outside 1 +- {MAX_ABS_RATIO_ERROR}"]
    return []


# ---------------------------------------------------------------- GO alignment (review r2)

# The host window starts when the host reads READY; the Pi's GO (co-runner start; C0: the supervisor's own GO) follows
# READY on the Pi. Pi-side coverage gates are GO-relative, so a late GO must be bounded against READY explicitly: with
# GO at most 5 s after READY the workload is running well before the 20-s warm-up ends, and the 8-s stop grace still
# leaves >= 3 s past GO+300 (minus at most 0.6 s of gated window error).
MAX_GO_AFTER_READY_S = 5.0


def _num(x):
    try:
        return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)
    except OverflowError:  # review r4: a huge JSON integer is malformed, not a crash
        return False


def _go_reference(tr, t_go):
    """The Pi-side window reference the host window must match. mb-11 (plan 49.12): the L2 observer's GO (itself the
    co-runner's GO, or the supervisor's for C0). Plan 41.10 (board designs, no observer): the co-runner's GO when a
    co-runner ran, else the supervisor's t_go (C0). A run that has an observer block always uses it, so mb-11 records
    are unchanged."""
    if isinstance(tr.get("l2_observer"), dict):
        return tr["l2_observer"].get("go_monotonic_s")
    if tr.get("l2_observer") is not None:
        return None  # malformed observer block: fail closed
    co = tr.get("co_runner")
    if co is None:
        return t_go  # no co-runner (C0): the supervisor's own GO
    if not isinstance(co, dict):
        return None
    return co.get("go_monotonic_s")  # review r1: a co-runner block must carry its own GO (missing -> unavailable)


def go_alignment(target_result):
    """Pi-clock READY and the GO references every Pi-side window uses (all CLOCK_MONOTONIC on the Pi): the co-runner's /
    L2 observer's GO and the supervisor's t_go (PMU probe, perf window), and the latest of them after READY."""
    tr = target_result if isinstance(target_result, dict) else {}
    ready = tr.get("ready_monotonic_s")
    t_go = tr.get("t_go_monotonic_s")
    go = _go_reference(tr, t_go)
    ok = all(_num(x) for x in (ready, go, t_go))
    return {"ready_monotonic_s": ready, "go_monotonic_s": go, "t_go_monotonic_s": t_go,
            "go_after_ready_s": (min(go, t_go) - ready) if ok else None,
            "last_go_after_ready_s": (max(go, t_go) - ready) if ok else None,
            "max_go_after_ready_s": MAX_GO_AFTER_READY_S}


def go_alignment_blockers(rec):
    """Retryable; fails closed on a malformed record (review r3)."""
    keys = ("ready_monotonic_s", "go_monotonic_s", "t_go_monotonic_s", "go_after_ready_s", "last_go_after_ready_s")
    if not isinstance(rec, dict) or not all(_num(rec.get(k)) for k in keys):
        return ["GO/READY alignment record unavailable"]
    # review r4: the derived offsets must be the ones the raw Pi timestamps give
    try:
        want = go_alignment({"ready_monotonic_s": rec["ready_monotonic_s"], "t_go_monotonic_s": rec["t_go_monotonic_s"],
                             "l2_observer": {"go_monotonic_s": rec["go_monotonic_s"]}})
        consistent = all(abs(want[k] - rec[k]) <= 1e-9 for k in ("go_after_ready_s", "last_go_after_ready_s")) \
            and rec.get("max_go_after_ready_s") == MAX_GO_AFTER_READY_S
    except (OverflowError, TypeError):
        consistent = False
    if not consistent:
        return ["GO/READY alignment record is inconsistent with its Pi timestamps"]
    first, last = rec["go_after_ready_s"], rec["last_go_after_ready_s"]
    if not 0.0 <= first <= last <= MAX_GO_AFTER_READY_S:
        return [f"Pi GO references came {first:.3f}-{last:.3f} s after READY (allowed 0 to {MAX_GO_AFTER_READY_S} s)"]
    return []
