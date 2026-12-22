"""TASK-043 Experiment 10 (design mb-11, plan 49): host-side records and gates of the MemGuard module and of the per-run
L2-refill observer, recomputed from the raw files the Pi wrote (never from the Pi's own summaries).

- observer_block / observer_blockers (every mb-11 run, C0 included): mgcount's per-CPU cumulative counts on CPUs 2-3 in
  both counting domains (user = MemGuard's, all = memreg's), window aggregates over the frozen 20-300 s window, no
  multiplexing in any sample (time_running == time_enabled), and the per-second telemetry (throttle bits 0x0 and the ARM
  clock at the fixed 1.8 GHz in every sample, online CPUs 0-3, MemGuard module presence as the condition requires).
- memguard_block / memguard_blockers (MemGuard conditions only): module and helper identity against the pins, kernel
  identity unchanged across the run, load / limit read-backs exactly as designed (CPUs 0-1 always at the sentinel), the
  limit done promptly after GO, verified unload, no fatal state, taint recorded, and the regulation gate in MemGuard's own
  domain (plan 49.9): window user-mode refills per CPU at most factor x budget x N, N = window ms rounded up + 1.
"""
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SENTINEL = 1000000
# The module pins per target (plan 41.50): pi4 exactly as before (INSTALL.md / plan 49.2); imx8mp = the board build
# (evidence/task043/imx8mp/memguard/build_record.md), matching common_pil/memguard/task043-memguard-imx (test).
import sys  # noqa: E402
sys.path.insert(0, str(REPO))
from common_pil import targets  # noqa: E402
_PINS = {"pi4": ("e88bc35563c21bedcd6a4c3cb4912c6e650c4d321fe62316b97e7fa98ee195c4", "5.15.0-1114-raspi"),
         "imx8mp": ("5ead4185b7fbbac61b7a016c2ac6a1eee92caae5f667b241c992f371efd67d30", "6.6.36-lts-next-g178f765b443a")}
KO_SHA256, KREL = _PINS[targets.CURRENT["name"]]
REG_CPUS = (2, 3)
OBS_VERSION = "mg-obs-1"


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def helper_sha256():
    """The committed helper: the root-owned copy on the Pi must be byte-identical (INSTALL.md)."""
    return _sha(REPO / targets.source("common_pil/memguard/task043-memguard"))  # the target's variant (plan 41.50)


def mgcount_source_sha256():
    """The target's mgcount source (plan 41.63: the board variant differs only in its PMU path, Cortex-A53)."""
    return _sha(REPO / targets.source("common_pil/memguard/mgcount.c"))


class MgCountError(ValueError):
    pass


def parse_mgcount(text):
    """{"header", "t0_ns", "samples": [(i, t_ns, cpu, u, ue, ur, a, ae, ar)], "end"} from mgcount's output."""
    lines = [ln.split() for ln in text.splitlines() if ln.strip()]
    if len(lines) < 2 or lines[0][:2] != ["MGCOUNT", "1"] or lines[1][0] != "T0":
        raise MgCountError("mgcount header missing")
    out = {"cpus": lines[0][2], "interval_ms": int(lines[0][3]), "t0_ns": int(lines[1][1]), "samples": [], "end": None}
    for f in lines[2:]:
        if out["end"] is not None:
            raise MgCountError("mgcount output continues after END")
        if f[0] == "S" and len(f) == 10:
            out["samples"].append(tuple(int(x) for x in f[1:]))
        elif f[0] == "END" and len(f) == 2:
            out["end"] = int(f[1])
        else:
            raise MgCountError(f"unexpected mgcount line: {' '.join(f)[:80]}")
    if out["end"] is None:  # review r1: a counter that died (read error, kill) never writes END
        raise MgCountError("mgcount END record missing (the counter did not end normally)")
    ncpu = len(out["cpus"].split(","))
    if len(out["samples"]) != out["end"] * ncpu or [s[0] for s in out["samples"][::ncpu]] != list(range(1, out["end"] + 1)):
        raise MgCountError("mgcount samples are not one per CPU per interval 1..END")
    return out


def window_counts(parsed, go_s, warmup_s=20.0, measure_s=280.0):
    """Per CPU: the counts between the last sample at or before the window start and the first at or after its end (the
    window is covered only if both exist), in both domains, with the span used and the multiplexing check."""
    lo_ns, hi_ns = int(round((go_s + warmup_s) * 1e9)), int(round((go_s + warmup_s + measure_s) * 1e9))
    per = {}
    for cpu in REG_CPUS:
        s = sorted((x for x in parsed["samples"] if x[2] == cpu), key=lambda x: x[1])
        before = [x for x in s if x[1] <= lo_ns]
        after = [x for x in s if x[1] >= hi_ns]
        mux = [x[0] for x in s if x[4] != x[5] or x[7] != x[8]]
        rec = {"samples": len(s), "multiplexed_samples": len(mux), "covered": bool(before and after)}
        if rec["covered"]:
            a, b = before[-1], after[0]
            rec.update(span_ms=(b[1] - a[1]) / 1e6, user=b[3] - a[3], all=b[6] - a[6],
                       start_offset_s=a[1] / 1e9 - go_s, end_offset_s=b[1] / 1e9 - go_s)
            gaps = [(y[1] - x[1]) / 1e6 for x, y in zip(s, s[1:])]
            rec["max_sample_gap_ms"] = max(gaps) if gaps else None
        per[str(cpu)] = rec
    return per


def parse_telemetry(text):
    rows = [json.loads(ln) for ln in text.splitlines() if ln.strip()]
    if not rows or rows[0].get("telemetry") != 1:
        raise ValueError("telemetry header missing")
    return [r for r in rows[1:] if "i" in r], rows[-1].get("end") is True


def _throttled(v):
    try:
        return int(str(v), 16)
    except (TypeError, ValueError):
        return None


def telemetry_summary(samples, go_s, expected_hz, warmup_s=20.0, measure_s=280.0):
    lo, hi = go_s + warmup_s, go_s + warmup_s + measure_s
    w = [s for s in samples if lo <= s["t"] <= hi]
    thr = [_throttled(s.get("throttled")) for s in w]
    hz = []
    for s in w:
        try:
            hz.append(int(s.get("arm_hz")))
        except (TypeError, ValueError):
            hz.append(None)
    temps = []
    for s in w:
        try:
            temps.append(float(str(s.get("temp")).rstrip("'C")))
        except (TypeError, ValueError):
            temps.append(None)
    return {"samples_in_window": len(w), "expected_samples": int(measure_s) - 1,
            "throttle_nonzero": sum(1 for t in thr if t is None or t != 0),
            "clock_off": sum(1 for h in hz if h is None or abs(h - expected_hz) > 0.01 * expected_hz),
            "arm_hz_min": min((h for h in hz if h is not None), default=None),
            "temp_c_max": max((t for t in temps if t is not None), default=None),
            "online_not_0_3": sum(1 for s in w if s.get("online") != "0-3"),
            "module_loaded_samples": sum(1 for s in w if s.get("module_loaded")),
            "max_gap_s": max((b["t"] - a["t"] for a, b in zip(w, w[1:])), default=None)}


def observer_block(target_result, obs_dir, go_s, expected_hz, warmup_s=20.0, measure_s=280.0):
    """Manifest record of the observer (platform.l2_observer), every number recomputed from the two raw files."""
    obs_dir = Path(obs_dir)
    rec = {"version": OBS_VERSION, "pi_record": (target_result or {}).get("l2_observer"), "go_monotonic_s": go_s}
    cnt, tel = obs_dir / "mgcount.txt", obs_dir / "telemetry.jsonl"
    rec["mgcount_sha256"] = _sha(cnt) if cnt.is_file() else None
    rec["telemetry_sha256"] = _sha(tel) if tel.is_file() else None
    try:
        parsed = parse_mgcount(cnt.read_text())
        rec["counts"] = window_counts(parsed, go_s, warmup_s, measure_s)
        rec["mgcount_interval_ms"] = parsed["interval_ms"]
        rec["mgcount_cpus"] = parsed["cpus"]
    except (OSError, MgCountError, ValueError, IndexError) as exc:
        rec["counts_error"] = str(exc)
    try:
        samples, ended = parse_telemetry(tel.read_text())
        rec["telemetry"] = telemetry_summary(samples, go_s, expected_hz, warmup_s, measure_s)
        rec["telemetry_ended"] = ended
    except (OSError, ValueError) as exc:
        rec["telemetry_error"] = str(exc)
    return rec


def observer_blockers(obs, memguard_condition, gates, has_co_runner):
    """Gates of the observer for every mb-11 run (plan 49.5/49.6/49.9). has_co_runner: the condition runs a co-runner,
    whose own GO must then anchor the window (review r2: a missing co-runner GO is a blocker, never skipped)."""
    b = []
    if not obs:
        return ["L2-refill observer record missing"]
    pi = obs.get("pi_record") or {}
    cgo, go = obs.get("co_runner_go_monotonic_s"), obs.get("go_monotonic_s")
    if not isinstance(go, (int, float)) or (has_co_runner and (not isinstance(cgo, (int, float)) or cgo != go)) \
            or (not has_co_runner and cgo is not None):
        b.append("observer GO reference missing or not the co-runner's GO")
    if pi.get("count_stop_error") or pi.get("telemetry_stop_error"):
        b.append("an observer process could not be stopped cleanly")
    if (pi.get("build") or {}).get("source_sha256") != mgcount_source_sha256():
        b.append("mgcount source differs from the committed mgcount.c")
    if obs.get("mgcount_sha256") is None or obs["mgcount_sha256"] != pi.get("mgcount_txt_sha256"):
        b.append("mgcount log missing or its hash differs from the Pi record")
    if obs.get("telemetry_sha256") is None or obs["telemetry_sha256"] != pi.get("telemetry_jsonl_sha256"):
        b.append("telemetry log missing or its hash differs from the Pi record")
    if pi.get("count_killed") or pi.get("telemetry_killed"):
        b.append("an observer process ignored SIGTERM")
    if pi.get("count_returncode") != 0 or pi.get("telemetry_returncode") != 0:
        b.append(f"an observer process failed (mgcount rc {pi.get('count_returncode')}, telemetry rc "
                 f"{pi.get('telemetry_returncode')})")
    if obs.get("telemetry") is not None and obs.get("telemetry_ended") is not True:
        b.append("telemetry log has no end record")
    if "counts_error" in obs or "counts" not in obs:
        b.append(f"mgcount log unreadable: {obs.get('counts_error')}")
    else:
        if obs.get("mgcount_cpus") != "2,3" or obs.get("mgcount_interval_ms") != 1000:
            b.append("mgcount did not count CPUs 2-3 at 1000 ms")
        for cpu, c in obs["counts"].items():
            if not c["covered"]:
                b.append(f"mgcount does not cover the 20-300 s window on CPU {cpu}")
            if c["multiplexed_samples"]:
                b.append(f"mgcount counters were multiplexed on CPU {cpu} ({c['multiplexed_samples']} samples)")
            if c.get("max_sample_gap_ms") is not None and c["max_sample_gap_ms"] > gates["sample_gap_ms_max"]:
                b.append(f"mgcount sample gap {c['max_sample_gap_ms']:.0f} ms on CPU {cpu} exceeds "
                         f"{gates['sample_gap_ms_max']} ms")
    t = obs.get("telemetry")
    if t is None:
        b.append(f"telemetry unreadable: {obs.get('telemetry_error')}")
    else:
        if t["samples_in_window"] < t["expected_samples"] - gates["telemetry_missing_samples_max"]:
            b.append(f"telemetry has {t['samples_in_window']} of {t['expected_samples']} window samples")
        if t["throttle_nonzero"]:
            b.append(f"throttle/under-voltage bits set (or unreadable) in {t['throttle_nonzero']} telemetry samples")
        if t["clock_off"]:
            b.append(f"ARM clock off the fixed clock (or unreadable) in {t['clock_off']} telemetry samples")
        if t["online_not_0_3"]:
            b.append(f"online CPUs differed from 0-3 in {t['online_not_0_3']} telemetry samples")
        if memguard_condition and t["module_loaded_samples"] != t["samples_in_window"]:
            b.append("MemGuard was not loaded in every window telemetry sample")
        if not memguard_condition and t["module_loaded_samples"]:
            b.append("the MemGuard module was loaded during a non-MemGuard run")
    return b


def memguard_block(pi_result):
    """Manifest record (co_runner.memguard) from the co-runner wrapper's own record; the gates re-check every field."""
    mg = dict((pi_result or {}).get("memguard") or {})
    calls = mg.pop("helper_calls", None) or []
    mg["helper_calls"] = [{k: c.get(k) for k in ("op", "args", "returncode", "monotonic_s")} for c in calls]
    mg["go_monotonic_s"] = (pi_result or {}).get("go_monotonic_s")
    return mg


KERNEL_FAULT = ("BUG:", "Oops", "Call trace", "soft lockup", "rcu_sched detected")  # case-sensitive, as the helper
IDENTITY_FIXED = ("release", "version", "cmdline", "config_sha256", "firmware_sha256", "bootloader_sha256",
                  "ko_sha256", "helper_sha256")


def memguard_blockers(mg, budget, gates, obs=None):
    """Gates of one MemGuard run (plan 49.5, 49.6, 49.9)."""
    b = []
    if not mg:
        return ["MemGuard record missing"]
    if mg.get("budget") != budget:
        b.append(f"MemGuard budget {mg.get('budget')} differs from the condition's {budget}")
    ib, ia = mg.get("identity_before") or {}, mg.get("identity_after") or {}
    if ib.get("release") != KREL:
        b.append(f"kernel {ib.get('release')} is not the module's {KREL}")
    if ib.get("ko_sha256") != KO_SHA256:
        b.append("the root-owned module differs from the pinned build")
    if ib.get("helper_sha256") != helper_sha256():
        b.append("the installed helper differs from the committed task043-memguard")
    if ib.get("module_loaded"):
        b.append("MemGuard was already loaded before the run")
    if targets.CURRENT["name"] != "pi4" and not (ib.get("config_sha256") and ia.get("config_sha256")):
        # plan 41.55 (board only; the Pi's frozen mb-11 gates are unchanged): the kernel config identity must be readable
        b.append("the kernel configuration identity (/proc/config.gz on the board) was not readable")
    if ib.get("online_cpus") != "0-3" or ia.get("online_cpus") != "0-3":
        b.append("online CPUs were not exactly 0-3 before and after the run")
    changed = [k for k in IDENTITY_FIXED if ib.get(k) != ia.get(k)]
    if changed:
        b.append(f"kernel/module identity changed during the run: {changed}")
    if ia.get("uptime_s") is not None and ib.get("uptime_s") is not None and ia["uptime_s"] < ib["uptime_s"]:
        b.append("the Pi rebooted during the run")
    sentinel = {"0": SENTINEL, "1": SENTINEL, "2": SENTINEL, "3": SENTINEL}
    if not mg.get("loaded") or mg.get("readback_load") != sentinel:
        b.append(f"load read-back differs from the sentinel on every CPU: {mg.get('readback_load')}")
    if budget != SENTINEL:
        want = {"0": SENTINEL, "1": SENTINEL, "2": budget, "3": budget}
        if not mg.get("limited") or mg.get("readback_limit") != want:
            b.append(f"limit read-back differs from CPUs 0-1 at the sentinel and 2-3 at {budget}: {mg.get('readback_limit')}")
    elif mg.get("limited"):
        b.append("the sentinel condition must not call limit")
    off = mg.get("limit_done_offset_s")
    if off is None or not 0.0 <= off <= gates["limit_offset_s_max"]:
        b.append(f"MemGuard limit finished {off} s after GO (allowed 0-{gates['limit_offset_s_max']} s)")
    if not mg.get("unloaded") or ia.get("module_loaded"):
        b.append("MemGuard was not verifiably unloaded")
    if mg.get("fatal"):
        b.append("MemGuard helper reported the module still loaded (fatal: campaign STOP)")
    if not mg.get("kmsg_ok") or not isinstance(mg.get("kmsg"), list):
        b.append("memguard kernel log was not read through the helper")
    elif any(t in ln for ln in mg["kmsg"] for t in KERNEL_FAULT):
        b.append("memguard kernel log shows a kernel fault line (campaign STOP)")
    if ib.get("tainted") is None or ia.get("tainted") is None:
        b.append("kernel taint was not recorded before and after")
    ops = [c.get("op") for c in mg.get("helper_calls") or []]
    bad_rc = [c.get("op") for c in mg.get("helper_calls") or [] if c.get("returncode") != 0]
    if bad_rc:
        b.append(f"helper calls failed: {bad_rc}")
    if ops[:2] != ["show", "load"] or "unload" not in ops:
        b.append(f"helper call sequence is not show, load, ..., unload: {ops}")
    if obs is not None and "counts" in obs and budget != SENTINEL:
        for cpu, c in obs["counts"].items():
            if not c.get("covered"):
                continue
            n = math.ceil(c["span_ms"]) + 1
            limit = gates["user_events_factor_max"] * budget * n
            if c["user"] > limit:
                b.append(f"CPU {cpu}: {c['user']} user-mode refills in the window exceed {gates['user_events_factor_max']}"
                         f" x {budget} x {n} (MemGuard regulation gate)")
    return b


def regulation_factor(obs, budget, domain):
    """Descriptive: window refills / (budget x N) per CPU in one domain ('user' or 'all')."""
    out = {}
    for cpu, c in ((obs or {}).get("counts") or {}).items():
        if c.get("covered"):
            out[cpu] = c[domain] / (budget * (math.ceil(c["span_ms"]) + 1))
    return out
