"""mb1b-metrics-1.0.0: loading, delivered load, correctness and gates of the burst co-runner mb1b in PX4 runs
(TASK-043 Experiment 5, design mb-9; plan sections 16-26, 37.8, 38).

Input is the `mb-events-2` JSON Lines file written by mb1b. Every number of a manifest's burst co-runner block is
recomputable from this file, the frozen mb1_spec.json and reference_burst.py:
- stream throughput: stream sub-units x 128 Ki elements x 12 B over the frozen 20-300 s window (kernel-visible bytes,
  as MB1's `stream_bandwidth_GBps`, so mb-8's frontier code reads the same key);
- compute rate: compute sub-units per second over the same window (both threads summed), the compute family's input;
- the wall-time share of streaming (descriptive, plan 26).
The block seed of a run is a design rule: first 8 bytes of SHA-256('mb-9|<stage>|block<b>') big-endian (0 -> 1).
"""
import hashlib
import json
from pathlib import Path

from common_pil.membw import reference as mb1ref
from common_pil.membw import reference_burst as rb

MB_SCHEMA = "mb-events-2"
MB_VERSION = "mb-1b-1.0.0"
METRICS_VERSION = "mb1b-metrics-1.0.0"
BYTES_PER_ELEMENT = 12
SUB_ELEMS = 131072
STREAM_PERMILLE = 400
MIN_STREAM_UNITS_PER_THREAD = 64  # full coverage of the 96 MiB set, so both checksums are meaningful (plan 26)
BURST_CPU_DEMAND_MIN = 0.95       # unregulated BURST only (plan 17.9, 26)
_BIN_KEYS = {"t", "b", "stream_units", "compute_units", "cpu_ns", "stream_wall_ns", "compute_wall_ns"}
_SUM_KEYS = {"kind", "t", "stream_sum64", "stream_xor32", "compute_sum64", "compute_xor32", "total_stream_units",
             "total_compute_units"}


class BurstLogError(ValueError):
    pass


class BurstLog:
    def __init__(self, header, cycles, bins, checksums, footer, sha256):
        self.header, self.cycles, self.bins, self.checksums, self.footer, self.sha256 = \
            header, cycles, bins, checksums, footer, sha256


def block_seed(stage, block, namespace="mb-9"):
    """The burst schedule seed of a block. namespace = the design id (plan 44: mb-9b draws fresh sequences; mb-9 and the
    calibration keep 'mb-9')."""
    if namespace not in ("mb-9", "mb-9b", "mb-11"):  # mb-11 (Experiment 10): fresh sequences under mb-9b's rule
        raise ValueError(f"unknown burst seed namespace {namespace!r}")
    v = int.from_bytes(hashlib.sha256(f"{namespace}|{stage}|block{int(block)}".encode()).digest()[:8], "big")
    return v or 1


def load_log(path):
    raw = Path(path).read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    lines = [ln for ln in raw.decode().splitlines() if ln.strip()]
    if len(lines) < 4:
        raise BurstLogError("log needs a header, the cycle record, checksums and a footer")
    try:
        rows = [json.loads(ln) for ln in lines]
    except json.JSONDecodeError as exc:
        raise BurstLogError(f"malformed JSON line: {exc}") from exc
    header, cyc, footer = rows[0], rows[1], rows[-1]
    if header.get("kind") != "mb_header" or header.get("schema") != MB_SCHEMA or header.get("mode") != "burst":
        raise BurstLogError("first line is not an mb-events-2 burst header")
    if cyc.get("kind") != "mb_cycles" or not isinstance(cyc.get("cycle_starts_rel_us"), list):
        raise BurstLogError("second line is not the mb_cycles record")
    if footer.get("kind") != "mb_footer" or footer.get("clean_exit") is not True:
        raise BurstLogError("log has no clean mb_footer (co-runner did not finish writing)")
    threads = header.get("threads")
    if not (type(threads) is int and 1 <= threads <= 8):
        raise BurstLogError("header threads invalid")
    bins, sums, seen = [], [], set()
    for r in rows[2:-1]:
        if r.get("kind") == "mb_checksum":
            if set(r) != _SUM_KEYS or not all(type(r[k]) is int and r[k] >= 0 for k in _SUM_KEYS - {"kind"}):
                raise BurstLogError("malformed mb_checksum record")
            sums.append(r)
            continue
        if set(r) != _BIN_KEYS or any(type(v) is not int or isinstance(v, bool) or v < 0 for v in r.values()):
            raise BurstLogError(f"malformed bin record {r}")
        if r["t"] >= threads or (r["t"], r["b"]) in seen:
            raise BurstLogError("bin thread out of range or duplicated")
        seen.add((r["t"], r["b"]))
        bins.append(r)
    if sorted(c["t"] for c in sums) != list(range(threads)):
        raise BurstLogError("need exactly one checksum per thread")
    if footer.get("records") != len(bins):
        raise BurstLogError("mb_footer.records disagrees with the number of bin records")
    for c in sums:  # review r1: the per-thread totals must equal the bins (true in all 264 attempt-1 thread logs)
        if (c["total_stream_units"], c["total_compute_units"]) != (
                sum(b["stream_units"] for b in bins if b["t"] == c["t"]),
                sum(b["compute_units"] for b in bins if b["t"] == c["t"])):
            raise BurstLogError(f"thread {c['t']}: checksum-record totals differ from the sum of its bins")
    return BurstLog(header, cyc["cycle_starts_rel_us"], bins, sums, footer, sha)


def extract_metrics(log, window):
    """Delivered load over [warmup_s, warmup_s + measure_s) relative to mb1b's t0 (the MB1 start rule)."""
    lo, hi = int(window["warmup_s"]), int(window["warmup_s"] + window["measure_s"])
    h = log.header
    secs = hi - lo
    per = {t: {"s": 0, "c": 0, "cpu": 0, "sw": 0, "cw": 0, "secs": set(), "full": set()} for t in range(h["threads"])}
    for r in log.bins:
        if lo <= r["b"] < hi:
            p = per[r["t"]]
            p["s"] += r["stream_units"]
            p["c"] += r["compute_units"]
            p["cpu"] += r["cpu_ns"]
            p["sw"] += r["stream_wall_ns"]
            p["cw"] += r["compute_wall_ns"]
            p["secs"].add(r["b"])
            if r["stream_units"] > 0 and r["compute_units"] > 0:
                p["full"].add(r["b"])
    unit_bytes = BYTES_PER_ELEMENT * SUB_ELEMS
    gbps = [per[t]["s"] * unit_bytes / secs / 1e9 for t in sorted(per)]
    cpu = [per[t]["cpu"] / 1e9 / secs for t in sorted(per)]
    sw, cw = sum(p["sw"] for p in per.values()), sum(p["cw"] for p in per.values())
    return {
        "metrics_version": METRICS_VERSION,
        "window": {"warmup_s": lo, "measure_s": secs, "covered": h["end_rel_ns"] >= hi * 10 ** 9,
                   "log_end_s": h["end_rel_ns"] / 1e9, "stopped_early": bool(h["stopped_early"])},
        "stream_bandwidth_GBps": {"aggregate_mean": sum(gbps), "per_thread": gbps,
                                  "basis": "bytes touched by the triad kernel in stream sub-units (12 B per element)"},
        "compute_rate_units_per_s": {"aggregate_mean": sum(per[t]["c"] for t in per) / secs,
                                     "per_thread": [per[t]["c"] / secs for t in sorted(per)]},
        "cpu_demand": {"per_thread_fraction": cpu, "min_fraction": min(cpu), "mean_fraction": sum(cpu) / len(cpu),
                       "total_cores": sum(cpu)},
        "stream_wall_share_descriptive": sw / (sw + cw) if sw + cw else None,
        "seconds_with_stream_and_compute_per_thread": [len(per[t]["full"]) for t in sorted(per)],
        "total_stream_units_per_thread": [next(c["total_stream_units"] for c in log.checksums if c["t"] == t)
                                          for t in sorted(per)],
        "footprint": {"stream_elems_per_thread": h.get("stream_elems_per_thread"),
                      "compute_elems_per_thread": h.get("compute_elems_per_thread"), "vm_hwm_kb": h.get("vm_hwm_kb"),
                      "minor_faults_during_run": h.get("minor_faults_during_run"),
                      "major_faults_during_run": h.get("major_faults_during_run")},
        "placement_reported_by_process": {k: h.get(k) for k in ("affinity", "policy", "nice", "online_cpus")},
    }


def verify_checksums(log):
    """Each thread's final stream and compute checksums against reference_burst (independent of mb1b)."""
    bad = []
    for c in log.checksums:
        want = rb.checksums(c["t"])
        if any(c[k] != v for k, v in want.items()):
            bad.append(c["t"])
    return {"threads_checked": len(log.checksums), "mismatches": len(bad), "mismatched_threads": bad,
            "reference_impl_sha256": hashlib.sha256(Path(rb.__file__).read_bytes()).hexdigest()}


def cycle_identity(log):
    """The logged cycle sequence and phase equal reference_burst.cycles(seed, duration) exactly (plan 26)."""
    h = log.header
    try:
        phase, starts, _ = rb.cycles(h["seed"], h["duration_s"])
    except (KeyError, TypeError, ValueError):
        return False
    return log.cycles == starts and h.get("phase_us") == phase and h.get("cycles") == len(starts)


def header_errors(log, seed, duration_s, threads, placement):
    """Frozen arguments, geometry (mb1 spec) and placement (mb_placements_v2.json) of one PX4 run (plan 17.9, 37.8)."""
    h = log.header
    p = mb1ref.load_spec()["params"]
    errs = []
    if h.get("mb_version") != MB_VERSION or h.get("threads") != threads or h.get("duration_s") != duration_s:
        errs.append("burst header differs from the frozen run (version, threads or duration)")
    if h.get("seed") != seed:
        errs.append("burst seed differs from the block seed")
    if h.get("stream_permille") != STREAM_PERMILLE or h.get("sub_unit_elems") != SUB_ELEMS \
            or h.get("cycle_min_us") != rb.CYCLE_MIN_US or h.get("cycle_max_us") != rb.CYCLE_MAX_US:
        errs.append("burst header differs from the frozen arguments (stream share, sub-unit, cycle range)")
    if h.get("stream_elems_per_thread") != p["ARRAY_ELEMS_BW"] or h.get("compute_elems_per_thread") != p["ARRAY_ELEMS_CPU"]:
        errs.append("burst workload geometry differs from the frozen mb1 spec")
    want_cpus = sorted(int(x) for x in placement["co_runner_cpus"].split(",")) if placement.get("co_runner_cpus") else None
    if h.get("affinity") != want_cpus or h.get("policy") != placement["co_runner_policy"] \
            or h.get("nice") != placement["co_runner_nice"]:
        errs.append("burst co-runner placement differs from the declared placement (affinity, policy or nice)")
    if h.get("major_faults_during_run") != 0:
        errs.append("major faults during the run")
    if not cycle_identity(log):
        errs.append("burst cycle sequence or phase differs from reference_burst")
    return errs


def metric_errors(metrics, condition_is_unregulated_burst):
    """Window coverage and work in every second (plan 26); CPU demand only for the unregulated BURST condition."""
    errs = []
    w = metrics["window"]
    if not w["covered"]:
        errs.append("burst co-runner was not active over the whole analysis window")
    if any(n != w["measure_s"] for n in metrics["seconds_with_stream_and_compute_per_thread"]):
        errs.append("a second of the window has no stream or no compute work on some thread")
    if any(n < MIN_STREAM_UNITS_PER_THREAD for n in metrics["total_stream_units_per_thread"]):
        errs.append(f"a thread streamed fewer than {MIN_STREAM_UNITS_PER_THREAD} sub-units (the 96 MiB set not covered)")
    if condition_is_unregulated_burst and metrics["cpu_demand"]["min_fraction"] < BURST_CPU_DEMAND_MIN:
        errs.append(f"BURST CPU demand {metrics['cpu_demand']['min_fraction']:.3f} < {BURST_CPU_DEMAND_MIN}")
    return errs
