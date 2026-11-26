"""mb-metrics-1.0.0: loading, delivered-load accounting and correctness for MB1 logs (TASK-034).

Input is the `mb-events-1` JSON Lines file written by mb1 after a run. Times are the co-runner's own
CLOCK_MONOTONIC (Pi) and are never compared with host clocks. Every number in a manifest's co-runner block
is recomputable from this file plus mb1_spec.json.

"Stream bytes" are the bytes the triad kernel touches (3 arrays x 4 B per element). They are a kernel-visible
proxy for memory traffic, not a hardware-counted DRAM measurement: the Pi 4B exposes no unprivileged PMU.
"""
import hashlib
import json
import re
import statistics
from pathlib import Path

from common_pil.membw import reference

MB_SCHEMA = "mb-events-1"
MB_METRICS_VERSION = "mb-metrics-1.0.0"
BYTES_PER_ELEMENT = 12  # a[i] = b[i] + K*c[i]: three 4-byte operands touched per element


class MbLogError(ValueError):
    pass


class MbLog:
    def __init__(self, header, bins, checksums, footer, sha256):
        self.header, self.bins, self.checksums, self.footer, self.sha256 = header, bins, checksums, footer, sha256


def load_log(path):
    raw = Path(path).read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    lines = [ln for ln in raw.decode().splitlines() if ln.strip()]
    if len(lines) < 3:
        raise MbLogError("log needs a header, checksums and a footer")
    try:
        rows = [json.loads(ln) for ln in lines]
    except json.JSONDecodeError as exc:
        raise MbLogError(f"malformed JSON line: {exc}") from exc
    header, footer = rows[0], rows[-1]
    if header.get("kind") != "mb_header" or header.get("schema") != MB_SCHEMA:
        raise MbLogError("first line is not an mb-events-1 header")
    if footer.get("kind") != "mb_footer" or footer.get("clean_exit") is not True:
        raise MbLogError("log has no clean mb_footer (co-runner did not finish writing)")
    threads = header.get("threads")
    if not (type(threads) is int and 1 <= threads <= 8) or header.get("mode") not in ("bw", "cpu"):
        raise MbLogError("header threads/mode invalid")
    bins, checksums, seen = [], [], set()
    for r in rows[1:-1]:
        if r.get("kind") == "mb_checksum":
            if set(r) != {"kind", "t", "sum64", "xor32", "total_units"} or not all(
                    type(r[k]) is int and r[k] >= 0 for k in ("t", "sum64", "xor32", "total_units")):
                raise MbLogError("malformed mb_checksum record")
            checksums.append(r)
            continue
        if set(r) != {"t", "b", "units", "cpu_ns"} or any(type(v) is not int or isinstance(v, bool) or v < 0 for v in r.values()):
            raise MbLogError(f"malformed bin record {r}")
        if r["t"] >= threads or (r["t"], r["b"]) in seen:
            raise MbLogError("bin thread out of range or duplicated")
        seen.add((r["t"], r["b"]))
        bins.append(r)
    if sorted(c["t"] for c in checksums) != list(range(threads)):
        raise MbLogError("need exactly one checksum per thread")
    if footer.get("records") != len(bins):
        raise MbLogError("mb_footer.records disagrees with the number of bin records")
    return MbLog(header, bins, checksums, footer, sha)


def extract_metrics(log, spec):
    """Delivered load over the spec's analysis window (relative to the co-runner's T0)."""
    win = spec["analysis_window"]
    lo, hi = int(win["warmup_s"]), int(win["warmup_s"] + win["measure_s"])
    h = log.header
    covered = h["end_rel_ns"] >= hi * 10**9
    unit_bytes = BYTES_PER_ELEMENT * h["unit_elems"]
    per_thread = {t: {"units": 0, "cpu_ns": 0} for t in range(h["threads"])}
    series = {}
    for r in log.bins:
        if lo <= r["b"] < hi:
            per_thread[r["t"]]["units"] += r["units"]
            per_thread[r["t"]]["cpu_ns"] += r["cpu_ns"]
            series[r["b"]] = series.get(r["b"], 0) + r["units"]
    secs = hi - lo
    per_sec = [series.get(b, 0) * unit_bytes / 1e9 for b in range(lo, hi)]
    gbps = [per_thread[t]["units"] * unit_bytes / secs / 1e9 for t in sorted(per_thread)]
    cpu = [per_thread[t]["cpu_ns"] / 1e9 / secs for t in sorted(per_thread)]
    ordered = sorted(per_sec)
    return {
        "metrics_version": MB_METRICS_VERSION,
        "window": {"warmup_s": lo, "measure_s": secs, "covered": covered, "log_end_s": h["end_rel_ns"] / 1e9,
                   "stopped_early": bool(h["stopped_early"])},
        "stream_bandwidth_GBps": {"aggregate_mean": sum(gbps), "per_thread": gbps,
                                  "aggregate_min_1s": ordered[0], "aggregate_p05_1s": ordered[max(0, int(0.05 * len(ordered)) - 1)],
                                  "aggregate_cv_1s": statistics.pstdev(per_sec) / statistics.fmean(per_sec) if statistics.fmean(per_sec) else None,
                                  "basis": "bytes touched by the triad kernel (12 B per element); not hardware-counted DRAM traffic"},
        "cpu_demand": {"per_thread_fraction": cpu, "min_fraction": min(cpu), "mean_fraction": sum(cpu) / len(cpu),
                       "total_cores": sum(cpu)},
        "footprint": {"bytes_per_thread": h["footprint_bytes_per_thread"], "threads": h["threads"],
                      "total_bytes": h["footprint_bytes_per_thread"] * h["threads"], "vm_hwm_kb": h["vm_hwm_kb"],
                      "minor_faults_during_run": h["minor_faults_during_run"],
                      "major_faults_during_run": h["major_faults_during_run"]},
        "placement_reported_by_process": {k: h.get(k) for k in ("affinity", "policy", "nice", "online_cpus")},
    }


def verify_checksums(log, spec):
    """Recompute each thread's final array checksum independently and compare."""
    p = spec["params"]
    elems = p["ARRAY_ELEMS_BW"] if log.header["mode"] == "bw" else p["ARRAY_ELEMS_CPU"]
    if log.header["array_elems"] != elems:
        return {"threads_checked": 0, "mismatches": log.header["threads"], "detail": "array size differs from the spec"}
    bad = []
    for c in log.checksums:
        want = reference.triad_checksum(p, c["t"], elems)
        if (c["sum64"], c["xor32"]) != want or c["total_units"] == 0:
            bad.append(c["t"])
    return {"threads_checked": len(log.checksums), "mismatches": len(bad), "mismatched_threads": bad,
            "reference_impl_sha256": hashlib.sha256(Path(reference.__file__).read_bytes()).hexdigest()}


_SELFTEST = re.compile(r"^SELFTEST (cpu|bw) (\d+) (\d+) (\d+)$")
_CHASE = re.compile(r"^SELFTEST chase (l2|dram) (\d+)$")


def selftest_matches(lines, spec):
    """Compare `mb1 --selftest` output with the spec's golden values (which the reference produced)."""
    got_triad, got_chase = {}, {}
    for ln in lines:
        m = _SELFTEST.match(ln.strip())
        if m:
            got_triad[(m.group(1), int(m.group(2)))] = (int(m.group(3)), int(m.group(4)))
        m = _CHASE.match(ln.strip())
        if m:
            got_chase[m.group(1)] = int(m.group(2))
    g = spec["correctness"]["selftest"]
    want_triad = {(x["mode"], x["t"]): (x["sum64"], x["xor32"]) for x in g["triad"]}
    return got_triad == want_triad and got_chase == g["chase"]
