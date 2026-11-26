"""cr-metrics-1.0.0: loading, accounting and correctness for CR1 logs.

Input is the `cr-events-1` JSON Lines file written by cr1 after a run. Every
number in a manifest's co-runner block is recomputable from that file plus
cr1_spec.json, so a manifest can be replay-checked without hardware.

Times inside the log are integer nanoseconds relative to the co-runner's own
T0 on its own monotonic clock. They are never compared with host clocks.
"""
import gzip
import hashlib
import json
import re
from pathlib import Path
from concurrent.futures import ProcessPoolExecutor

from common_pil.co_runner import reference
from common_pil.metrics import distribution

CR_SCHEMA = "cr-events-1"
CR_METRICS_VERSION = "cr-metrics-1.0.0"
_HEX16 = re.compile(r"^[0-9a-f]{16}$")


class CrLogError(ValueError):
    pass


class CrLog:
    def __init__(self, header, jobs, footer, sha256):
        self.header, self.jobs, self.footer, self.sha256 = header, jobs, footer, sha256


def load_log(path):
    raw = Path(path).read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    text = gzip.decompress(raw).decode() if str(path).endswith(".gz") else raw.decode()
    lines = [ln for ln in text.splitlines() if ln.strip()]
    if len(lines) < 2:
        raise CrLogError("log needs a header and a footer")
    try:
        rows = [json.loads(ln) for ln in lines]
    except json.JSONDecodeError as exc:
        raise CrLogError(f"malformed JSON line: {exc}") from exc
    header, footer, jobs = rows[0], rows[-1], rows[1:-1]
    if header.get("kind") != "cr_header" or header.get("schema") != CR_SCHEMA:
        raise CrLogError("first line is not a cr-events-1 header")
    if footer.get("kind") != "cr_footer" or footer.get("clean_exit") is not True:
        raise CrLogError("log has no clean cr_footer (co-runner did not finish writing)")
    if footer.get("jobs_logged") != len(jobs):
        raise CrLogError("cr_footer.jobs_logged disagrees with the number of job records")
    workers, period = header.get("workers"), header.get("period_ns")
    if not (type(workers) is int and 1 <= workers <= 16 and type(period) is int and period > 0):
        raise CrLogError("header workers/period_ns invalid")
    seen = set()
    for r in jobs:
        if set(r) != {"w", "k", "s", "e", "c", "d"}:
            raise CrLogError(f"job record has unexpected fields: {sorted(r)}")
        if any(type(r[x]) is not int or isinstance(r[x], bool) for x in ("w", "k", "s", "e", "c")):
            raise CrLogError("job record fields must be integers")
        if not (0 <= r["w"] < workers) or r["k"] < 0:
            raise CrLogError("job worker/index out of range")
        if not isinstance(r["d"], str) or not _HEX16.match(r["d"]):
            raise CrLogError("job digest is not 16 hex characters")
        if (r["w"], r["k"]) in seen:
            raise CrLogError(f"duplicate job (w={r['w']}, k={r['k']})")
        seen.add((r["w"], r["k"]))
        release = r["k"] * period
        if not (r["s"] >= release and r["e"] >= r["s"] and r["c"] >= 0):
            raise CrLogError(f"job (w={r['w']}, k={r['k']}) has impossible timestamps")
    return CrLog(header, jobs, footer, sha)


def _ms(ns):
    return ns / 1e6


def extract_metrics(log, spec):
    """Accounting over the spec's analysis window (relative to T0)."""
    period = log.header["period_ns"]
    if period != spec["params"]["PERIOD_NS"]:
        raise CrLogError("log period differs from the frozen spec")
    win = spec["analysis_window"]
    lo, hi = int(win["warmup_s"] * 1e9), int((win["warmup_s"] + win["measure_s"]) * 1e9)
    covered = log.header["end_rel_ns"] >= hi
    k_lo, k_hi = -(-lo // period), -(-hi // period)
    released_per_worker = k_hi - k_lo
    workers = log.header["workers"]
    per_worker = []
    resp, execs, late, cpu, wait = [], [], [], [], []
    misses = 0
    for w in range(workers):
        mine = [r for r in log.jobs if r["w"] == w and k_lo <= r["k"] < k_hi]
        wm = 0
        for r in mine:
            release = r["k"] * period
            response = r["e"] - release
            resp.append(_ms(response)); execs.append(_ms(r["e"] - r["s"]))
            late.append(_ms(r["s"] - release)); cpu.append(_ms(r["c"]))
            wait.append(_ms(max(0, (r["e"] - r["s"]) - r["c"])))
            if response > period:
                wm += 1
        misses += wm
        per_worker.append({"worker": w, "released": released_per_worker, "completed": len(mine),
                           "dropped": released_per_worker - len(mine), "deadline_misses": wm})
    released = released_per_worker * workers
    completed = sum(p["completed"] for p in per_worker)
    cpu_total_s = sum(cpu) / 1e3
    return {
        "metrics_version": CR_METRICS_VERSION,
        "window": {"warmup_s": win["warmup_s"], "measure_s": win["measure_s"], "covered": covered,
                   "log_end_s": log.header["end_rel_ns"] / 1e9, "stopped_early": bool(log.header["stopped_early"])},
        "accounting": {"released": released, "completed": completed, "dropped": released - completed,
                       "deadline_misses": misses,
                       "completion_fraction": completed / released if released else None,
                       "deadline_miss_fraction_of_released": (misses + released - completed) / released if released else None},
        "per_worker": per_worker,
        "response_time_ms": distribution(resp),
        "execution_time_ms": distribution(execs),
        "start_lateness_ms": distribution(late),
        "cpu_time_ms": distribution(cpu),
        "runnable_wait_ms": distribution(wait),
        "delivered_core_demand": cpu_total_s / win["measure_s"],
        "placement_reported_by_process": {k: log.header.get(k) for k in ("affinity", "policy", "nice", "online_cpus")},
    }


def _check(args):
    w, k, expected, params = args
    return (w, k, reference.job_digest(params, w, k) == expected)


def verify_correctness(log, spec, max_jobs=None, processes=None):
    """Independently recompute the specified sample of jobs and compare digests."""
    samp = spec["correctness"]["verification_sample"]
    chosen = [r for r in log.jobs if r["k"] < samp["first_jobs"] or r["k"] % samp["every_k"] == 0]
    chosen.sort(key=lambda r: (r["w"], r["k"]))
    if max_jobs is not None:
        chosen = chosen[:max_jobs]
    work = [(r["w"], r["k"], r["d"], spec["params"]) for r in chosen]
    if processes == 1 or len(work) < 8:
        results = [_check(x) for x in work]
    else:
        with ProcessPoolExecutor(max_workers=processes) as pool:
            results = list(pool.map(_check, work, chunksize=4))
    bad = [(w, k) for w, k, ok in results if not ok]
    return {"verified_jobs": len(results), "mismatches": len(bad),
            "mismatch_examples": [{"w": w, "k": k} for w, k in bad[:5]],
            "sampling": {"every_k": samp["every_k"], "first_jobs": samp["first_jobs"]},
            "min_verified_jobs": samp["min_verified_jobs"],
            "reference_impl_sha256": hashlib.sha256(Path(reference.__file__).read_bytes()).hexdigest()}
