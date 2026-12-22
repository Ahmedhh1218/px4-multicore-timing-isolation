"""PX4-core PMU probe summary (TASK-041, design mb-5; exploratory): Cortex-A72 PMU counts on PX4's cores 0-1.

These are CORE-WIDE counts (perf_event_open with pid = -1 on CPUs 0 and 1): they include PX4, which is the only
application on those cores, and the kernel, interrupt and network work that runs there. They are not per-process PX4
counts (review r1, finding 4); PX4's own per-task work-item durations come from its perf counters instead.

The probe log has one line per CPU per 1 s interval: `t_ms cpu cycles mem_access l2d_cache l2d_cache_refill bus_access`,
with t_ms counted from the probe's start, which is start_offset_s after GO. Intervals that lie entirely inside the
frozen 20-300 s window are averaged per CPU. Missing, short or malformed logs make `covered` false, which the mb-5
platform gate rejects (the probe is mandatory in every mb-5 run).
"""
import hashlib
from pathlib import Path

FIELDS = ("cycles", "mem_access", "l2d_cache", "l2d_cache_refill", "bus_access")
METRICS_VERSION = "pmu-metrics-1.0.0"


def summary(path, start_offset_s, source_sha256, returncode, warmup_s=20.0, measure_s=280.0):
    out = {"metrics_version": METRICS_VERSION, "present": False, "source_sha256": source_sha256,
           "probe_returncode": returncode, "start_offset_s": start_offset_s}
    if path is None or not Path(path).is_file() or start_offset_s is None:
        return out
    raw = Path(path).read_bytes()
    per_cpu, seen, malformed = {}, {}, 0
    for ln in raw.decode().splitlines():
        f = ln.split()
        if len(f) != 2 + len(FIELDS) or not all(x.isdigit() for x in f):
            malformed += 1
            continue
        cpu, t = int(f[1]), int(f[0])
        if t <= seen.get(cpu, -1):  # every CPU's intervals must be strictly increasing and unique (review r2, finding 3)
            malformed += 1
            continue
        seen[cpu] = t
        t_end = start_offset_s + int(f[0]) / 1000.0
        if t_end - 1.0 >= warmup_s and t_end <= warmup_s + measure_s:
            per_cpu.setdefault(int(f[1]), []).append([int(x) for x in f[2:]])
    out.update(present=True, log_sha256=hashlib.sha256(raw).hexdigest(),
               per_cpu_per_s={str(c): {"intervals": len(v), **{k: sum(r[i] for r in v) / len(v) for i, k in enumerate(FIELDS)}}
                              for c, v in sorted(per_cpu.items()) if v})
    out["malformed_or_duplicate_lines"] = malformed
    out["cpus"] = sorted(int(c) for c in seen)
    out["covered"] = (out["cpus"] == [0, 1] and malformed == 0 and set(out["per_cpu_per_s"]) == {"0", "1"}
                      and all(v["intervals"] >= measure_s - 2 for v in out["per_cpu_per_s"].values()))
    return out
