#!/usr/bin/env python3
"""Pi-side lifecycle of one MB1 co-runner process (TASK-034). Stdlib only.

Same discipline as the CR1 lifecycle: one owned process in its own session, built natively and self-tested against
the independent reference before it may load the Pi, idle until GO, stopped by SIGTERM, teardown proven by exit
status, log footer and absence of surviving process group. Adds per-CPU busy accounting and a quiet-Pi gate,
because background system services (unattended-upgrades) were observed using most of a core on this Pi.
Also runnable as a script: `quiet` (gate) and `run` (configuration C-style solo runs are not used in TASK-034).
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
BUILD_FLAGS = ["-O3", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pthread"]
# Precaution, not a diagnosis: on 2026-09-21 the Pi hard-reset (no orderly shutdown logged) about 15 s into the first run that held
# all four cores at 100 %, shortly after a backlog of OS/kernel/firmware updates had been installed. The cause is UNRESOLVED
# (power, the updates, or something else); no condition therefore loads all four cores.
MAX_SAFE_THREADS = 3


def sha256_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_placement(name, path=None):
    reg = json.loads(Path(path or HERE / "mb_placements.json").read_text())
    if reg.get("placement_version") not in ("mbpl-1", "mbpl-2"):
        raise ValueError("unsupported placement registry")
    try:
        return reg["placements"][name]
    except KeyError:
        raise ValueError(f"unknown placement {name!r}") from None


def command_prefix(placement):
    prefix = []
    if placement["co_runner_nice"]:
        prefix += ["nice", "-n", str(placement["co_runner_nice"])]
    if placement["co_runner_cpus"]:
        prefix += ["taskset", "-c", placement["co_runner_cpus"]]
    if placement["co_runner_policy"] != "SCHED_OTHER":
        raise ValueError("only SCHED_OTHER is supported without privilege")
    return prefix


def px4_prefix(placement):
    return ["taskset", "-c", placement["px4_cpus"]] if placement["px4_cpus"] else []


def build(stage_dir):
    stage = Path(stage_dir)
    src, binary, record = stage / "mb1.c", stage / "mb1", stage / "mb1.build.json"
    src_sha = sha256_file(src)
    if binary.is_file() and record.is_file():
        rec = json.loads(record.read_text())
        if rec.get("source_sha256") == src_sha and rec.get("flags") == BUILD_FLAGS \
                and rec.get("binary_sha256") == sha256_file(binary):
            return rec
    tmp = stage / "mb1.tmp"
    subprocess.run(["gcc", *BUILD_FLAGS, "-o", str(tmp), str(src)], check=True, timeout=180)
    os.replace(tmp, binary)
    version = subprocess.run(["gcc", "--version"], capture_output=True, text=True).stdout.splitlines()[0]
    rec = {"source_sha256": src_sha, "binary_sha256": sha256_file(binary), "flags": BUILD_FLAGS, "compiler": version}
    record.write_text(json.dumps(rec, indent=2, sort_keys=True))
    return rec


def read_vcgencmd(arg):
    try:
        out = subprocess.run(["vcgencmd", arg], capture_output=True, text=True, timeout=3).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None
    return out.split("=", 1)[-1] if out else None


def cpu_frequency_state():
    base = Path("/sys/devices/system/cpu")

    def read(path):
        try:
            return Path(path).read_text().strip()
        except OSError:
            return None
    cpus = sorted((p for p in base.glob("cpu[0-9]*") if p.name[3:].isdigit()), key=lambda p: int(p.name[3:]))
    freqs = [read(c / "cpufreq/scaling_cur_freq") for c in cpus]
    return {"governor": read(base / "cpu0/cpufreq/scaling_governor"),
            "cpu_freq_khz": [int(f) if f and f.isdigit() else None for f in freqs]}


def read_psi(kind):
    try:
        line = Path(f"/proc/pressure/{kind}").read_text().splitlines()[0]
        return {k: float(v) for k, v in (kv.split("=") for kv in line.split()[1:]) if k.startswith("avg")}
    except (OSError, ValueError, IndexError):
        return None


def os_identity():
    """Kernel and libc identity: unattended upgrades may change the platform under a long campaign."""
    try:
        libc = subprocess.run(["getconf", "GNU_LIBC_VERSION"], capture_output=True, text=True, timeout=3).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        libc = None
    return {"kernel": os.uname().release, "libc": libc, "uptime_s": float(Path("/proc/uptime").read_text().split()[0])}


def platform_health():
    return {"throttled": read_vcgencmd("get_throttled"), "temp_c": read_vcgencmd("measure_temp"),
            **os_identity(),
            "monotonic_s": time.monotonic(), "loadavg": Path("/proc/loadavg").read_text().split()[:3],
            "psi_cpu": read_psi("cpu"), "psi_memory": read_psi("memory"),
            "mem_available_kb": _meminfo("MemAvailable"), **cpu_frequency_state()}


def _meminfo(key):
    for ln in Path("/proc/meminfo").read_text().splitlines():
        if ln.startswith(key + ":"):
            return int(ln.split()[1])
    return None


def per_cpu_stat():
    """{cpu: (busy_jiffies, total_jiffies)} for cpu0..N from /proc/stat."""
    out = {}
    for ln in Path("/proc/stat").read_text().splitlines():
        if ln.startswith("cpu") and ln[3:4].isdigit():
            f = [int(x) for x in ln.split()[1:]]
            total = sum(f[:8])
            out[int(ln.split()[0][3:])] = (total - f[3] - f[4], total)
    return out


def busy_fractions(before, after):
    return {c: ((after[c][0] - before[c][0]) / (after[c][1] - before[c][1])) if after[c][1] > before[c][1] else None
            for c in before}


def quiet_check(window_s=20.0, max_busy_fraction=0.02, max_load1=0.25):
    """Is the Pi idle enough to measure? Whole-SoC busy fraction over a window plus the 1-minute load average."""
    a = per_cpu_stat()
    time.sleep(window_s)
    b = per_cpu_stat()
    frac = busy_fractions(a, b)
    total_busy = sum(b[c][0] - a[c][0] for c in a)
    total = sum(b[c][1] - a[c][1] for c in a)
    overall = total_busy / total if total else 1.0
    load1 = float(Path("/proc/loadavg").read_text().split()[0])
    top = subprocess.run(["ps", "-eo", "pcpu,comm", "--sort=-pcpu"], capture_output=True, text=True).stdout.splitlines()[1:4]
    return {"window_s": window_s, "overall_busy_fraction": overall, "per_cpu_busy_fraction": frac, "load1": load1,
            "top_processes": [t.strip() for t in top], "quiet": overall <= max_busy_fraction and load1 <= max_load1}


def sample_thread_scheduling(pid):
    """Policy/nice/affinity of every thread of one process, from /proc (evidence of where PX4 actually runs)."""
    threads = []
    for task in sorted(Path(f"/proc/{pid}/task").iterdir(), key=lambda p: int(p.name)):
        try:
            stat = (task / "stat").read_text()
            status = (task / "status").read_text()
        except OSError:
            continue
        rest = stat[stat.rindex(")") + 2:].split()
        allowed = next((ln.split(":", 1)[1].strip() for ln in status.splitlines() if ln.startswith("Cpus_allowed_list")), None)
        threads.append({"policy": int(rest[38]), "nice": int(rest[16]), "priority": int(rest[15]), "cpus_allowed": allowed})
    summary = {}
    for t in threads:
        key = (t["policy"], t["nice"], t["cpus_allowed"])
        summary[key] = summary.get(key, 0) + 1
    return {"thread_count": len(threads),
            "groups": [{"policy": k[0], "nice": k[1], "cpus_allowed": k[2], "threads": n}
                       for k, n in sorted(summary.items(), key=lambda kv: str(kv[0]))]}


def selftest_matches(lines, spec):
    import re
    got_t, got_c = {}, {}
    for ln in lines:
        m = re.match(r"^SELFTEST (cpu|bw) (\d+) (\d+) (\d+)$", ln.strip())
        if m:
            got_t[(m.group(1), int(m.group(2)))] = (int(m.group(3)), int(m.group(4)))
        m = re.match(r"^SELFTEST chase (l2|dram) (\d+)$", ln.strip())
        if m:
            got_c[m.group(1)] = int(m.group(2))
    g = spec["correctness"]["selftest"]
    return got_t == {(x["mode"], x["t"]): (x["sum64"], x["xor32"]) for x in g["triad"]} and got_c == g["chase"]


class MbCoRunner:
    def __init__(self, stage_dir, run_dir, threads, duration_s, placement_name, mode, placement_registry="mb_placements.json"):
        self.stage, self.run_dir = Path(stage_dir).resolve(), Path(run_dir).resolve()
        if mode not in ("bw", "cpu"):
            raise ValueError("mode must be bw or cpu")
        self.threads, self.duration_s, self.mode, self.placement_name = threads, duration_s, mode, placement_name
        reg = self.stage / placement_registry
        if not reg.is_file():  # never fall back to another design version's registry
            raise ValueError(f"placement registry {placement_registry} is not staged")
        self.placement = load_placement(placement_name, reg)
        self.proc = None
        self.result = {"placement": placement_name, "mode": mode, "threads": threads, "ready": False, "started": False,
                       "clean_exit": False}
        self._lines = []

    def _readline(self, timeout_s):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if select.select([self.proc.stdout], [], [], 0.2)[0]:
                line = self.proc.stdout.readline()
                if line:
                    self._lines.append(line)
                    return line.strip()
                return None
            if self.proc.poll() is not None:
                return None
        raise TimeoutError("co-runner did not answer in time")

    def start(self):
        if not (1 <= self.threads <= MAX_SAFE_THREADS) or not (1 <= self.duration_s <= 3600):
            raise ValueError(f"threads 1..{MAX_SAFE_THREADS} (power-safety limit), duration 1..3600 s")
        self.run_dir.mkdir(parents=True, exist_ok=True)
        rec = build(self.stage)
        spec = json.loads((self.stage / "mb1_spec.json").read_text())
        st = subprocess.run([str(self.stage / "mb1"), "--selftest"], capture_output=True, text=True, timeout=120)
        ok = selftest_matches(st.stdout.splitlines(), spec) and st.returncode == 0
        self.result.update(build=rec, selftest_pass=bool(ok), spec_version=spec["spec_version"],
                           health_before=platform_health())
        if not ok:
            raise RuntimeError("MB1 self-test failed: binary does not compute the frozen function")
        log_path = self.run_dir / "mb_events.jsonl"
        argv = [*command_prefix(self.placement), str(self.stage / "mb1"), "--mode", self.mode, "--threads", str(self.threads),
                "--duration-s", str(self.duration_s), "--out", str(log_path)]
        self.result["argv"] = argv
        self.proc = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, bufsize=1, start_new_session=True)
        if self._readline(60) != "MB_READY":
            raise RuntimeError("co-runner never reported MB_READY")
        self.result["ready"] = True

    def go(self):
        self.proc.stdin.write("GO\n")
        self.proc.stdin.flush()
        line = self._readline(15)
        if not line or not line.startswith("MB_STARTED"):
            raise RuntimeError(f"co-runner did not start: {line!r}")
        self.result["started"] = True
        self.result["cpu_stat_before"] = per_cpu_stat()
        self.result["go_monotonic_s"] = time.monotonic()
        self.result["freq_samples_khz"] = []

    def sample_frequency(self):
        if self.result.get("started") and not self.result.get("stopped"):
            self.result["freq_samples_khz"].append(cpu_frequency_state()["cpu_freq_khz"])

    def stop(self):
        r = self.result
        if self.proc is None or r.get("stopped"):
            return r
        r["stopped"] = True
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGTERM)
        try:
            out, _ = self.proc.communicate(timeout=60)
            self._lines.append(out or "")
        except subprocess.TimeoutExpired:
            r["teardown_error"] = "co-runner ignored SIGTERM for 60 s"
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.proc.wait(timeout=5)
        r["health_after"] = platform_health()
        if r.get("cpu_stat_before"):
            before = {int(k): tuple(v) for k, v in r["cpu_stat_before"].items()}
            r["cpu_busy_fraction_per_cpu"] = busy_fractions(before, per_cpu_stat())
        r["returncode"] = self.proc.returncode
        try:
            os.killpg(self.proc.pid, 0)
            os.killpg(self.proc.pid, signal.SIGKILL)
            r["teardown_error"] = "co-runner process group survived exit"
        except ProcessLookupError:
            pass
        log_path = self.run_dir / "mb_events.jsonl"
        r["log_present"] = log_path.is_file()
        if r["log_present"]:
            r["log_sha256"] = sha256_file(log_path)
        r["stdout"] = "".join(self._lines)
        r["clean_exit"] = bool(r["returncode"] == 0 and r["log_present"] and "teardown_error" not in r and "MB_DONE" in r["stdout"])
        (self.run_dir / "co_runner_result.json").write_text(json.dumps(r, indent=2, sort_keys=True, default=str))
        return r


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    q = sub.add_parser("quiet")
    q.add_argument("--window", type=float, default=20.0)
    args = ap.parse_args()
    if args.cmd == "quiet":
        r = quiet_check(args.window)
        print(json.dumps(r))
        return 0 if r["quiet"] else 1
    return 2


if __name__ == "__main__":
    sys.exit(main())
