"""Build and run the host-only HRT callout-queue harness (TASK-035 amendment A2).

Variants of the vendored pinned d6f12ad POSIX `drv_hrt.cpp`, all compiled against the same vendored queue code:
  pinned        : unmodified (the W1 binary's code)
  upstream_only : the HRT-lock part of upstream PX4 9b62a1701d alone (recursive mutex held across the callout)
  w11           : W1 patch 0012 applied with `git apply` (upstream HRT-lock part + the self-re-arm guard)

    python3 -m common_pil.hrt_harness.build [--stress-s 4]    # prints a JSON report
"""
import argparse
import hashlib
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
PINNED = HERE / "pinned_d6f12ad"
PATCH_0012 = REPO / "common_pil/px4_patches/0012-posix-hrt-recursive-lock-across-callout.patch"
DRV_REL = "platforms/posix/src/px4/common/drv_hrt.cpp"
VARIANTS = ("pinned", "upstream_only", "w11")
CASES = ("cross_thread", "self_periodic", "self_periodic_same_us", "self_oneshot", "self_delay",
         "cancel_in_callout", "reentry_other", "rearm_after_invoke", "self_rearm_then_cancel", "self_at_future",
         "self_at_past", "other_rearm_then_cancel", "cancel_during_callout")
# Expected queue_ok per (case, variant). False = the harness must see corruption, a spin or a lost entry.
EXPECTED = {
    "cross_thread": {"pinned": False, "upstream_only": True, "w11": True},
    "self_periodic": {"pinned": False, "upstream_only": False, "w11": True},
    "self_periodic_same_us": {"pinned": False, "upstream_only": False, "w11": True},
    "self_oneshot": {"pinned": True, "upstream_only": True, "w11": True},
    "self_delay": {"pinned": True, "upstream_only": True, "w11": True},
    "cancel_in_callout": {"pinned": True, "upstream_only": True, "w11": True},
    "reentry_other": {"pinned": True, "upstream_only": True, "w11": True},
    "rearm_after_invoke": {"pinned": True, "upstream_only": True, "w11": True},
    "self_rearm_then_cancel": {"pinned": True, "upstream_only": True, "w11": True},
    "self_at_future": {"pinned": True, "upstream_only": True, "w11": True},
    "self_at_past": {"pinned": True, "upstream_only": True, "w11": True},
    "other_rearm_then_cancel": {"pinned": True, "upstream_only": True, "w11": True},
    "cancel_during_callout": {"pinned": True, "upstream_only": True, "w11": True},
}
# A cross-thread hrt_cancel issued while the entry's callout runs must not return before the callout has returned
# (ScheduledWorkItem's destructor frees the object right after ScheduleClear). The pinned code lets it through.
EXPECTED_OVERLAP = {"cancel_during_callout": {"pinned": True, "upstream_only": False, "w11": False}}

# The HRT-lock hunks of upstream 9b62a1701d, restated against the pinned file (each must match exactly once).
UPSTREAM_LOCK_EDITS = [
    ("#include <semaphore.h>\n", "#include <semaphore.h>\n#include <pthread.h>\n"),
    ("static px4_sem_t \t_hrt_lock;\n", "static pthread_mutex_t\t_hrt_lock;\n"),
    ("\t// loop as the wait may be interrupted by a signal\n\tdo {} while (px4_sem_wait(&_hrt_lock) != 0);\n",
     "\tpthread_mutex_lock(&_hrt_lock);\n"),
    ("\tpx4_sem_post(&_hrt_lock);\n", "\tpthread_mutex_unlock(&_hrt_lock);\n"),
    ("\tint sem_ret = px4_sem_init(&_hrt_lock, 0, 1);\n\n\tif (sem_ret) {\n\t\tPX4_ERR(\"SEM INIT FAIL: %s\", strerror(errno));\n\t}\n",
     "\tpthread_mutexattr_t attr;\n\tpthread_mutexattr_init(&attr);\n\tpthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE);\n\n"
     "\tif (pthread_mutex_init(&_hrt_lock, &attr) != 0) {\n\t\tPX4_ERR(\"hrt mutex init failed: %s\", strerror(errno));\n\t}\n\n"
     "\tpthread_mutexattr_destroy(&attr);\n"),
    ("\t\t\t// Unlock so we don't deadlock in callback\n\t\t\thrt_unlock();\n", ""),
    ("\t\t\tcall->callout(call->arg);\n\n\t\t\thrt_lock();\n", "\t\t\tcall->callout(call->arg);\n"),
]


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def verify_vendored():
    """The vendored pinned files must hash as recorded (they are copies of d6f12ad blobs)."""
    problems = []
    for line in (PINNED / "SHA256SUMS").read_text().splitlines():
        want, name = line.split()
        if sha256(PINNED / name) != want:
            problems.append(name)
    return problems


def make_variant(name, work):
    """Return the path of this variant's drv_hrt.cpp inside `work`."""
    tree = Path(work) / name
    target = tree / DRV_REL
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(PINNED / "drv_hrt.cpp", target)
    if name == "upstream_only":
        src = target.read_text()
        for old, new in UPSTREAM_LOCK_EDITS:
            if src.count(old) != 1:
                raise RuntimeError(f"upstream edit does not match the pinned file once: {old[:50]!r}")
            src = src.replace(old, new)
        target.write_text(src)
    elif name == "w11":
        subprocess.run(["git", "apply", "--check", str(PATCH_0012)], cwd=tree, check=True)
        subprocess.run(["git", "apply", str(PATCH_0012)], cwd=tree, check=True)
    return target


def compile_driver(driver, variant, drv, out):
    defines = [f'-DHRT_SRC="{drv}"', f'-DHRT_VARIANT="{variant}"']
    if variant != "pinned":
        defines.append("-DHRT_LOCK_IS_MUTEX")
    cmd = ["g++", "-std=c++17", "-O2", "-g", "-Wall", "-Wno-unused-function", "-Wno-unused-variable",
           "-I", str(HERE / "stub"), "-I", str(PINNED), "-D__PX4_POSIX", *defines, str(HERE / driver),
           "-x", "c", str(PINNED / "queue.c"), str(PINNED / "sq_addafter.c"), str(PINNED / "sq_addlast.c"),
           "-x", "none", "-lpthread", "-o", str(out)]
    subprocess.run(cmd, check=True, capture_output=True, text=True)
    return out


def _run_json(cmd, timeout):
    p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    return json.loads(p.stdout.strip().splitlines()[-1])


def build_all(work):
    bins = {}
    for v in VARIANTS:
        drv = make_variant(v, work)
        bins[v] = {"cases": compile_driver("hrt_cases.cpp", v, drv, Path(work) / f"cases_{v}"),
                   "stress": compile_driver("hrt_stress.cpp", v, drv, Path(work) / f"stress_{v}"),
                   "drv_hrt_sha256": sha256(drv)}
    return bins


def run_cases(bins):
    return {v: {c: _run_json([str(bins[v]["cases"]), c], 10) for c in CASES} for v in VARIANTS}


def run_stress(bins, seconds, cpu_sets=("0", "0,1"), repeats=2):
    taskset = shutil.which("taskset")
    rows = []
    for v in VARIANTS:
        for cpus in cpu_sets:
            for i in range(repeats):
                cmd = ([taskset, "-c", cpus] if taskset else []) + [str(bins[v]["stress"]), str(seconds)]
                row = _run_json(cmd, seconds + 20)
                row.update({"cpus": cpus if taskset else "unpinned", "repeat": i + 1})
                rows.append(row)
    return rows


def report(stress_s=4.0):
    with tempfile.TemporaryDirectory(prefix="hrt_harness_") as work:
        bins = build_all(work)
        return {"vendored_problems": verify_vendored(), "patch_0012_sha256": sha256(PATCH_0012),
                "drv_hrt_sha256": {v: bins[v]["drv_hrt_sha256"] for v in VARIANTS},
                "cases": run_cases(bins), "stress": run_stress(bins, stress_s),
                "host": {"uname": " ".join(os.uname()), "cpus": os.cpu_count(),
                         "gxx": subprocess.run(["g++", "-dumpfullversion"], capture_output=True, text=True).stdout.strip()}}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--stress-s", type=float, default=4.0)
    print(json.dumps(report(ap.parse_args().stress_s), indent=1))


if __name__ == "__main__":
    main()
