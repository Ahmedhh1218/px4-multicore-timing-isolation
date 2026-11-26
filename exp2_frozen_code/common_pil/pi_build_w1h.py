"""Build the TASK-035 amendment-A2 Pi profile W1H natively ON the Pi (ladder step L1). Never starts PX4.

W1H = the W1 recipe (evidence/TASK-028_PI_W1_BUILD.json, internal preparation notes)
plus patch 0012, in a NEW tree; the W1 tree is only read. Every step is checked, and the tool stops at the first failure:

  1. inputs: each patch and the board override hash as pinned below (paths relative to the staged repo)
  2. the Pi's W1 reference: its boardconfig and board file hash as recorded for W1
  3. fresh shared clone of --source at the pinned base, detached and clean (the target must not exist)
  4. submodules via common_pil.pi_prepare; gitlinks must equal W1's recorded ones
  5. `git apply --recount --check` then apply 0008, 0010, 0011, each touching exactly its recorded paths, and copy the
     board override over boards/scumaker/pilotpi/arm64.px4board (W1's board file = the committed override)
  6. that tree must BE W1: `git -C TARGET diff BASE | sha256sum` equals W1's recorded source digest
     (evidence/TASK-028_PI_STORAGE_ISOLATION.json, the build of the A1 binary a4148dbc)
  7. apply 0012 the same way; the W1H source digest is recorded with the same command (before the build)
  8. with --build: `make scumaker_pilotpi_arm64 -j2` inside the pinned build virtualenv (--venv; W1 and W0 were built
     in ~/px4-build/venv, W1 CMakeCache PYTHON_EXECUTABLE), with temperature/throttle sampled; then the interpreter
     CMake selected must be the venv's, the binary SHA-256 is recorded, the ELF must be non-lockstep, and the generated
     boardconfig byte-identical to W1's

  Before anything is cloned, the venv must be exactly the recorded one: Python 3.10.12, the recorded `pip freeze`
  SHA-256 (stdout of `<venv>/bin/python3 -m pip freeze`), and every module the PX4 build imports.

    python3 -m common_pil.pi_build_w1h --source ~/px4-build/task028-w1 --target ~/px4-build/task035-w1h-a2 \\
        --venv ~/px4-build/venv --record ~/px4-build/task035-w1h-a2-build.json [--build]
"""
import argparse
import datetime
import hashlib
import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

from common_pil import pi_prepare

REPO = Path(__file__).resolve().parent.parent
BASE = pi_prepare.BASE
PATCH_DIR = "stm32_qspi_board_port/weact/mini-h750/patches"
PATCHES = (  # (repo path, sha256, touched paths) -- 0008/0010/0011 as in common_pil/patch_audit.json and the W1 record
    (f"{PATCH_DIR}/0008-task027-battery-status-throttle.patch",
     "b718faafff7deeadf79ea6c6222b215957547bdca89a8f0d444af3976e614065",
     ("src/modules/mavlink/mavlink_receiver.cpp", "src/modules/mavlink/mavlink_receiver.h")),
    (f"{PATCH_DIR}/0010-task027-ekf2-selector-single-instance-fastpath.patch",
     "61ee10db12950433f35437378b6b893ad7dd91bb29cf7efebc110810c3c54528",
     ("src/modules/ekf2/EKF2.cpp", "src/modules/ekf2/EKF2Selector.cpp", "src/modules/ekf2/EKF2Selector.hpp")),
    (f"{PATCH_DIR}/0011-vehicle-imu-first-sample-bootstrap.patch",
     "3a96bdd02c8e2bc7306e0754dfbb627f8c5fb0e463cf092d0d6a1cdbe95f15ff",
     ("src/modules/sensors/vehicle_imu/VehicleIMU.cpp",)),
    ("common_pil/px4_patches/0012-posix-hrt-recursive-lock-across-callout.patch",
     "32479d9d7eda3cd2cb9682e3ec636d5a98e615cdae33237c4a2751b50ad78e24",
     ("platforms/posix/src/px4/common/drv_hrt.cpp",)),
)
# evidence/TASK-028_PI_STORAGE_ISOLATION.json: board_overlay_sha256 and candidate_source_diff_sha256 of the W1 build
# that produced the A1 binary a4148dbc (the earlier TASK-028_PI_W1_BUILD.json override aca14efc... predates it)
BOARD_OVERRIDE = ("common_pil/pi_arm64_hitl.px4board", "2151940120a8e2a7af054547f5667112fab435b40be7ab0469101a4e6c946d97")
W1_SOURCE_DIFF_SHA256 = "2c58ecd2e82a27a7233a54e673d4fef627c2b4240db07e6f3cc9cbbf1d37ae4c"
BOARD_FILE = "boards/scumaker/pilotpi/arm64.px4board"
BUILD_TARGET, BUILD_SUBDIR = "scumaker_pilotpi_arm64", "build/scumaker_pilotpi_arm64"
# evidence/TASK-028_PI_W1_BUILD.json "submodules" and evidence/task035/pi_w1_binary_check_2026-09-24.json
W1_SUBMODULES = {
    "src/modules/mavlink/mavlink": "33af200d25ec6f0925b49b1ba82bbf1294ea5f72",
    "src/modules/mavlink/mavlink/pymavlink": "fcaa2c7d25e3169dc66155929c338487941555e9",
    "src/drivers/gps/devices": "0b9695881bd1e8f830ab4538ab3acc0050019eba",
    "src/lib/events/libevents": "9ef591c447fe0386d698bf6fb9a6d27e43988ee4",
    "src/lib/heatshrink/heatshrink": "052e6de72f67f1777198bce98f3de62f7f3c16a0",
}
W1_BOARDCONFIG_SHA256 = "b2a109da296ed14da1d462663163a0a50b7548d536feeb989a666bcfb053f088"
# A full source tree plus build measured about 1.1 GB on the host; require about 3x before cloning anything.
MIN_FREE_BYTES = 4 * 1024 ** 3
# Everything L1/L2 need on the Pi, staged by the existing hash-verified mechanism, e.g.
#   python3 -c "from common_pil.armed_matrix import stage; from common_pil import pi_build_w1h as b; \
#               print(stage.stage_on_pi('<commit>', b.L1_STAGE_FILES))"
# (git archive of exactly these files -> tar -x on the Pi -> remote sha256sum must equal the archive's).
L1_STAGE_FILES = ("common_pil/__init__.py", "common_pil/pi_build_w1h.py", "common_pil/pi_prepare.py",
                  "common_pil/pi_elf_check.py", BOARD_OVERRIDE[0], *(rel for rel, _, _ in PATCHES))


# The build virtualenv W1/W0 were built in, as recorded read-only on the Pi on 2026-09-28 (L1 attempt-1 handoff).
VENV_PYTHON_VERSION = "3.10.12"
VENV_FREEZE_SHA256 = "1b3dff4a0f179949db4523494ac1b454baf99df118d71802c609aa34891bc69c"
# kconfiglib/menuconfig: cmake/kconfig.cmake (attempt 1 failed exactly here); em (empy), genmsg (pyros-genmsg),
# jinja2, jsonschema, yaml: PX4's message, parameter and ROMFS generators.
VENV_REQUIRED_IMPORTS = ("kconfiglib", "menuconfig", "em", "genmsg", "jinja2", "jsonschema", "yaml")


class BuildStop(RuntimeError):
    pass


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git(path, *args, **kw):
    return subprocess.run(["git", "-C", str(path), *args], check=True, capture_output=True, text=True, **kw).stdout


def verify_inputs(repo=REPO):
    for rel, want, _ in PATCHES:
        if sha256(repo / rel) != want:
            raise BuildStop(f"input hash mismatch: {rel}")
    if sha256(repo / BOARD_OVERRIDE[0]) != BOARD_OVERRIDE[1]:
        raise BuildStop(f"input hash mismatch: {BOARD_OVERRIDE[0]}")
    return {rel: want for rel, want, _ in PATCHES} | {BOARD_OVERRIDE[0]: BOARD_OVERRIDE[1]}


def venv_python(venv):
    return Path(venv).resolve() / "bin" / "python3"   # the venv dir resolved; bin/python3 itself is a symlink, kept


def verify_venv(venv, run=subprocess.run):
    """The build virtualenv must be exactly the recorded one before anything is cloned."""
    py = venv_python(venv)
    if any(ch.isspace() or ch in "\"'$`\\;" for ch in str(py)):   # PX4's Makefile passes it to CMake unquoted
        raise BuildStop(f"venv path {str(py)!r} contains whitespace or shell metacharacters")
    if not py.exists():
        raise BuildStop(f"no build virtualenv interpreter at {py}")
    rec = {"python": str(py)}
    version = run([str(py), "-c", "import sys; print('.'.join(map(str, sys.version_info[:3])))"],
                  capture_output=True, text=True, timeout=60)
    rec["python_version"] = version.stdout.strip()
    if version.returncode != 0 or rec["python_version"] != VENV_PYTHON_VERSION:
        raise BuildStop(f"venv Python is {rec['python_version']!r}, expected {VENV_PYTHON_VERSION}")
    freeze = run([str(py), "-m", "pip", "freeze"], capture_output=True, timeout=120)
    rec["pip_freeze_sha256"] = hashlib.sha256(freeze.stdout).hexdigest()
    rec["pip_freeze_lines"] = len(freeze.stdout.splitlines())
    if freeze.returncode != 0 or rec["pip_freeze_sha256"] != VENV_FREEZE_SHA256:
        raise BuildStop(f"venv pip freeze SHA-256 {rec['pip_freeze_sha256']} != recorded {VENV_FREEZE_SHA256}")
    imports = run([str(py), "-c", "import " + ", ".join(VENV_REQUIRED_IMPORTS)], capture_output=True, text=True,
                  timeout=60)
    if imports.returncode != 0:
        raise BuildStop(f"venv cannot import the build modules: {imports.stderr.strip()[-300:]}")
    rec["imports_ok"] = list(VENV_REQUIRED_IMPORTS)
    return rec


def build_env(venv, base=None):
    """The environment `make` runs in: the venv's bin first on PATH, as `source venv/bin/activate` would set it."""
    env = dict(os.environ if base is None else base)
    env.pop("PYTHONHOME", None)
    env["VIRTUAL_ENV"] = str(Path(venv).resolve())
    # PX4's Makefile passes an ambient PYTHON_EXECUTABLE straight to CMake (-DPYTHON_EXECUTABLE), overriding PATH:
    # pin it to the venv's interpreter so nothing in the calling environment can select another one.
    env["PYTHON_EXECUTABLE"] = str(venv_python(venv))
    env["PATH"] = f"{Path(venv).resolve() / 'bin'}:{env.get('PATH', '')}"
    return env


def cmake_python(cache_text):
    for line in cache_text.splitlines():
        if line.startswith("PYTHON_EXECUTABLE:FILEPATH="):
            return line.split("=", 1)[1]
    return None


def patch_paths(text):
    return tuple(sorted(ln[len("+++ b/"):] for ln in text.splitlines() if ln.startswith("+++ b/")))


def _thermal():
    out = {"t_unix": time.time()}
    for key, cmd in (("temp", ["vcgencmd", "measure_temp"]), ("throttled", ["vcgencmd", "get_throttled"])):
        try:
            out[key] = subprocess.run(cmd, capture_output=True, text=True, timeout=5).stdout.strip()
        except (OSError, subprocess.TimeoutExpired) as e:
            out[key] = f"<{type(e).__name__}>"
    return out


def prepare_tree(source, target, repo=REPO, record=None):
    rec = record if record is not None else {}
    source, target = Path(source).resolve(), Path(target).resolve()
    rec["inputs_sha256"] = verify_inputs(repo)
    if target.exists():
        raise BuildStop("target exists; W1H is always built in a fresh tree")
    free = shutil.disk_usage(target.parent).free
    rec["free_bytes_before"] = free
    if free < MIN_FREE_BYTES:
        raise BuildStop(f"only {free / 1024 ** 3:.1f} GiB free under {target.parent}; need {MIN_FREE_BYTES / 1024 ** 3:.0f} GiB")
    ref_cfg = source / BUILD_SUBDIR / "boardconfig"
    rec["w1_reference"] = {"boardconfig_sha256": sha256(ref_cfg) if ref_cfg.is_file() else None,
                           "board_file_sha256": sha256(source / BOARD_FILE)}
    if rec["w1_reference"]["boardconfig_sha256"] != W1_BOARDCONFIG_SHA256:
        raise BuildStop("the source tree's built boardconfig is not W1's; it is not the W1 reference tree")
    if rec["w1_reference"]["board_file_sha256"] != BOARD_OVERRIDE[1]:
        raise BuildStop("the W1 tree's board file is not the committed override; the recipe is not reproduced")
    subprocess.run(["git", "clone", "--shared", "--no-checkout", "--quiet", str(source), str(target)], check=True)
    git(target, "checkout", "--quiet", "--detach", BASE)
    if git(target, "rev-parse", "HEAD").strip() != BASE or git(target, "status", "--porcelain").strip():
        raise BuildStop("target is not the clean pinned base")
    rec["submodules"] = pi_prepare.prepare(source, target)["submodules"]
    if rec["submodules"] != W1_SUBMODULES:
        raise BuildStop(f"submodule gitlinks differ from W1: {rec['submodules']}")
    applied = []

    def apply(rel, touches):
        patch = repo / rel
        if patch_paths(patch.read_text()) != tuple(sorted(touches)):
            raise BuildStop(f"{rel} touches unexpected paths")
        git(target, "apply", "--recount", "--check", str(patch))
        git(target, "apply", "--recount", str(patch))
        applied.append(rel)

    def digest():
        return hashlib.sha256(subprocess.run(["git", "-C", str(target), "diff", BASE], check=True,
                                             capture_output=True).stdout).hexdigest()
    for rel, _, touches in PATCHES[:3]:
        apply(rel, touches)
    shutil.copyfile(repo / BOARD_OVERRIDE[0], target / BOARD_FILE)
    rec["w1_source_diff_sha256"] = digest()
    if rec["w1_source_diff_sha256"] != W1_SOURCE_DIFF_SHA256:
        raise BuildStop("the tree before 0012 is not W1's recorded source")
    apply(PATCHES[3][0], PATCHES[3][2])
    rec["patches_applied"] = applied
    changed = sorted(ln[3:] for ln in git(target, "status", "--porcelain").splitlines())
    expected = sorted({p for _, _, t in PATCHES for p in t} | {BOARD_FILE})
    if changed != expected:
        raise BuildStop(f"changed files {changed} != expected {expected}")
    rec["source_diff"] = {"command": f"git -C TARGET diff {BASE} | sha256sum", "sha256": digest(), "files": changed}
    return rec


def build(target, rec, venv, jobs=2, sample_s=30.0):
    target = Path(target)
    samples, stop = [_thermal()], threading.Event()

    def sampler():
        while not stop.wait(sample_s):
            samples.append(_thermal())
    t = threading.Thread(target=sampler, daemon=True)
    t.start()
    t0 = time.monotonic()
    with open(target.parent / (target.name + "-make.log"), "w") as log:
        rc = subprocess.run(["make", BUILD_TARGET, f"-j{jobs}"], cwd=target, stdout=log, stderr=subprocess.STDOUT,
                            env=build_env(venv)).returncode
    stop.set()
    t.join()
    samples.append(_thermal())
    out = target / BUILD_SUBDIR
    cache = out / "CMakeCache.txt"
    rec["build"] = {"returncode": rc, "seconds": round(time.monotonic() - t0, 1), "thermal": samples,
                    "gcc": subprocess.run(["gcc", "--version"], capture_output=True, text=True).stdout.splitlines()[:1],
                    "cmake_python_executable": cmake_python(cache.read_text()) if cache.is_file() else None}
    if rc != 0:
        raise BuildStop(f"make failed ({rc})")
    if rec["build"]["cmake_python_executable"] != str(venv_python(venv)):
        raise BuildStop(f"CMake selected {rec['build']['cmake_python_executable']!r}, not the venv's {venv_python(venv)}")
    elf = (out / "bin/px4").read_bytes()
    rec["build"].update({"binary_sha256": hashlib.sha256(elf).hexdigest(), "binary_bytes": len(elf),
                         "boardconfig_sha256": sha256(out / "boardconfig"),
                         # the lockstep scheduler is linked only into lockstep builds (drv_hrt.cpp #if)
                         "lockstep_disabled": b"LockstepScheduler" not in elf})
    if rec["build"]["boardconfig_sha256"] != W1_BOARDCONFIG_SHA256:
        raise BuildStop("generated boardconfig differs from W1's")
    if not rec["build"]["lockstep_disabled"]:
        raise BuildStop("the ELF contains the lockstep scheduler")
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", type=Path, required=True)
    ap.add_argument("--target", type=Path, required=True)
    ap.add_argument("--record", type=Path, required=True)
    ap.add_argument("--venv", type=Path, required=True, help="the PX4 build virtualenv (W1/W0: ~/px4-build/venv)")
    ap.add_argument("--build", action="store_true")
    a = ap.parse_args(argv)
    if a.record.exists():
        raise SystemExit("refusing to overwrite an existing record")
    rc = subprocess.run(["pgrep", "-x", "px4"], capture_output=True).returncode
    if rc != 1:   # 1 is the only proof that no PX4 runs
        raise SystemExit(f"PX4 not proven absent (pgrep rc {rc}); the build window requires none")
    rec = {"kind": "task035_w1h_build", "base_commit": BASE, "started_utc": datetime.datetime.now(
        datetime.timezone.utc).isoformat(), "ok": False}
    try:
        rec["venv"] = verify_venv(a.venv)   # before anything is cloned
        prepare_tree(a.source, a.target, record=rec)
        if a.build:
            build(a.target, rec, a.venv)
        rec["ok"] = True
    except (BuildStop, subprocess.CalledProcessError, OSError, ValueError) as e:
        rec["stop"] = f"{type(e).__name__}: {e}"
    a.record.write_text(json.dumps(rec, indent=1) + "\n")
    print(json.dumps({k: rec.get(k) for k in ("ok", "stop", "source_diff")} | {
        "binary_sha256": (rec.get("build") or {}).get("binary_sha256")}, default=str))
    return 0 if rec["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
