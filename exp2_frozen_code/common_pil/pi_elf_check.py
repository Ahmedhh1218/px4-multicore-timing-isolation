"""Read-only check of a built PX4 POSIX ELF for TASK-035 amendment A2 (run ON the Pi in ladder step L2; also runs on
the host). It never starts PX4 and writes nothing but its own JSON record.

It records the ELF identity and re-proves, for THIS binary, the facts the camera_trigger inert allowance rests on
(`armed_preflight.INERT_ALLOWANCES`; the W1 precedent is evidence/task035/pi_w1_binary_check_2026-09-24.json):
only the base no-I/O CameraInterface is compiled, no GPIO/PWM output symbols, no forbidden output-driver entry points,
the virtual `pwm_out_sim` backend present. It also checks that the ELF carries patch 0012 (the HRT-fix string) and not
the pinned d6f12ad HRT lock (its semaphore-init string).

    python3 -m common_pil.pi_elf_check --build ~/px4-build/task035-w1h-a2/build/scumaker_pilotpi_arm64 --out check.json
"""
import argparse
import datetime
import hashlib
import json
import re
import subprocess
import sys
from pathlib import Path

# W1's generated boardconfig (evidence/task035/pi_w1_binary_check_2026-09-24.json). Patch 0012 changes no configuration,
# so the W1H build's boardconfig must be byte-identical.
W1_BOARDCONFIG_SHA256 = "b2a109da296ed14da1d462663163a0a50b7548d536feeb989a666bcfb053f088"
HRT_FIX_MARKER = b"hrt mutex init failed"   # added by patch 0012 (drv_hrt.cpp hrt_init)
HRT_OLD_MARKER = b"SEM INIT FAIL: %s"        # the pinned d6f12ad drv_hrt.cpp hrt_init message, removed by 0012
FORBIDDEN_MAINS = ("pwm_out_main", "dshot_main", "px4io_main", "pca9685_pwm_out_main", "linux_pwm_out_main",
                   "tone_alarm_main")
FORBIDDEN_ARCH = ("px4_arch_gpiowrite", "px4_arch_configgpio", "up_pwm_trigger")
CAMERA_IO_CLASSES = ("CameraInterfaceGPIO", "CameraInterfacePWM", "CameraInterfaceSeagull")
BOARDCONFIG_KEYS = ("CONFIG_DRIVERS_CAMERA_TRIGGER", "CONFIG_DRIVERS_DSHOT", "CONFIG_DRIVERS_PCA9685_PWM_OUT",
                    "CONFIG_DRIVERS_PWM_OUT", "CONFIG_MODULES_SIMULATION_PWM_OUT_SIM",
                    "CONFIG_MODULES_SIMULATION_SIMULATOR_MAVLINK", "CONFIG_MODULES_SIMULATION_SIMULATOR_SIH")


def _nm(binary, demangle=False):
    cmd = ["nm", "-C", str(binary)] if demangle else ["nm", str(binary)]
    return subprocess.run(cmd, capture_output=True, text=True, check=True).stdout


def boardconfig_related(text):
    out = {}
    for key in BOARDCONFIG_KEYS:
        m = re.search(rf"^{key}=(\S+)$", text, re.M)
        out[key] = m.group(1) if m else ("not set" if re.search(rf"^# {key} is not set$", text, re.M) else "absent")
    return out


def check(build, nm=_nm, expected_boardconfig_sha256=W1_BOARDCONFIG_SHA256):
    build = Path(build)
    binary = build / "bin/px4"
    data = binary.read_bytes()
    symbols, demangled = nm(binary), nm(binary, demangle=True)
    defined = {ln.split()[-1] for ln in symbols.splitlines() if re.match(r"^[0-9a-f]+ [TtWw] ", ln)}
    camera_classes = sorted({m.group(1) for m in re.finditer(r"\b(CameraInterface\w*)::", demangled)})
    rec = {
        "kind": "task035_pi_elf_readonly_check",
        "collected_at_utc": datetime.datetime.now(datetime.timezone.utc).isoformat(),
        "binary_path": str(binary), "binary_bytes": len(data), "binary_sha256": hashlib.sha256(data).hexdigest(),
        "elf_header_ok": data[:4] == b"\x7fELF",
        "hrt_fix_marker_present": HRT_FIX_MARKER in data,
        "hrt_old_marker_absent": HRT_OLD_MARKER not in data,
        "camera_trigger_main_present": "camera_trigger_main" in defined,
        "camera_interface_classes": camera_classes,
        "camera_io_classes_present": [c for c in camera_classes if c.startswith(CAMERA_IO_CLASSES)],
        "arch_output_symbols_present": [s for s in FORBIDDEN_ARCH if s in defined],
        "forbidden_entry_points_present": [s for s in FORBIDDEN_MAINS if s in defined],
        "pwm_out_sim_main_present": "pwm_out_sim_main" in defined,
        "boardconfig_output_related": boardconfig_related((build / "boardconfig").read_text())
        if (build / "boardconfig").is_file() else None,
        "boardconfig_sha256": hashlib.sha256((build / "boardconfig").read_bytes()).hexdigest()
        if (build / "boardconfig").is_file() else None,
        "expected_boardconfig_sha256": expected_boardconfig_sha256,
        # rc 1 is the only proof that no PX4 runs; rc 0 = running; anything else = unknown (never idle)
        "pgrep_returncode": subprocess.run(["pgrep", "-x", "px4"], capture_output=True).returncode,
    }
    rec["px4_process_running"] = rec["pgrep_returncode"] != 1
    rec["passed"] = bool(rec["elf_header_ok"] and rec["hrt_fix_marker_present"] and rec["hrt_old_marker_absent"]
                         and rec["camera_trigger_main_present"] and not rec["camera_io_classes_present"]
                         and not rec["arch_output_symbols_present"] and not rec["forbidden_entry_points_present"]
                         and rec["pwm_out_sim_main_present"] and not rec["px4_process_running"]
                         and rec["boardconfig_sha256"] is not None
                         and rec["boardconfig_sha256"] == expected_boardconfig_sha256)
    return rec


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args(argv)
    if a.out.exists():
        raise SystemExit("refusing to overwrite an existing record")
    rec = check(a.build)
    a.out.write_text(json.dumps(rec, indent=1) + "\n")
    print(json.dumps({k: rec[k] for k in ("binary_sha256", "passed")}))
    return 0 if rec["passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
