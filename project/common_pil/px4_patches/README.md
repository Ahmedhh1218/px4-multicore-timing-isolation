# TASK-035 PX4 patches (Pi POSIX build only)

These patches are applied on top of the W1 source (`d6f12ad` + the common patches 0008/0010/0011 from
`stm32_qspi_board_port/weact/mini-h750/patches/`) to build the TASK-035 Pi profile `W1H` (`common_pil/pi_build_profiles.json`).
They are **not** part of the TASK-028 common-workload contract (`cw-1.2.0`, `common_pil/patch_audit.json`), which is
unchanged, and they do not touch the STM32 build.

| id | file | sha256 | touches | why |
|---|---|---|---|---|
| 0012 | `0012-posix-hrt-recursive-lock-across-callout.patch` | `32479d9d7eda3cd2cb9682e3ec636d5a98e615cdae33237c4a2751b50ad78e24` | `platforms/posix/src/px4/common/drv_hrt.cpp` only | The A1 M1 STOP (evidence/task035/mx1_m1_a1_stop_diagnosis_2026-09-28): the POSIX HRT released `_hrt_lock` around callouts, so a periodic entry re-armed during its own callout was inserted twice and the HRT thread spun with the lock held. Backport of the HRT-lock part of upstream PX4 `9b62a1701d` (recursive mutex held across the callout), the `drv_hrt.cpp` part of `a74f1da74c` (whole tick and `hrt_called()` under the lock), a checked mutex initialisation that aborts rather than continue, and a guard so a callout that re-arms its own periodic entry is entered once. NuttX builds do not compile this file (they use their own interrupt-context HRT). |

Apply exactly as W1 was built: clean `d6f12ad`, `git apply --recount` 0008, 0010, 0011, then 0012.
Host regression tests: `common_pil/test_hrt_patch_0012.py` (harness in `common_pil/hrt_harness/`).
