# TASK-035 amendment A2: host validation record (2026-09-28)

**Scope.** Host-only: WSL2 on the lab laptop, Linux 6.6.87.2-microsoft-standard-WSL2, x86_64, 8 CPUs, g++ 11.4. No Pi,
USB or STM32 contact. The A1 M1 STOP and the A1 raw roots were only read; their hash lists are in
`../a2_preserved_a1_attempts_2026-09-28/`.

## 1. Source and build identities

| Item | Identity |
|---|---|
| Base | PX4 `d6f12ad1c4f70ad3230afd7d86e971421e02fef4`, extracted by commit from the local checkout, whose uncommitted edits were never used |
| W1 source (0008 + 0010 + 0011 + override `21519401…`) | `git diff d6f12ad \| sha256sum` = `2c58ecd2e82a27a7233a54e673d4fef627c2b4240db07e6f3cc9cbbf1d37ae4c`. This **equals** W1's recorded digest in `evidence/TASK-028_PI_STORAGE_ISOLATION.json`, the build of the A1 binary `a4148dbc`. Reproduced by `common_pil/pi_build_w1h.py` (`test_pi_build_w1h.py::HostPreparation`). |
| Patch 0012 (final) | `common_pil/px4_patches/0012-posix-hrt-recursive-lock-across-callout.patch`, SHA-256 `32479d9d7eda3cd2cb9682e3ec636d5a98e615cdae33237c4a2751b50ad78e24` |
| W1H source (W1 + 0012) | `934b3a463fa7634a435b4f8851916cd0617b2d7cad9cc816424aa9190ced450b` (same command) |
| Submodules | mavlink `33af200d`, pymavlink `fcaa2c7d`, gps `0b969588`, libevents `9ef591c4`, heatshrink `052e6de7`: all equal to W1's record |
| Host SITL ELFs (`px4_sitl_nolockstep`, `CONFIG_BOARD_NOLOCKSTEP=y`) | W1 `6e3c1f698d5c99513f16a6d1ab68dcc418f528a56e3aec2308b66065710ab897`; W1.1 with the final 0012 `4b647b64e4302565fabe23f551c87dc1467acac73b51905acf5c62f578cd1c33`. The incremental rebuild recompiled only `drv_hrt.cpp`. `pi_elf_check`: HRT-fix marker absent in W1 and present in W1.1. |

The host SITL builds validate the HRT code path and the non-lockstep scheduler. They are not the Pi ELF: the Pi build,
its ELF check and a Pi soak are ladder steps L1-L3.

## 2. HRT harness (`hrt_harness_report.json`, `common_pil/test_hrt_patch_0012.py`)

- **Vendored files.** The pinned `drv_hrt.cpp`, `queue.c`, `sq_addafter.c`, `sq_addlast.c` and `queue.h` are
  byte-identical to the `d6f12ad` blobs (tested against `git show`).
- **Case matrix, 13 cases × {pinned, upstream_only, w11}.** All 39 queue-invariant outcomes and 3 overlap outcomes are
  as expected. The expected failures are also positive controls:
  - pinned fails `cross_thread`, `self_periodic` and `self_periodic_same_us`;
  - `upstream_only` fails both self-periodic cases;
  - W1.1 passes all 13, with invoke returning and the lock released;
  - `cancel_during_callout`: a cross-thread cancel returns mid-callout under pinned, and blocks under `upstream_only`
    and W1.1.
- **Threaded stress, 4 s × {CPU 0, CPUs 0-1} × 2.**
  - pinned: 4 of 4 faulted (lost entry or permanent stall), within about 1 s;
  - `upstream_only`: 0 of 4;
  - W1.1: 0 of 4.

## 3. Host SITL soak (`common_pil/hrt_harness/sitl_soak.py`)

Setup:
- SIH quadcopter, non-lockstep;
- PX4 pinned to 2 CPUs with `taskset`, and the TASK-034 `mb1 --mode bw` co-runner (built from the vendored `mb1.c`)
  on another CPU;
- cycling `commander arm -f` / `disarm -f`, with `mag_bias_estimator` and `gyro_calibration` required to be running;
- after each edge, liveness: `vehicle_angular_velocity` < 0.5 s old, `cpuload` < 1.5 s old, and the commander loop
  advancing;
- on failure: `thread_diagnostics` of the live PX4.

### Round 2 (final 0012, every edge confirmed by `commander status` within 3 s; `sitl_soak/*.json`)

| Run | ELF | CPUs / co-runner | Verdict | Confirmed edges | Busiest thread at failure |
|---|---|---|---|---|---|
| w11b_r1 | W1.1 `4b647b64` | 2,3 / 4 | NO_STALL | 500 / 500 | – |
| w11b_r2 | W1.1 | 5,6 / 7 | NO_STALL | 500 / 500 | – |
| w11b_r3 | W1.1 | 2,3 / 4 | NO_STALL | 500 / 500 | – |
| w1b_r1 | W1 `6e3c1f69` | 5,6 / 7 | STALL at an arm edge | 15 | `wkr_hrt` R 100 % |
| w1b_r2 | W1 | 5,6 / 7 | STALL at an arm edge | 1 | `wkr_hrt` R 101 % |
| w1b_r3 | W1 | 5,6 / 7 | STALL at an arm edge | 7 | `wq:hp_default` R 103 % |

The two spinner identities match the two branches the diagnosis predicted for a torn callout queue:
- the HRT thread looping in `hrt_call_enter`/`hrt_call_invoke`;
- a work-queue thread looping in `sq_rem` while it re-arms its own backup timer.

Either way `_hrt_lock` is held forever.

### Round 1 (superseded: first 0012 revision, and a soak tool that did not confirm edges; review P1-F2)

- **W1:** stalled in 5 of 6 runs, at edges 1, 3, 9, 11 and 15, always an arm edge, always `wkr_hrt` at about 100 %. The
  PX4 log shows "Armed by internal command", then "angular velocity no longer valid (timeout)" and "Failsafe
  activated".
- **W1.1 (first revision, ELF `14310540`):** 4 × 500 edges with no stall, but its edges were not confirmed. Round 2
  replaces it.

## 4. Test suites

The suite covers 14 files: the TASK-035 armed/matrix/identity/HRT/ELF/build suites, the TASK-028 common suite
(`test_common_pil`), and the Pi runtime, smoke, primary, stability and prepare suites.

**At `76f0741`:**
- the branch as committed: 288 passed and 6 failed. The 6 are exactly the `test_armed_matrix` cases that verify the
  **A1** code pins, which fail by design until A2 is frozen;
- a clean clone with the draft A2 record appended and `design.freeze()` run (40 pins, `verify_pins` OK): 292 passed,
  2 skipped (the two tests that need the local PX4 checkout path, which the scratch clone lacks), 0 failed.

The results at the readiness commit are recorded in the readiness handoff
(internal handoff note).

### Continuation of the uncommitted host fixes (same date)

The earlier uncommitted edits were retained and tested, not replaced. The continuation additionally made the host soak's
commander-liveness rule strictly increasing (a perf-counter reset is not progress), required `pgrep` to prove no other PX4
process before starting a soak, and added three pure host tests for exact edge confirmation, counter reset, and ambiguous
`pgrep`. No firmware patch, frozen A1 spec, Pi binary, parameter, Pi service or hardware window was changed.

- Focused A2 suites: **93/93** passed (`common_pil.test_armed_pi_stage`, `test_pi_build_w1h`, `test_hrt_patch_0012`,
  `test_pi_elf_check`, `test_armed_a2_identity`, `test_pi_prepare`, `test_pi_primary_runtime`, `test_armed_live`).
- `pyflakes` on the changed Python files, `scripts/validate_repo.sh`, and `git diff --check` passed.
- Current-code host SITL reports (git-ignored raw JSON: `evidence/runs/task035/a2_host_soak_2026-09-28/`):

| Run | Build | CPUs / co-runner | Hold | Confirmed edges | Verdict |
|---|---|---|---:|---:|---|
| host-w11-100 | W1.1 | 2,3 / 4 | 0.2 s | 100/100 | NO_STALL |
| host-w1-100 | W1 | 2,3 / 4 | 0.2 s | 100/100 | NO_STALL |
| host-w1-placement-repeat | W1 | 5,6 / 7 | 0.2 s | 100/100 | NO_STALL |
| host-w1-original-pacing | W1 | 5,6 / 7 | 0.6 s | 75/500 | STALL at arm edge 75 |
| host-w11-original-pacing | W1.1 | 5,6 / 7 | 0.6 s | 500/500 | NO_STALL |

The W1 stall's `vehicle_angular_velocity` sample was 0.613 s old (limit 0.5 s), followed by PX4's own
`angular velocity no longer valid (timeout)` warning; the captured `wkr_hrt` was runnable at 1.029 CPU. The two short
W1 non-stalls show the race is intermittent and pacing-sensitive. This is host evidence only, not a Pi failure-rate
estimate or an armed M1 result. All five raw reports were kept, including the non-stalls; their SHA-256s are recorded in
an internal handoff note.
