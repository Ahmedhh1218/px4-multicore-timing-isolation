# TASK-035 `rq4-mx-1` amendment A2 (FROZEN 2026-09-29): the POSIX HRT callout-queue fix and a final-state gate that cannot call a stalled target safe

Status: **FROZEN 2026-09-29** (L4, commit `1f586be` on the A2 freeze-candidate branch, on Ahmed's go).
- `design.freeze()` ran once on the reviewed candidate. The spec SHA-256 is
  **`531d1c1ac0d5fbb3824bc34f3d69cb9f4a33ad43c38d55f09a26dead025bf5f8`**, byte-identical to the reviewed preview. It
  supersedes the A1 spec `07dcbbc2…` (freeze `2b39bfc`).
- It carries 40 code pins plus the pinned W1H L2 ELF check record, and every armed-stage identity pin names the W1H
  ELF `5ee0e11a4df267aa6d87709e99f63fbaaed2089afdc664ca9b67577af5f0fcf1`.
- Ladder L1-L3 passed on the Pi. L3 was Disarmed only, so the fix under arm edges is still untested on the target.
- **Completed after the freeze (2026-09-29), each in its own TASK-037 window:**
  - L5/M0: 2/2 ACCEPTED (internal run record);
  - L6/M1 pilot: 4/4 ACCEPTED, P1-P5 pass (internal run record);
  - MX, on Ahmed's P6: 16/16 ACCEPTED (internal run record).

  The one predeclared report is `evidence/task035/mx1/report.json`; F12/T6 are in `evidence/task035/mx1/c4/`. The
  result is TASK-037 inventory **C4**, qualified: BW increased actuator-interval P99.9 by about 4.39 ms, while the
  eight-block primary analysis detected no 3-D tracking-RMSE effect larger than the 0.016 m SESOI. It carries four
  limitations:
  1. not an equivalence test;
  2. no timing-to-tracking positive control;
  3. a total effect including DVFS;
  4. no STM32, physical-actuation or flight claim.
- The A1 M1 STOP stands. No P6, MX or STM32 work.

Applying A2 is Ahmed's decision. Branch: `TASK-035-a2-hrt-fix`, on top of the diagnosis branch
`TASK-035-m1-hrt-stall-diagnosis`.

## 1. Why

The first A1 M1 slot, `m1-b01-BW-a1`, STOPPED (diagnosis: `evidence/task035/mx1_m1_a1_stop_diagnosis_2026-09-28/REPORT.md`).

**The race.** PX4 v1.17.0 (`d6f12ad`) POSIX `drv_hrt.cpp` releases `_hrt_lock` around every HRT callout and afterwards
re-enters periodic entries. On the arm edge, MagBiasEstimator and GyroCalibration re-arm their own periodic timer from
the `Run()` that the callout started. The entry is inserted twice, the queue is torn, and the HRT thread spins with the
lock held.

**What stopped.** Every `ScheduledWorkItem` re-arm blocked, and every HRT timer stopped: the gyro → rate → actuator chain,
EKF2, load_mon and the logger. The target went to Termination.

**Why the gate said safe.** The Pi runner's final "Disarmed" came from the commander's *in-memory* line, while its loop had
stalled and the last *published* state was ARMED.

**Host reproduction on the exact W1 source (§4):** the HRT worker `wkr_hrt` (once a work-queue thread) at about 100 % CPU and
"angular velocity no longer valid (timeout)" on an arm edge. The race is **intermittent**: with confirmed edges, W1 stalled in
4 of 6 host runs (after 15, 1, 7 and 75 edges) and completed two 100-edge runs without a stall. Upstream PX4 fixed the race in `9b62a1701d` (2026-04-25, v1.18 betas
only).

## 2. What changes

### 2.1 Firmware: Pi profile `W1H` = W1 + patch 0012

`common_pil/px4_patches/0012-posix-hrt-recursive-lock-across-callout.patch` (SHA-256
`32479d9d7eda3cd2cb9682e3ec636d5a98e615cdae33237c4a2751b50ad78e24`) touches only
`platforms/posix/src/px4/common/drv_hrt.cpp`. A test pins its content line by line against the upstream edits.

- **Upstream `9b62a1701d` part 2 (HRT lock).** `_hrt_lock` becomes a `PTHREAD_MUTEX_RECURSIVE` pthread mutex, and
  `hrt_call_invoke()` holds it across the callout. No other thread can touch the queue while an entry is out of it, and
  a callout may still re-enter `hrt_call_*` on its own thread.
- **From upstream `a74f1da74c`, the TSAN fix that part 2 sits on:**
  - `hrt_tim_isr()` holds the recursive lock for the whole tick, so the latency state is written under it;
  - `hrt_called()` reads `deadline` under the lock (it is used by `ScheduledWorkItem::Scheduled()`).
  - Its header atomics for the latency *statistics* (`drv_hrt.h`, used only by `perf` printing and reset) are not
    ported. That keeps 0012 out of the header shared with NuttX. Disclosed.
- **Checked initialisation.** Every pthread initialisation call is checked, reported with `strerror(ret)`, and followed
  by `abort()`: never continue without a verified recursive mutex.
- **A guard not in upstream.** Before a periodic entry is re-entered: `if (call->deadline != 0) sq_rem(...)`.
  - The upstream hunk alone still double-inserts when a callout re-arms its own periodic entry with
    `hrt_call_every()`: the harness case `self_periodic` fails for `upstream_only` and passes for W1.1.
  - After a callout, `deadline` is non-zero only if the callout re-armed or delayed the entry, so the common path does
    no extra work.
- **Upstream part 1 (WorkItem `_run_in_progress`) is not ported.** It guards a cross-thread `Deinit` racing a running
  `Run()` followed by memory reuse. In the W1 run window no WorkItem is deinit'd from another thread:
  - the only active `ChangeWorkQueue` caller, `mixer_module.cpp:255` reached from `pwm_out_sim`'s `Run()`, switches
    from the item's *own* `Run()`;
  - `d6f12ad`'s `WorkQueue::Run` does not touch an item after `Run()` (`WorkQueue.cpp:174-190`);
  - `pca9685_pwm_out` is not built;
  - `WorkItemSingleShot` is used only at I2C/SPI start-up and waits for completion.

  As written, part 1 would also store to `work->_run_in_progress` after `Run()` may have deleted `this`
  (`ModuleBase::exit_and_cleanup`, `module.h:346-358`): a use-after-free at module stop. Both reviewers confirmed this.

**Deadlock audit (source, `d6f12ad`).** With `_hrt_lock` held across every callout in the Pi build (`scumaker/pilotpi`
default + arm64 + the W1 override; SIH, tone_alarm, px4iofirmware and afbrs50 are not built):

| Callout | Under `_hrt_lock` it… | Deadlock? |
|---|---|---|
| `ScheduledWorkItem::schedule_trampoline` → `ScheduleNow` → `WorkQueue::Add` (every ScheduledWorkItem) | takes the work-queue `_qlock` to push, releases it, then `sem_post`. | No. `WorkQueue.cpp` never calls into HRT while holding `_qlock`. `Run` pops under `_qlock` and releases it before `Run()`. `ScheduledWorkItem::ScheduleClear` calls `hrt_cancel` *before*, never inside, `WorkItem::ScheduleClear`. The only blocking wait under `_qlock` is `Detach` → `_exit_lock`, at work-queue shutdown only. |
| logger `timer_callback` | calls `px4_sem_getvalue`, `watchdog_update` (returns `false` on POSIX) and `px4_sem_post`. | Non-blocking. |
| `camera_trigger` callouts | `orb_publish` plus the empty base `CameraInterface` methods. | Only registered with `TRIG_MODE > 0`, and the preflight proves 0 / not running. A uORB publish takes only its node lock, and no holder of that lock calls HRT. |

The HRT work layer is also safe. `hrt_call_reschedule` takes `hrt_work_lock` under `_hrt_lock`. `hrt_work_process`
releases `hrt_work_lock` before calling `hrt_tim_isr`, and there are no other `hrt_work_queue` callers.

A cross-thread `hrt_cancel` now waits for a running callout to finish, which a `ScheduledWorkItem` destructor needs.
The harness case `cancel_during_callout` shows it: the pinned code lets the cancel through mid-callout.

0012 is a TASK-035-only patch in its own directory. The TASK-028 common contract `cw-1.2.0`, its `patch_audit.json`
and the STM32 build are unchanged; NuttX does not compile this file.

### 2.2 Pi runner (`common_pil/pi_armed_runtime.py`)

- **Final state.** `final_disarmed` is true only when all of these hold:
  - the published `vehicle_status` is less than 1 s old with `arming_state` 1;
  - `actuator_armed` is less than 1 s old with `armed` False;
  - the commander loop's perf count **strictly increased** between two `commander status` reads 0.5 s apart;
  - the commander's line says Disarmed with no failsafe.

  A decrease is a `perf_reset_all` (the logger at log start), so it proves nothing and one more read pair is taken.
  Anything else is `unknown`, and never safe. The commander publishes both topics at 2 Hz or more
  (`Commander.cpp:1931-1945`). The teardown still sends `disarm`, then `disarm -f`, re-classifying after each; the
  record is `final_state`.
- **Per-sample liveness.** Each state sample records `commander_cycles` and `commander_alive`: strict increase = alive,
  equal = stalled, decrease = a reset that is not judged. A stalled sample has `arm_state_known: false`, which feeds the
  existing STOP rule on "an unknown arm state". A dry run aborts at once.
- **Abort-time diagnostics.** When the stage ended with an error, an unconfirmed final state, or a stalled commander:
  - two `/proc/<pid>/task/*/{stat,status,wchan}` samples 0.5 s apart;
  - `top -H` with a 5 s timeout;
  - PX4 `work_queue status` and `perf`, with the client's 4 s timeout.

  They are taken before teardown into `thread_diagnostics.json`, with a summary in RESULT. They never raise into the
  teardown and change no gate. The host soak shows them identifying `wkr_hrt` at about 100 %.
- **Profile.** `--profile W1H` is required and is the only value accepted (review R1-F1).

Against the preserved M1 texts, the old gate's only input said "Disarmed", while the new classifier says `unknown`.
That fires the frozen STOP rule "PX4 teardown was not confirmed clean and Disarmed" (`evidence.py:264`). No STOP rule
is removed or relaxed, and the stop-rules text is unchanged.

### 2.3 One Pi identity, and the build recipe pinned

`armed_preflight.PI_PROFILE = "W1H"` drives:
- the runner's ELF check;
- `armed_live.pinned_expectation("pi")`;
- the preflight's expected binary;
- `armed_pi_stage.PI_BUILD` (`~/px4-build/task035-w1h-a2/...`; L1 attempt 1's partial `~/px4-build/task035-w1h` is preserved evidence and never reused);
- `stage_params`;
- the matrix `runner_command`.

`pi_build_profiles.json` gains `W1H` (W1 + "0012", identical parameters). The W1 and W0 entries are byte-identical. The
camera_trigger allowance was re-pinned to its own placeholder through L3. In the L4 freeze candidate it names the W1H
ELF, proven by the committed `pi_elf_check` record of that ELF. No TASK-035 identity check accepts the W1 SHA `a4148dbc…`.

`design.PINNED_CODE` additionally pins (review P2-F1):
- 0012;
- `pi_build_w1h.py`;
- `pi_prepare.py`;
- `pi_arm64_hitl.px4board`;
- `pi_elf_check.py`;
- the 0008, 0010 and 0011 patch files.

### 2.4 Unchanged

The design, seeds, schedules, conditions, gates, stop rules, outcomes and analysis are unchanged: `rule_changes: none`.

## 3. Preserved, not pooled

All three A1 attempts are bound to the A1 digest (`07dcbbc2…`):
- `mx1-m0-a1`: `m0-b01-BW-a1` and `m0-b01-C0-a1`, both ACCEPTED;
- `mx1-m1-a1`: `m1-b01-BW-a1`, STOPPED.

After the freeze, the campaign code refuses them as "attempt made under another spec". Their raw hash lists (205 and
107 files) are in `evidence/task035/a2_preserved_a1_attempts_2026-09-28/`, and the D: tarball SHA-256 is `179f9ec1…`.
A2 uses fresh roots `mx1-m0-a2` and `mx1-m1-a2` with the same seeds. The draft record is
`common_pil/armed_matrix/amendment_A2_DRAFT.json`.

## 4. Host validation (2026-09-28, WSL2, 8 CPUs; `evidence/task035/a2_host_validation_2026-09-28/`)

- **HRT case matrix** (`test_hrt_patch_0012.py`, vendored `d6f12ad` sources byte-checked against the pinned blobs):
  13 cases × 3 variants, plus a cross-thread cancel-during-callout overlap check.
  - Pinned: fails `cross_thread` and both self-periodic cases, and lets a cancel through mid-callout.
  - `upstream_only`: still fails both self-periodic cases.
  - W1.1: passes all 13 and blocks the mid-callout cancel.
- **Threaded stress** (real threads, real `_qlock` nesting): the pinned code faulted in every run; `upstream_only` and
  W1.1 had 0 faults.
- **Source identity of the test builds.** `pi_build_w1h` run for real on the host, with HOME redirected:
  - the tree before 0012 reproduces W1's recorded source digest `2c58ecd2…` exactly;
  - the W1H source digest is `934b3a46…`.

  The host SITL trees are the same sources.
- **Host SITL soak** (`px4_sitl_nolockstep` + SIH quad; the W1 and W1.1 ELFs differ only by the recompiled
  `drv_hrt.cpp`). PX4 was pinned to 2 CPUs with the real `mb1` co-runner on another CPU, cycling `arm -f` /
  `disarm -f`, with every edge confirmed by the commander:
  - W1 (confirmed edges): stalled in 4 of 6 runs, always on an arm edge, after 15, 1, 7 and 75 edges; two
    100-edge runs at 0.2 s pacing did not stall. The race is intermittent and pacing-sensitive;
  - W1.1: 3 × 500 + 100 + 500 confirmed edges, no stall.

  Counts are in `VALIDATION.md` of the validation record.
- **Suites.** On this branch, only the `test_armed_matrix` cases that verify the A1 code pins fail, by design until the
  freeze. In a scratch clone with the draft record applied and `design.freeze()` run, the TASK-035, TASK-028 common,
  Pi-runtime and all new suites pass.

The host is not the Pi: other kernel, CPU and scheduler. This is the same HRT code with the Pi's non-lockstep scheduler,
not a measurement of the Pi's per-edge probability. Ladder step L3 repeats the soak on the Pi.

## 5. Independent adversarial review

**Host-side A2 review** (`evidence/task035/a2_host_validation_2026-09-28/REVIEW.md`, independent read-only review), three rounds:
- **Rounds 1-2:** the second round was split into firmware and runner/identity parts. Both parts returned
  SAFE-WITH-FIXES with no blocker. There were 11 findings in total (5 major, 5 minor, plus the round-1 high), and all
  were fixed or dispositioned.
- **Round 3 (fix verification):** returned **BLOCK**, driven by N1. N1 was a reviewer misread of `arm_state()`'s
  polarity, and it was made explicit with tests. N1-N5 were fixed in `27fdc5c`. The readiness check after that found
  no firmware, gate or STOP-rule defect.

**Later reviews:**
- **The L3 procedure:** 5 rounds, final PASS-WITH-FIXES, all fixed (`evidence/task035/a2_l3_prep_2026-09-28/REVIEW.md`).
- **The L4 freeze guard:** 4 rounds, final PASS.
- **The L4 freeze candidate:** PASS-WITH-FIXES, where the fixes are provenance and wording only (see
  `evidence/task035/a2_freeze_candidate_2026-09-29/README.md`). This review is also the closure of the host round 3.

## 6. Proposed Pi validation ladder

Each Pi step needs its own TASK-037 window and Ahmed's go. Stop at the first failure and diagnose host-only.

| Step | Where | Exactly what | Pass condition |
|---|---|---|---|
| L0 | host | Ahmed approves A2 in principle; the branch is pushed; the commit is chosen. | Written approval. |
| L1 | Pi, window `W-…-RQ4-A2-BUILD`; no PX4 running (`pgrep` must prove it); STM32 untouched | See the L1 commands below the table. | The tool prints `"ok": true`. Its fail-closed pre-gates are: the build virtualenv `~/px4-build/venv` is exactly the recorded one (Python 3.10.12, `pip freeze` SHA-256 `1b3dff4a…`, every build module importable; L1 attempt 1 stopped because the build did not run in it); at least 4 GiB free under `~/px4-build`; the source tree's built boardconfig = W1's `b2a109da…`; the source's board file = the committed override; a fresh target. The record then shows W1's source digest `2c58ecd2…` reproduced before 0012 and W1's submodule gitlinks. The build runs with the venv first on PATH; CMake's `PYTHON_EXECUTABLE` must be the venv's `python3`; it ends with W1's boardconfig `b2a109da…`, a non-lockstep ELF and the ELF's SHA-256 recorded. The W1H source digest must equal the host's `934b3a46…`; a difference is a stop. |
| L2 | Pi, read-only, same window | `python3 -m common_pil.pi_elf_check --build ~/px4-build/task035-w1h-a2/build/scumaker_pilotpi_arm64 --out ~/px4-build/task035-w1h-a2-elfcheck.json`, then copy both records to the host. | `passed: true`: the HRT-fix marker present and the old marker absent, base `CameraInterface` only, no forbidden output entry points, `pwm_out_sim` present, no PX4 running, boardconfig = W1's. |
| L3 | Pi, own window `W-…-RQ4-A2-L3` | The reviewed Disarmed soak `rq4-l3-5` (below): `python3 -m common_pil.l3_soak --window <id>` on a clean committed tree. No build, no submodule fetch: it runs the L2-verified W1H ELF `5ee0e11a…` from a fresh, run-owned snapshot of its runtime closure, verified against committed evidence. | `verdict: PASSED`. On any fail-stop: stop, keep the evidence, diagnose host-only, no retry. |
| L4 | host | **DONE 2026-09-29: FROZEN in `1f586be`, spec `531d1c1a…`.** The A2 freeze commit. Set the W1H registry SHA and `PI_CAMERA_TRIGGER_INERT_ELF_SHA256`/`_CHECK` from the L2 record (committed with the L1 record). Fill the date and binary into the draft record, append it to the spec, and get an independent review of the freeze diff. Run `python3 -m common_pil.armed_matrix.design --freeze` on a clean tree; all suites pass. | `verify_pins` OK; the new digest is recorded in a handoff. |
| L5 | Pi, window `W-…-RQ4-MX-A2-M0M1` | M0 from the fresh root `mx1-m0-a2`: both Disarmed slots, frozen gates plus the new final-state gate. | Both slots ACCEPTED. |
| L6 | Pi, only if L5 passed | M1 from the fresh root `mx1-m1-a2`, frozen schedule, then `analysis pilot`. | Frozen pilot gates P1-P5. P6 remains Ahmed's decision; MX is not part of A2. |

**L3 procedure `rq4-l3-5`** (`common_pil/l3_soak.py`, `common_pil/l3_probe.py`, pin `common_pil/l3_runtime_pin.json`;
tests `common_pil/test_l3_soak.py`; host control `common_pil/hrt_harness/l3_classifier_control.py`). Neither earlier
version was ever run; both were blocked in review:
- `rq4-l3-1`: BLOCK with seven findings (F1-F7);
- `rq4-l3-2`: BLOCK in the confirmation round (three blockers, two majors, two minors);
- `rq4-l3-3`: BLOCK in round 3 (residue ownership; a check/use gap in the closure; one doc overclaim);
- `rq4-l3-4`: BLOCK in round 4 (ownership by path reference only; transient check/use changes; directory-only
  divergence).

All are fixed in `rq4-l3-5`; see `evidence/task035/a2_l3_prep_2026-09-28/REVIEW.md`.

*What it can and cannot show.* The A1 M1 race is triggered by the **arm edge** (MagBiasEstimator and GyroCalibration
re-arm their own periodic timers when the arming state changes). L3 never arms, so it **cannot reproduce that trigger**
on the Pi. It shows two things:
- the W1H ELF, with its whole runtime closure proven unchanged, runs Disarmed for 360 s under the matrix placement (PX4
  on CPUs 0-1, the `mb1` BW co-runner on CPUs 2-3 alive for the whole timed part, the frozen platform session and quiet
  gate), with both HRT canaries, the sensor path, the commander loop and the downlink live throughout;
- the fail-stop classifier works on the real binary.

The classifier's HRT-stall branch is shown on real PX4 host-side:
- **Positive:** the real W1 stall is reported with a `MULTI_WQ_STALL` finding (both canaries stale).
- **Negative:** a stopped sensor source on W1H is `SENSOR_PATH_LOSS`, never `MULTI_WQ_STALL`.

The control program refuses unless the W1 ELF carries the original HRT code and the W1H ELF carries patch 0012, embeds
both ELF hashes, and exits non-zero unless every verdict holds. Evidence: `evidence/task035/a2_l3_prep_2026-09-28/`.
On-target evidence of the fix itself can only come from armed edges, that is M1 (L6) under the frozen A2.

*Containment (three layers):*
1. The Pi runner runs `--mode dry-run`; it tears PX4 down if the commander ever reports Armed.
2. Every host byte passes `ArmGuardTransport` with a dry-run decision, and the plant (`PlantSession`) sends only
   HIL_SENSOR, HIL_GPS and HEARTBEAT, with no command at all.
3. The containment preflight must pass for this exact ELF: camera_trigger inertness is proven by the committed
   L2 check, via the L3-only identity in `armed_preflight`/`armed_live.verify_gates(l3_dry_run_identity=True)`.
   That identity is refused in any mode but dry-run and can never permit an arm frame.

The armed chain (registry W1H SHA, `PI_BINARY_SHA256`, the armed camera_trigger allowance) was the fail-closed
placeholder through L3. The L4 freeze candidate sets it to the same ELF, and it is usable only after the A2
re-freeze updates the code pins. The runner accepts `--l3-dry-run-elf` only in dry-run and only with that exact SHA. Parameters are
the frozen W1/W1H profile values applied to a fresh per-run directory, as in every run; nothing persistent changes.

*Runtime closure (review F5, rounds 1 and 2).* `pi_runtime.prepare` and the startup wrapper also consume
`boardconfig`, `bin/px4-alias.sh` and the build's `etc/`, and the probe runs the `bin/px4-<module>` clients.

`l3_probe closure` lists all of it on the Pi with `lstat`, following no symlink. It also replays, in memory,
`pi_runtime.prepare`'s adaptation of `etc/` (`adapt_startup` on `etc/init.d/**`, then the rcS dataman rewrite) for
A1's run directory. `pi_runtime.py` is unchanged since TASK-029, and the replay is tested equal to a real
`prepare`-style copy.

The authority is committed, immutable evidence only; no mutable tree and no file time is trusted:
- the ELF and the boardconfig are those of the L2 record;
- `bin/px4-alias.sh` must hash to the `alias_file` of A1's hash-listed `pi_evidence_raw.json`;
- the adapted `etc/` must equal, path for path, the 69 `pi_run/etc/**` hashes in the committed A1 raw hash list
  (`RAW_SHA256SUMS_mx1-m1-a1.txt`). That is the W1 runtime exactly as it ran in A1. W1H is W1 plus 0012 in
  `drv_hrt.cpp` with W1's boardconfig, so it must reproduce it.

The pin is `common_pil/l3_runtime_pin.json`, and a test re-derives it from the committed hash list. The replay
mirrors `Path.read_text()`/`write_text()` exactly (locale encoding, universal newlines). Also required:
- `bin`, `etc` and `boardconfig` are real (not symlinked);
- `bin/` holds only `px4`, `px4-alias.sh` and `px4-* -> px4` links;
- `etc/` holds no symlink or special file.

*Snapshot and check/use (rounds 3 and 4).* The shared build tree is only ever read, and nothing runs from it:
- `l3_probe snapshot` copies the closure into a fresh, run-owned `~/px4-build/task035-l3-snapshots/<utc>/build`.
  Only regular files and directories are copied, the client links are re-created, and `bin/` and `boardconfig`
  become read-only. `etc/` keeps its modes, because `prepare()` rewrites its own copy of it.
- The runtime-closure gate runs on the snapshot.
- The runner (`--build <snapshot>`, whose `prepare()` re-checks the ELF hash), the probes and the PX4 clients all use
  only the snapshot.
- After MAVLINK_READY, `l3_probe exe` hashes `/proc/<pid>/exe`, the inode the running px4 actually executes. It must
  be the L2 ELF, for exactly one px4 with this run's launch signature.
- The runner's EVIDENCE `alias_file` must hash to the pin.
- After the run, the `etc/` that `prepare()` left in the copied run directory must equal the snapshot's replay for
  this run, entry for entry: directories, files, and nothing else.
- The snapshot's closure is taken again and must be identical.

File modes do not stop another process running as the same Unix user. Under the single-owner window protocol, no
writer other than this run is expected between those checks, and any write that changes the snapshot's closure fails
the after-run check.

*Co-runner (review F1).* The frozen matrix caps MB1 at 240 s. L3 alone passes `pi_session
--co-runner-duration-s 900`; no other value is accepted. `platform_findings` blocks any matrix attempt whose session
ran a cap other than the frozen `co_runner.duration_cap_s`; A1-era records carry no field, which reads as 240. Every
probe checks `pgrep -x mb1`, and a dead co-runner fail-stops as `CO_RUNNER_LOST`. After the run, the raw MB1 log is
replayed through the frozen `evidence.co_runner_findings` over GO + 2 s .. soak end. That covers clean lifecycle,
self-test, checksums, affinity, coverage, bandwidth and CPU demand.

*Bounds (review F6).*
- **Timed part.** Heartbeat gate, soak, control and recovery, with every phase grace: worst case 483 s. It must end
  within 700 s of its start, and 150 s before the runner's own 900 s alarm (which leaves room for the fault path's
  diagnostics). It refuses to start otherwise, and a phase still running at that deadline fail-stops.
- **Host steps.** L3 stages through its own `stage_l3` (its own remote directory; every subprocess bounded at 300 s),
  so the matrix's `stage.stage_on_pi` is unchanged. Every Pi call has a timeout.
- **Watchdog.** A host watchdog (pre-quiet: 900 s plus the quiet wait; post-quiet: 1500 s) kills both Pi ssh sessions
  if the orchestration overruns. The Pi runner and the platform session tear PX4 and MB1 down on SIGHUP.
- **Teardown.** STOP of both sessions is bounded at 300 s. An overrun kills the local ssh sessions and is recorded
  as not clean.
- **Residue check.** Always runs afterwards on a fresh ssh session once anything was staged: `l3_probe residue` looks
  for `px4` and `mb1`.
  - **Ownership comes from the process itself, not from recorded pids.** A process counts as this run's only if:
    - it leads its own process group;
    - its argv is EXACTLY this run's launch signature: `<snapshot>/bin/px4 -d -i N -w <run> -s <run>/startup.sh
      <run>`, and `<stage>/mb1 --mode bw --threads 2 --duration-s 900 --out <platform dir>/co_runner/mb_events.jsonl`;
      both run directories are created fresh by this run;
    - its `/proc` exe is that argv[0].

    So a PX4 that died before GO_ACK is still found, and a process that merely references this run's paths is not
    matched.
  - Before every signal, the start time and argv are re-read and must be unchanged, so a reused pid is never
    signalled.
  - Cleanup sends SIGTERM to the process group, then SIGKILL after 10 s. Anything not provably this run's is
    reported, never touched.
  - Any residue fails the `pi_no_residue` gate, even when it was removed.
- `l3_result.json` is always written.

*Sequence*, mirroring `stage.run_attempt`'s order and its always-teardown `finally`:
1. A clean-tree check and the L3 identity proof.
2. Clock skew.
3. Hash-verified staging of the matrix files plus `l3_probe.py`.
4. The run-owned snapshot, then the runtime-closure gate on it (above), which includes the ELF re-hash.
5. The platform session (BW, L3 co-runner duration): the quiet gate, `mb1` build and self-test, READY.
6. The runner, dry-run with the L3 ELF: EVIDENCE, then the containment preflight and gates.
7. MAVLINK start, the running-ELF check (`/proc/<pid>/exe`), then GO for the co-runner.
8. The guarded plant: the first PX4 heartbeat within 10 s, then a 360 s soak, a 12 s plant-pause **control** and 20 s
   of recovery.
9. STOP both sessions at once.
10. The runner's strict final-state gate.
11. Platform findings: the frozen throttle, reset, process and CPU-placement rules.
12. The MB1 replay.
13. `l3_result.json`.

*Fail-stop classifier.* Probes run on a background thread every 5 s, so the plant never pauses. Any of the following
makes the run SUSPECT:
- an age over its threshold;
- a commander loop count that did not move since the previous probe (review F3);
- a failed PX4 client call;
- a missing heartbeat;
- a dead co-runner.

A confirmation 4 s later decides. The first probes of a real W1 stall show `cpuload` only 0.7-1.5 s old, so one probe
cannot tell an HRT stall from a plant loss.

There are two HRT canaries (review F4), and they share nothing but the HRT callout queue:
- `cpuload`: load_mon, a 500 ms `ScheduleOnInterval` on `wq:lp_default`;
- `vehicle_land_detected`: land_detector on `wq:nav_and_controllers`, which re-arms a 50 ms `ScheduleDelayed` backup
  at the top of every `Run()` and publishes at least once a second with no estimator input. Airframe 1001 starts it
  (`rc.mc_apps`).

Every client call's return code is kept.

The classes, in precedence order:

| Class | Condition |
|---|---|
| ARMED | a heartbeat or the commander reports Armed |
| PX4_EXITED | `pgrep` proves no px4 |
| HARNESS | the probe path itself failed twice (ssh, pgrep error), or the host plant/transport raised, or a deadline passed |
| CO_RUNNER_LOST | `pgrep` proves `mb1` gone |
| TARGET_UNRESPONSIVE | px4 runs but a client call timed out or failed, or its output is unreadable |
| MULTI_WQ_STALL | **both** canaries readable and ≥ 3 s old: the observable signature of the A1 HRT callout-queue stall (the two share only that queue). It names what is observed, not the cause; starvation of both work-queue threads would look the same. The cause is diagnosed afterwards from the per-thread diagnostics captured at the fail-stop. |
| SINGLE_WQ_STALL | exactly one canary ≥ 3 s old (one work queue stopped) |
| COMMANDER_STALL | the commander loop count did not move between two probes (a decrease is a perf reset) |
| SENSOR_PATH_LOSS | both canaries fresh but `vehicle_angular_velocity` ≥ 1 s old; attributed to `plant_silent` or `sent_not_consumed` |
| DOWNLINK_LOSS | no PX4 heartbeat on the host for 3 s, or none within 10 s of the start |

All applicable findings are recorded. A confirmed fault stops the run at once, captures per-thread diagnostics before
teardown, and is never retried.

*PASSED* requires all of:
- the 360 s soak completes with no confirmed fault;
- the control is `SENSOR_PATH_LOSS`/`plant_silent` with both canaries fresh;
- recovery is OK;
- the timed part stays within its deadline;
- runner `final_disarmed` and a clean exit;
- no guard blocks and 0 arm frames;
- no watchdog, a bounded teardown, and no px4/mb1 residue on a fresh look;
- the raw PX4 run directory and the MB1 raw log both copied to the host;
- clean platform findings, and the MB1 replay clean over the whole soak;
- the runtime closure before and after, the run's `etc/` equal to its replay, the alias as pinned, and all
  pre-gates.

Anything else is a STOP, diagnosed from the preserved evidence.

**L1 commands.**
1. Stage exactly `pi_build_w1h.L1_STAGE_FILES` with the existing hash-verified staging: `git archive` of exactly those
   files at the reviewed commit, `tar -x` on the Pi, and a remote `sha256sum` that must equal the archive's. The list is
   the 8 L1/L2 files, tested to be complete and import-closed. From the host:

   ```
   python3 -c "from common_pil.armed_matrix import stage; from common_pil import pi_build_w1h as b; print(stage.stage_on_pi('<commit>', b.L1_STAGE_FILES))"
   ```

2. In the printed `~/task035/mx-<commit>` directory, run:

   ```
   python3 -m common_pil.pi_build_w1h --source ~/px4-build/task028-w1 --target ~/px4-build/task035-w1h-a2 \
       --venv ~/px4-build/venv --record ~/px4-build/task035-w1h-a2-build.json --build
   ```

3. Temperature and throttle are sampled every 30 s into the record. The W1 build reached 83.2 °C with throttle flags,
   which is acceptable because the build is not a measurement. Plan the window for a full `-j2` build and keep the Pi
   cooled.
4. Run L2 in the same directory. Copy both JSON records to the host with `scp` and commit them with the L4 freeze
   inputs; keep the make log on the Pi, with its SHA-256 in the handoff.

Stop rules during L5/L6 are the frozen ones. Any STOP is diagnosed host-only from the new `thread_diagnostics.json`
before anything is re-run.
