# TASK-035 addendum A1 -- RQ4 matched armed virtual-plant experiment `rq4-mx-1` (Pi, C0 vs BW)

Status: **design declared and host-tooling implemented on 2026-09-28, before any armed-matrix run and before any
BW-armed data exists. No hardware was touched, armed or requested by this document.** Task: TASK-035.
The machine-readable declaration is `common_pil/armed_matrix/armed_matrix_v1.json`; if the two ever differ, the JSON
governs. **It is `FROZEN` (commit `d44c3d5`, spec SHA-256 `4c97e33e77b8ba65ceedfe7248531b04e3c3ce9685b34fab334e13fa4328f361`,
32 code pins) after three independent review rounds (sections 11-13).** Any later code or spec edit needs a dated amendment
and a re-freeze. Nothing here reopens the frozen S1/Disarmed files, the frozen armed scenario (`FROZEN`, sha256
`798a03c1...`), the Stage-0/Stage-1 gates, or TASK-034's files.

## 1. What this adds, and what the existing run is

TASK-035 has exactly one armed virtual-plant run on the Pi (lead's evidence inventory D6, TASK-037 branch: 3-D
tracking RMSE 0.322 m, actuator P99.9 12.25 ms, gates 10/10, independently replayed). That run is a **pilot of the
tooling, not an inferential result**. It ran with no co-runner and none of the platform evidence this design requires
(quiet gate, throttle state, placement, frequency), and, since `pi_armed_runtime.py` sets no affinity, PX4 was
unpinned (inferred from the code; the run recorded no placement). It is never pooled with `rq4-mx-1` and supplies only
one baseline *scale* (for the SESOI, section 6).

The question this experiment asks is the one RQ4/H2 needs and the pilot cannot answer:

> Does interference that measurably degrades PX4's target-clock actuator cadence on the Pi (TASK-034 C1: BW raises the
> actuator-interval P99.9 by +3.08 ms beyond a CPU-matched control, and by +3.60 ms against C0, the Pi alone with PX4
> confined to CPUs 0-1) also degrade closed-loop tracking of the frozen armed scenario?

**Smallest defensible design: two arms.** C0 against BW (the TASK-034 `mb-4` bandwidth co-runner, 2 threads on CPUs
2-3), paired within randomised blocks. TASK-034's CPU-matched control is not included: this experiment asks whether the
*total* interference effect on timing reaches control quality (the "BW vs C0" total effect of C1), not which part is
memory versus CPU. The contrast therefore also bundles DVFS and thermal effects (one shared clock domain, uncontrolled
`ondemand` governor); that is a stated limit, not an oversight.

## 2. Source and safety review of what is new

Reused **unchanged** (byte-pinned, section 10): the frozen scenario, `armed_live` with its containment preflight,
hash-checked token and transport-level arm guard, `pi_armed_runtime` (PX4 runner, teardown, forced-disarm ladder),
`armed_pi_stage`'s staging/evidence/preflight functions, the Stage-0 and Stage-1 gate functions, the metrics, the
manifest and replay, and TASK-034's MB1 co-runner (vendored byte-identically from TASK-034 commit `b32a631`).

New, and why each cannot reach an actuator or weaken a gate:

- **Pinning.** The Pi runner is started as `exec taskset -c 0,1 python3 -m common_pil.pi_armed_runtime ...`; PX4 and its
  clients inherit the mask; the platform session and MB1 do not. No file of the runner is edited. Whether PX4's threads
  really sit on CPUs 0-1 is an *observed* gate (`Cpus_allowed_list` of every PX4 thread), not an assumption.
- **The co-runner.** MB1 is a userland integer kernel on memory it allocates itself. Its source (`mb1.c`, checked
  2026-09-28) opens only `/proc/self/status` and its own exclusive-create log file: no socket, serial port or device,
  so it cannot send MAVLink. It runs under its own session with the TASK-034 supervisor (self-test against the
  independent reference before release, SIGTERM teardown proven by exit status, log footer and absence of a surviving
  process group), and has a hard 240 s self-termination cap, above the ~200 s worst-case scenario. Two threads on
  CPUs 2-3 stay under TASK-034's power-safety cap of three; no condition loads all four cores (the unresolved
  2026-09-21 Pi hard reset is recorded there; here any throttle or under-voltage flag or uptime decrease is a STOP).
- **The platform session.** A second, independent ssh session (`pi_session`) runs beside the PX4 runner. It gates on a
  quiet, cool Pi *before* any PX4 or co-runner load exists, releases MB1 on GO, samples read-only frequency and PX4
  thread placement, and reports. It never touches PX4, opens no socket, and tears MB1 down on host silence (10 s), a
  closed control channel or a signal. The host sends GO strictly after `MAVLINK_READY` and strictly before `armed_live
  run`, so the scenario, the arm guard and the abort ladder are exactly Stage 1's.
- **Supervision and teardown (hardened after review).** `armed_live run` is supervised with SIGINT on timeout (its own
  operator-abort ladder: graceful land, bounded force disarm, log and manifest written), and is killed only if it
  ignores that. On any exit the PX4 runner's STOP (which disarms and tears PX4 down) and the platform session's STOP are
  sent at the same time and neither can delay or skip the other; copy-back happens afterwards. A marker written before
  `armed_live` starts survives a crash of the orchestrator.
- **Failure under load.** BW may starve or stall PX4. The plant is virtual, so the worst outcome is a scenario abort
  with the existing graceful-land / bounded-force-disarm ladder. Every treatment-plausible abort is a campaign STOP for
  diagnosis, never a silent retry (section 5).
- **What remains unproven and is therefore tested first:** `pi_session` and `stage` have only run against fakes. Their
  first live use is the Disarmed M0 stage with the arm frame withheld by the guard, and the tool refuses M1 until M0 is
  fully ACCEPTED and MX until a pilot report has passed with Ahmed's typed token (enforced in `stage`, section 6).

## 3. Design (declared before any data)

| Stage | Role | Mode | Blocks x conditions | Seed | Purpose |
|---|---|---|---|---|---|
| M0 | pilot | Disarmed dry run, arm withheld | 1 x {C0, BW} | `task035-mx1-m0-1` | composed lifecycle: pinning, co-runner, platform evidence, streams under load; frozen G0.1-G0.14 plus the matrix gates |
| M1 | pilot | armed | 2 x {C0, BW} | `task035-mx1-m1-1` | armed shake-down under both conditions; feasibility, validity, aborts and the timing manipulation only |
| MX | primary | armed | **8** x {C0, BW} = **16 runs** | `task035-mx1-mx-1` | confirmatory paired comparison, one analysis at completion |

- **Order.** Each block holds C0 and BW once; the order is a seeded shuffle of four C0-first and four BW-first blocks
  (`design.block_orders`), so the order and every condition-by-position cell is exactly balanced. MX
  (`schedule_sha256` `80c461100edb...`) reads: `BW-C0, BW-C0, BW-C0, C0-BW, C0-BW, C0-BW, BW-C0, C0-BW`. Pilots are
  never pooled with MX. The Pi must be quiet and at most 45 C before every run, so a hot run following a BW run cannot
  start until the gate passes.
- **Repetitions and why 8.** Planning simulation, no data (exact signed-rank plus block bootstrap, 300 campaigns per
  cell, paired differences ~ N(delta*sd, sd^2); the JSON holds the table): power to detect a non-zero shift is about 0.65
  at delta = 1.0 sd and 0.92 at 1.5 sd with 8 blocks (0.32 / 0.66 with 6; 0.79 / 0.98 with 10), with about 3 % type I
  error; an independent re-simulation agreed within Monte Carlo error (about +/- 0.03). 8 is the smallest of {6, 8, 10,
  12} with roughly 90 % power at 1.5 sd. The absolute detectable shift depends on the paired SD, which nothing yet
  measures; an inconclusive label is a reportable outcome. There is no outcome-dependent extension.
- **Attempts.** At most two measured attempts per slot; at most three pre-measurement (ABORTED) attempts (a diagnosis
  can close a slot exhausted this way). A slot
  exhausted by two INVALID attempts stops the campaign. A STOPPED slot is **closed permanently** once diagnosed: it is
  never re-run, so a treatment-caused stop can never be replaced by a surviving retry, and its block stays incomplete.
  MX needs at least **7** complete blocks; below that the analysis reports "incomplete" and makes no inference.

## 4. Validity gates (all evaluated mechanically from saved files by `evidence.classify`)

An attempt is ACCEPTED only if every gate passes; INVALID otherwise; STOPPED if a stop rule fires (section 5).

- **Binding:** the attempt's `stage_summary.json` must name this stage, slot, condition, attempt number and spec hash;
  the schedule row, not the file, is authoritative for the condition.
- **Containment, re-derived:** the preflight verdict is recomputed from the Pi's raw answers (`pi_evidence_raw.json`) and
  must equal the recorded report and be PASSED.
- **Flight side, unchanged:** `armed_stage0.evaluate_stage1` (G1.1-G1.10) for armed stages, `armed_stage0.evaluate`
  (G0.1-G0.14) for M0; plus a recomputation of the manifest from the raw armed log (`verify_against_log`).
- **Platform, both conditions:** quiet gate (whole SoC <= 2 % busy over 20 s and load1 <= 0.25, up to 90 min) and
  pre-run temperature <= 45 C, both before any load; kernel, libc and governor recorded; every PX4 thread's
  `Cpus_allowed_list` equals 0-1; the platform session ended without error.
- **Co-runner, BW only, replayed from the raw MB1 log:** self-test passed; clean exit and teardown; final array
  checksums equal `reference.py` for both threads; source and build flags equal the committed ones; mode, threads and
  affinity (CPUs 2-3, nice 0) read from the **raw log header** (a disagreeing Pi self-report is also a blocker); GO
  acknowledged at least 5 s before arming; the log covers the armed span; over that span every thread gets at least
  0.95 of a core and aggregate delivered bandwidth is at least 1.7 GB/s (60 % of TASK-034's calibrated solo median);
  footprint at most 768 MiB, at most 200 minor and no major page faults (these three are whole-run header values, not
  windowed). The armed span is aligned to co-runner-relative seconds from the host GO
  timestamps, conservatively: T0 is the GO receipt plus the 100 ms start delay, the receipt lies between the host's send
  and acknowledgement, so `lo = ceil(span_start - go_sent - 0.1) + 1` and `hi = floor(span_end - go_ack - 0.1) - 1`
  (verified by hand in review) and straddling bins are excluded. An armed run needs a window of at least 20 s; a
  Disarmed dry run (about 16-17 s long) is assessed from 2 s after the GO acknowledgement (in practice 3 s or more, with
  the 1 s edge margin) and needs at least 5 s.
- **C0:** no co-runner record, process or log may exist.
- **Differential loss** is reported by condition with an exact Fisher test of accepted against unusable attempts
  (INVALID plus measured STOPPED); `selection_risk_flag` is set when p < 0.10 and the interpretation then carries a
  caveat. Independently, any block missing from the analysis (STOPPED, exhausted or incomplete slot) is listed under
  `exclusions` and the interpretation carries a mandatory "conditional on completion" caveat. Disclosure only, no
  correction. INVALID (retryable) includes flight gates a starved PX4 could influence, such as an unacknowledged
  non-abort command; it is counted in that test.
- **Covariates, recorded not gated:** temperature and per-core frequency at GO (after the BW arm's MB1 build and
  self-test), and kernel, libc and the MB1 binary hash across the campaign are reported in the analysis.

## 5. Stop rules (enforced by `evidence.classify` and `design.next_action`, each with a test)

Campaign STOP (diagnose, do not retry silently): vehicle possibly still armed (`armed_live` exit 3, or armed at end);
PX4 teardown not confirmed clean and Disarmed, or the Pi runner started but reported no RESULT; a px4 or mb1 process
left on the Pi (the platform session detects a surviving `mb1`; a surviving PX4 is detected through the runner's
confirmed-teardown result), a platform teardown error, or an unreadable post-run Pi state; containment preflight failed or not replayable, or the arm guard refused
anything but the withheld dry-run arm frame; any throttle or under-voltage flag active or new during a run, or Pi uptime
decreasing (judged even when nothing was measured); **`armed_live` started but left no exit code (timeout, crash,
interrupt) or no usable run_summary/raw log**; the attempt's files not belonging to its slot; a slot exhausted; an
attempt with no terminal status.

Abort classification: **only `host_stall` and `operator_abort` are retryable** (INVALID). Every other abort code is a
STOP, including the ones a starved PX4 could plausibly cause under BW (silent heartbeat, unacknowledged or rejected
command, phase or deadline overrun) together with the truth-limit, tracking/estimate-divergence, estimator, actuator,
failsafe and navigation-state codes. A scenario that did not complete with no recorded abort, and any failsafe
activation in a completed run (host-observed critical state, or a failsafe or unknown arm state in any sampled
target `commander status`), are STOPs. This removes informative censoring by retry: no treatment-plausible outcome can
be replaced by a retry that happens to survive. An abort code the design does not classify is a STOP.

Clearing: only via a written diagnosis that names each STOPPED or INVALID attempt directory (never relabelled) **and** a
human-typed approval token bound to that exact text and those attempts (`stage diagnose` prints it; `stage clear
--approve` records it); the run loop cannot clear anything, clearing never runs an attempt, and the diagnosis file must
live outside the campaign root. The token is a friction device, not authentication: after clearing a safety STOP
(armed at end, unconfirmed teardown, throttle or reset, surviving process) a human checks the Pi by hand before the next
attempt. A slot that used its three pre-measurement aborts is cleared and closed the same way. If the orchestrator dies
mid-attempt, `stage recover` classifies the orphaned directory from its files (a started `armed_live` with no exit code
is a STOP); every other command refuses the root until then.

## 6. Outcomes, uncertainty analysis, interpretation, pilot

- **Primary (one contrast, so no multiplicity correction):** overall 3-D tracking RMSE (`tracking.overall.rmse_3d_m`, the
  whole 44 s tracking span, truth minus commanded reference at the same host time), BW - C0 paired within block,
  **recomputed from the raw armed log**, untruncated span required. Exact two-sided Wilcoxon signed-rank on the
  within-block differences, Hodges-Lehmann estimate, 95 % block bootstrap CI (10,000 resamples; each bootstrap seed is
  the first 8 bytes of the SHA-256 of `task035-mx1-analysis-1/<contrast>`), TASK-034's validated `stats.py` unchanged.
  With 8 blocks a percentile bootstrap under-covers its nominal level: the exact p is the primary evidence and the CI is
  descriptive of precision and used only in the label rule.
- **SESOI: 0.016 m**, 5 % of the pilot run's 0.322 m, chosen before any treatment data. It is a pilot-derived scale, not a
  physical requirement.
- **Label** (the TASK-034/036 rule on the 95 % CI): p < 0.05 and CI entirely beyond +/- SESOI -> "effect of at least the
  SESOI supported"; p < 0.05 with the CI excluding 0 and inside +/- SESOI -> "non-zero shift detected, smaller than the
  SESOI"; p < 0.05 and CI excluding 0 otherwise -> "non-zero shift detected; a magnitude of at least the SESOI is not
  established"; a non-significant CI inside +/- SESOI -> "no effect larger than the SESOI detected (a CI bound, not an
  equivalence test)"; otherwise "inconclusive".
- **Manipulation check (gates the interpretation):** BW - C0 in the target-clock actuator-interval P99.9 over the armed
  span. Reproduced only if the HL shift is >= +1.0 ms, at least 75 % of complete blocks are positive and the exact
  signed-rank p < 0.05.
- **Interpretation, predeclared for every label and both signs** (`interpretation_table` in the JSON;
  `analysis.interpretation`): if the manipulation is not reproduced, the tracking contrast is not interpretable as a
  timing effect whatever its label. If reproduced: *supported* + positive shift -> "timing interference degraded
  tracking by at least the SESOI on this Pi and scenario", *supported* + negative -> "BW tracked better by at least the
  SESOI; unexpected, reported as found, no mechanism claimed"; *small* and *nonzero* are worded by sign and never say
  the SESOI was reached; *within* -> "no tracking effect larger than the SESOI detected despite a reproduced timing
  degradation" (this does **not** show the metric could detect a smaller timing-induced change: no instrument positive
  control is part of this design); *inconclusive* -> "the interval is too wide to exclude an effect of the SESOI size
  in either direction; no claim either way".
- **Secondary, descriptive (paired HL and 95 % CI, no labels, no correction):** per-window RMSE (hold, step, square,
  final hold), step overshoot / rise / settling / steady-state error, estimate-vs-truth and PX4-view RMSE, actuator P99,
  stdev, fraction above 10 ms and 15 ms, deadline-miss rate, host arrival P99.9, control effort; per-condition
  frequency-at-minimum from the Pi's read-only samples. **Exploratory:** the Spearman correlation of each run's actuator
  P99.9 with its tracking RMSE, pooled over both conditions; it does not identify mediation. **Not measured:**
  sensor-to-actuator latency, control-loop execution time, any STM32 result, any physical actuation or flight.
- **Pilot decision (M1 to MX), computed by `analysis.pilot_report`:** M0 fully accepted and at least 3 of the 4 M1 slots
  accepted with no STOP; accepted BW runs pass the co-runner gates; no abort or failsafe in M1; the timing manipulation
  appears in every complete M1 block; untruncated tracking spans; and Ahmed confirms the hardware safety gates (P6, a
  typed token bound to that exact pilot report). The pilot report reads only the actuator manipulation variable, span
  completeness, failsafe count and outcome for every run, plus one C0-only figure: the spread between the two M1 C0
  runs' tracking RMSE, a descriptive variance-feasibility number that is not a gate (a large spread means MX may return
  "inconclusive", which is a reported outcome). It never reads a BW tracking value, and a test enforces that. The raw M1
  manifests do contain tracking RMSE, so the pilot blinding is by tooling and this declaration only.
- **Stage order is enforced by `stage`:** M1 refuses to start unless every M0 slot is ACCEPTED (and none STOPPED); MX
  refuses unless the pilot report is **recomputed** from the M0 and M1 roots (not trusted as a file), passes its computed
  gates for this spec, equals the supplied report, and Ahmed's P6 token for that exact report is supplied; the
  granted window id is required and recorded; the armed scenario and armed-implementation hashes are verified before any
  run. `analysis report` refuses to run while any slot is still open (one analysis, at completion).

## 7. Complete raw-evidence replay path

Per attempt directory: `stage_summary.json`, the raw preflight answers and the report, `live/{events.jsonl.gz,
manifest.json, run_summary.json}`, `pi_run/` (`px4.log`, `commands.json`, `result.json`, ULog), `platform/
platform_session.json`, `co_runner/mb_events.jsonl` (BW), the console and `armed_live` logs, and `attempt_result.json`.
**Every file in the directory except `attempt_result.json` is hashed into it.**

1. `evidence.verify_attempt` recomputes the whole verdict from those files and refuses any difference (a status cannot
   be edited without the raw files disagreeing; a C0 attempt filed under a BW slot is refused).
2. `python3 -m common_pil.armed_replay <attempt>/live/events.jsonl.gz --check-manifest <attempt>/live/manifest.json`
   reproduces each run's manifest from the raw armed log.
3. The co-runner block is replayed from `mb_events.jsonl` against the independent numpy `reference.py`.
4. `python3 -m common_pil.armed_matrix.analysis report --root evidence/runs/task035/mx1-mx --out REPORT.json`
   regenerates the schedule, re-verifies the campaign binding and every attempt, recomputes every outcome from the raw
   armed logs (never from a manifest) and writes the one report. The pilot report is `... analysis pilot --m0 ROOT
   --m1 ROOT --out PILOT.json` (it prints the P6 token for that exact report).
5. Raw runs are git-ignored under `evidence/runs/task035/`; a hash-listed summary, the report and the pilot report are
   committed, and the raw tree gets the same second and off-laptop copies as the P1 and P2 archives before any claim.

## 8. STM32H750: what exists, what is missing, and what a comparable run needs

Nothing here transfers between platforms: **the Pi result says nothing about the STM32.**

- **Exists:** `armed_live --platform stm32 --serial-device` (VID:PID-checked against `0525:a4a7`); the compile-time
  containment proof (the STM32 image has zero physical actuator-driver code); `armed_preflight.collect_stm32(dispatch)`;
  and, from TASK-027/028, a live NSH adapter `nsh_probe_confirm_prompt(device, command, deadline)` wrapped by
  `stm32_runtime._dispatch`, plus a **Disarmed** STM32 run orchestrator `stm32_runtime.run_one`. Armed evidence is TASK-027's
  5 s takeoff at a changed operating point (rev-V 480 MHz, 100 Hz HIL, `EKF2_PREDICT_US` 40000).
- **Missing (the Stage-0 / collector gap):** (1) the NSH adapter is not wired into the *armed* flow, `collect_stm32` has
  never run against a live console in an armed stage (the protocol states it is not wired); (2) there is no **armed**
  STM32 stage orchestrator equivalent to `armed_pi_stage`/`pi_armed_runtime` (attach by VID:PID, collect evidence, apply
  and read back the armed parameters without FlashFS persistence, start the MAVLink instance, run, confirm teardown);
  (3) **no STM32 Stage 0 has ever run**, the scenario was frozen from the Pi's Stage 0, so settle, takeoff, stream rates
  and the 44 s tracking span are unconfirmed at the STM32's operating point and CPU load (a 5 s armed hover is the
  longest armed evidence); (4) the flashed image must equal `armed_preflight.DEFAULT_EXPECTED["stm32"]` (git hash and
  build date), which cannot be checked without the device.
- **No matched interference is possible without firmware work:** TASK-029's STM32 configuration ran its co-runner on the
  Pi companion, not on the target; MB1 is a Linux userland program. An on-target shared-resource load would be a new
  NuttX task, i.e. a firmware change, which is outside this planning instruction.
- **What a comparable STM32 run therefore is:** an armed **C0-only baseline repeat** of the same frozen scenario
  (descriptive, transport-confounded: USB CDC versus UDP, and the non-stock operating point), needing items (1)-(4)
  above, an STM32 Stage 0 with its own predeclared gates, the two USB devices attached by VID:PID with ST-Link detached,
  and a granted window. It cannot support a BW contrast.

## 9. Hardware availability (read-only check, 2026-09-28) and the ready-to-run gate

Read-only checks from this WSL session (not independently re-verified by the reviewer): `192.168.50.2` did not answer
ping (100 % loss) and this WSL has no `192.168.50.1` address, so the direct link is not up here; Windows `usbipd list`
shows none of the STM32 devices (`0483:3748`, `1a86:7523`, `0525:a4a7`) connected (only persisted entries). Both targets
need Ahmed's physical or Windows-side action before any window. No window is open and none was requested. TASK-034's PR
#19 status was not checked (the vendored files are byte-identical either way).

**Ready-to-run gate** (all must hold before any live step, in order):

1. **Done:** three independent reviews, findings fixed, `design --freeze` run on a clean committed tree and committed
   (spec `FROZEN`, code pinned), tests green.
2. Ahmed confirms: the C0-vs-BW design and SESOI; that any treatment-plausible abort STOPs the campaign; and the physical
   safety gates (no physical-output device connected, as recorded 2026-09-24).
3. The TASK-037 lead grants a single-owner Pi window (`W-YYYY-MM-DD-RQ4-MX-M0M1` first). The Pi is reachable on the direct
   link, healthy (throttled `0x0`, uptime recorded), and no other session owns it; TASK-036 and TASK-034 are idle.

**Shortest remaining hardware sequence:** window 1 (about 45-60 min): M0 (2 Disarmed dry-run slots), then, only if M0
passes, M1 (4 armed slots) and `analysis pilot`. Ahmed reviews the pilot report and types the P6 token. Window 2 (about
2-2.5 h): MX (16 armed slots, plus retries), then `analysis report`, raw-archive copies and the results handoff. No STM32
step.

## 10. Freeze procedure and files

Files: `common_pil/armed_matrix/{design,evidence,analysis,stage,pi_session}.py`, `armed_matrix_v1.json`,
`test_armed_matrix.py`; TASK-034's `common_pil/membw/{__init__,mb1.c,mb1_spec.json,mb_placements_v2.json,metrics,
reference,stats,pi_membw}.py` vendored byte-identically at the same paths (`git` treats an identical add on both
branches as no conflict when PR #19 merges); their hashes are pinned in the spec and checked against the TASK-034
commit by a test.

After the final review: `python3 -m common_pil.armed_matrix.design --freeze` (refuses on a dirty tree) writes
`code_sha256` for the runtime code (the matrix modules, the reused armed modules and every shared module the campaign
imports, `transport`, `spec`, `telemetry`, `events`, `metrics`, `manifest_rules`, `mavlink_profile` included) and sets
`status` to `FROZEN`; `stage` and `analysis report` refuse an unfrozen spec or any pinned file that changed, and attempt
results are bound to the spec's SHA-256. A later change needs a dated amendment and a re-freeze.

## 11. Independent review, round 1 (2026-09-28): findings and dispositions

Verdict SAFE-WITH-FIXES, no blocker; nothing new can arm or send MAVLink outside the unchanged `armed_live` guard. Fixed
before freeze, each with a regression test: (1) an `armed_live` timeout or interrupt was ABORTED, not STOP; (2) an
`armed_live` refusal or missing log was INVALID; (3) platform and runner evidence was judged only for measured attempts
and a missing runner RESULT could pass as ABORTED; (4) a cleared STOP could be re-run as attempt 2, and clearing was a
side effect of a run flag; (5) teardown order could delay the PX4 runner's disarm STOP behind copy-backs; (6) stage
order and window were procedural only; (7) informative censoring by retry (heartbeat, ack, phase and deadline aborts
were retryable); (8) the interpretation was sign-blind and mapped labels wrongly; (9) the abort budget allowed a fourth
attempt; (10) evidence-chain gaps (slot/condition binding, unhashed files, un-replayed preflight, platform error,
co-runner mode taken from a self-report, a `KeyError` on an odd thread count); (11) incomplete code pins; (13) the
analysis ran on partial data. Disclosed rather than fixed: thermal and DVFS asymmetry (covariates recorded, not gated;
the contrast is the total effect); the percentile-bootstrap coverage caveat; pilot blinding by tooling only; the
window-alignment and platform values are untested on a real Pi. The reviewer could not verify sections 1-2 claims about
the Pi's earlier run (inferred, now worded so) and did not re-check the section 9 hardware observations.

## 12. Independent review, round 2 (delta review of the fixes, 2026-09-28): findings and dispositions

Verdict SAFE-WITH-FIXES: findings 1, 2, 3 (residual: a surviving PX4 is judged via the runner result, now stated), 5, 6,
8, 9, 10, 13, 14 confirmed FIXED; 4, 7, 11, 12 partly. New defects, all fixed before freeze with tests:
**N1** a BW dry run was INVALID by construction (a 20 s co-runner window against a ~16 s dry run): dry runs now use a
5 s window starting 2 s after the GO acknowledgement, with dry-run fixtures for the window; **N2** the three-abort budget
was a dead end nothing could clear (and blocked `analysis report`): a diagnosis now closes it; **N3** informative
censoring by exclusion: a measured STOP now counts in the differential test and any excluded block forces a caveat;
**N4** an orphaned attempt directory bricked the root: `stage recover`; **N5** an interrupt of the orchestrator could
orphan `armed_live`: it now gets SIGINT for its own ladder; **N6** the pilot report was trusted as a file: recomputed;
**N8** a zero shift has no direction; the "small" text no longer says "too small to matter"; **N9** an unreadable
post-run Pi state is a STOP, a truncated tracking span is an INVALID gate, ABORTED results keep the platform blockers;
**N10** the JSON and doc no longer claim per-attempt spec/reference hash checks or a platform-side PX4 check; and the
pins now cover `experiment.py` and `co_runner/{__init__,metrics,reference}.py` (found by an import-closure check that is
now a test). Disclosed, not fixed: `--window` is only format-checked against the granted-window id, the approval
tokens are hashes the tools print (friction, not authentication), and the ordering of the two STOPs in `finish_both` is
concurrent by construction but not proved by a timing test.

## 13. Independent review, round 3 (final delta review, 2026-09-28)

Verdict SAFE-TO-FREEZE: N1-N10 and the pin gaps confirmed FIXED (N1 also checked against the real 2026-09-24 Stage-0
dry-run data: a BW and a C0 M0 attempt classify ACCEPTED), the freeze was simulated in a clone with ssh/scp/ping shimmed
to fail (all 82 tests pass, the shim log empty: no test reaches the Pi), and the frozen and candidate load paths behave
as declared. Its findings, fixed before the freeze: a target-side failsafe or unknown arm state seen only in the sampled
`commander status` was INVALID (retryable) although this document called it a STOP (now a STOP); a missing uptime was
silently skipped (now a STOP); two doc overclaims (windowed footprint gates, the 2 s dry-run start). Disclosed, not
fixed: SIGTERM/SIGHUP of the orchestrator are not handled (the Pi runner's silence teardown and `stage recover` are the
backstops); an unmeasured STOP (for example an ssh drop) closes its slot permanently, so two of them would push MX below
the 7-block minimum; concurrent `stage` invocations are not locked; `pi_corunner.py` and the scenario JSONs read by
`spec.py` are unpinned but not on any executed path; the frozen spec file is not itself pinned, so its digest is
recorded in the handoff (internal handoff note).

