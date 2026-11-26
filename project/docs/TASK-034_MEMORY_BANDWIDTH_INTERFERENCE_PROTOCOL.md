# TASK-034 -- Shared-memory-bandwidth interference on Raspberry Pi PX4 (RQ2): protocol

Status: **pilot v1 complete: gate P3c (positive-control detectability) FAILED, so the task stopped; the matrix was not started** (section 9.2). Design v2 has been amended and frozen for independent review (section 10); **no v2 run has been made and no Pi service has been changed.** Original status: design and host tooling declared before any flight measurement. Opened 2026-09-21.
Scope authority: *Research Plan Detailed* (M.Sc. registration), Phase 3 (multicore interference characterisation, memory-bandwidth co-runner) and RQ2. This is thesis research, not the business demo (TASK-030).
Builds on the accepted TASK-028 baseline and TASK-029 co-runner experiment. Their frozen data, contracts and claims are unchanged.
Code: `common_pil/membw/`, `common_pil/membw_run.py`, `common_pil/membw_matrix_runner.py`. Machine-readable declaration: `common_pil/membw/mb_matrix.json`. Tests: `scripts/test_common_pil.sh`.

## 1. Question and what would count as an answer

TASK-029 asked what a CPU-heavy co-runner costs PX4 on the Pi. RQ2 asks which *shared-resource* channels matter. This task asks one narrower, answerable question:

> On the Raspberry Pi 4B, does extra pressure on the **shared L2 cache and DRAM** perturb PX4's tail timing **beyond what the same amount of extra CPU work does**?

The comparison that answers it is a bandwidth co-runner (BW) against a **CPU-demand-matched compute-only control** (CPU) that runs the identical kernel on an L1-resident working set, and both against the Pi alone (C0). Nothing else is varied between BW and CPU.
The answer may be null, mixed or limited by instrumentation; each is reported as such (section 9).

## 2. What the Pi 4B can and cannot measure (design gate, checked on the live Pi, 2026-09-21)

| Quantity | Available? | Instrument | Resolution / caveat |
|---|---|---|---|
| Flight-side timing, transport-inclusive | yes | host-observed actuator arrival | ~1 ms polling resolution; adds ~1.8 ms of its own spread (p95 12.3 ms host vs 10.6 ms target) |
| Flight-side timing, PX4's own clock | yes | `HIL_ACTUATOR_CONTROLS.time_usec` (already in every manifest) | 1 us; free of host polling and transport jitter. About 28,000 intervals per 280 s window (>= the plan's 10,000 samples per condition). **Not** sensor-to-actuator latency |
| PX4 per-task execution time | yes | PX4 `perf` counters (`px4-perf`), reset at the start of the window and dumped at its end | mean/min/max/rms per counter, no percentiles |
| Delivered bandwidth | proxy only | co-runner's own per-second unit counts (bytes touched by the kernel) | kernel-visible bytes, not DRAM traffic |
| DRAM traffic, cache misses | **no** | ARMv8 PMU present (`bus_access`, `l2d_cache_refill`) but `perf_event_paranoid=4` blocks unprivileged use; changing it needs root and a system change I am not authorised to make | replaced by a victim probe (section 4) |
| CPU demand | yes | thread CPU time per second (`CLOCK_THREAD_CPUTIME_ID`), per-CPU busy fraction from `/proc/stat` | |
| Frequency, temperature, throttling | yes | `vcgencmd`, sysfs | governor is stock `ondemand` and cannot be changed without root: a disclosed confound |
| Memory pressure | yes | `/proc/pressure/{cpu,memory}`, `MemAvailable` (no swap, 7.8 GB) | |
| Scheduler / affinity | yes, unprivileged | `taskset`, `nice`; PX4 threads all `SCHED_OTHER` (no RT privilege) | eth0 IRQ affinity cannot be changed |

**Clock domains.** Host `CLOCK_MONOTONIC` (event log, window definition), Pi `CLOCK_MONOTONIC` (co-runner logs, its own T0), PX4 `hrt` (target timestamps). They are never subtracted from one another; the co-runner window is aligned to the S1 window by the GO hand-off (uncertainty about 0.1 s, reported not corrected).

## 3. Exploratory finding from accepted data (post hoc; hypothesis-generating only)

Reading the accepted TASK-028/029 manifests on the **target-clock** tail (`evidence/task034/exploratory_task029_target_clock.json`, reproducible by `common_pil/membw/exploratory_task029.py`; medians of 3 runs):

| Group | Target interval P99 (ms) | P99.9 (ms) | stdev (ms) |
|---|---|---|---|
| Pi alone (TASK-028) | 10.64 | 10.98 | 0.31 |
| B0 D4, unpinned CR1 | 10.83 | 12.66 | 0.41 |
| B0 D8, unpinned CR1 | 15.01 | 18.83 | 1.15 |
| B1 D4, isolated CR1 | 10.82 | 11.55 | 0.38 |
| B1 D8, isolated CR1 | 10.63 | 11.63 | 0.31 |

TASK-029's frozen screen used host-observed arrival p95 and the worst single gap, and reported the flight-side effect as small and mixed. The tail of PX4's own publication interval shows a much larger shift under unpinned saturating CPU load that isolation removed. This was found after the fact, was not a predeclared metric, and n = 3. It **does not amend TASK-029**, whose conclusions stand as written for the metrics it declared.
It is why this task predeclares the target-clock tail as its primary outcome, and it supplies the positive control (section 5): a condition already observed to move the tail.

## 4. Design

**Placement (identical in every condition).** PX4 confined to CPUs 0-1. Co-runner threads on CPUs 2-3, nice 0, `SCHED_OTHER`. The two never share a run queue, so scheduler contention is removed by construction and what is left between BW and CPU is the shared L2, DRAM controller and interconnect. This reuses the affinity mechanism justified in TASK-029 (B1) without its `nice`, so priority is not a factor.

**MB1 co-runner (`mb-spec-1`).** Both modes run the *same* function, an integer STREAM triad `a[i] = b[i] + 3*c[i]` (uint32, wrapping), on T threads at 100 % duty for the whole run.
- `bw`: 3 arrays of 32 MiB per thread (96 MiB, far above the shared 1 MiB L2), streaming through 1 Mi-element segments.
- `cpu`: 3 arrays of 4 KiB per thread (12 KiB, inside the 32 KiB L1d), the same number of elements per unit. Same instruction stream, no shared-cache or DRAM traffic.
CPU demand (thread CPU time) is therefore matched by construction; it is verified every run (>= 0.95 of a core per thread) and not assumed. The two modes do **not** retire equal work per second (the L1-resident control does far more; both delivered rates are reported).
Inputs are pure functions of (thread, index); the triad is idempotent so each thread's final array checksum is independent of how many passes ran and is recomputed by an independent numpy reference. Memory is bounded (<= 768 MiB, page-faulted in before the run, faults during the run counted). The process runs in its own session, is released by `GO`, stopped by `SIGTERM`, and teardown is proven by exit status, log footer and absence of a surviving process group. `SIGHUP` on the supervisor also tears down.

**Evidence that BW contends for shared memory and CPU does not (no PMU available): the victim probe.** A deterministic pointer-chase victim on core 0 (L2-resident 512 KiB and DRAM-bound 64 MiB variants) is timed alone, beside the CPU control on cores 2-3, and beside BW on cores 2-3. A working method requires BW to slow the victim by at least 10 % and the CPU control by at most 3 %.

**Positive control (pilot only).** PC: three unpinned compute threads (about 75 % of the SoC, the load level TASK-029's D8 runs used without incident), the class of condition under which section 3 saw a large tail shift. If the instrument cannot see PC, it cannot support a null result, and the task stops.

**Platform hygiene and confounds.** Recorded per run: kernel, libc, uptime, governor, per-core frequency samples, temperature, throttling flags before and after, load average, PSI, `MemAvailable`, per-CPU busy fractions, PX4 thread placement, perf window. Pi must be at most 45 C before a run.
**Quiet-Pi gate (new, from a finding):** after the Pi's reboot on 2026-09-21 the OS's `unattended-upgrades` was applying a backlog of 187 security updates and used 60-90 % of a core; this contaminated the first calibration (a two-thread control got 0.5 of a core each). Every run therefore requires the whole SoC to be at most 2 % busy over a 20 s window with a 1-minute load average of at most 0.25, waiting up to 90 minutes. The service is not stopped (that needs root and is a persistent system change) and the Pi's software may change during a long campaign; the recorded kernel and libc make any change visible. The accepted TASK-028/029 runs did not record this gate, so their Pi state at the time is not known to have been quiet.

**Unresolved platform-stability risk (a finding during design).** During the first clean recalibration the Pi hard-reset. The log has no orderly shutdown sequence; the last calibration output was written at 16:20:22, the last SSH login at 16:20:29 and the next boot began at about 16:20:52, roughly 15 s into the first run that held **all four cores at 100 %**. It came back healthy (no filesystem errors, the W1 PX4 binary unchanged) on a **new kernel** (5.15.0-1105-raspi, previously 1061), because a backlog of 187 OS updates (including the kernel and firmware packages) had finished installing eight minutes earlier and a reboot was pending. Throttle flags reset at boot and nothing else was logged.
**The cause is not established.** Plausible but untested hypotheses: a power-supply or cabling limit at peak all-core current, a defect exposed by the updated firmware or libraries, a kernel or firmware issue, an external power interruption or an unrelated event. I did not reproduce it (doing so risks repeated hard resets and SD-card corruption) and I do not claim a cause. It is recorded as an unresolved stability risk and as two platform changes (OS/kernel/firmware updates; an unexplained reset) that separate this campaign from the accepted TASK-028/029 baselines.
Precautions that hold whatever the cause: no condition loads all four cores; co-runner threads are capped at 3 in the lifecycle (`MAX_SAFE_THREADS`); calibration and every run stop on any throttle or under-voltage flag; kernel, libc and uptime are recorded per run. The accepted TASK-028/029 baselines were measured on kernel 5.15.0-1061, so TASK-034 uses only its own interleaved controls and does not compare against them. The 12-slot pilot then ran for about two hours without a reset, which is an observation and not evidence that the risk is gone.

## 4b. Calibration (clean, quiet Pi; `evidence/task034/calibration_summary.json`)

Executed 2026-09-21 on kernel 5.15.0-1105-raspi, stock `ondemand` governor, quiet gate passed, no throttling. Two earlier attempts are disclosed and not used: the first was contaminated by the background upgrade (a two-thread compute control got 0.5 of a core each), the second ended in the hard reset described above.
- The Pi's binary reproduces the numpy reference self-test values exactly.
- **CPU demand is matched.** Compute control: 1.00 of a core per thread; bw: 0.99 per thread. The control does about 7 times the element rate of a bw thread (20 GB/s vs 0.9-3.7 GB/s of kernel-visible bytes): matched CPU *time*, not matched work per second.
- **DRAM is saturated by one thread.** 1 bw thread 3.69 GB/s; 2 threads 2.81 GB/s aggregate; 3 threads 2.66 GB/s.
- **The method separates memory pressure from CPU demand (gate P2 evidence).** Victim on core 0 with two co-runner threads on cores 2-3:

| Victim | alone | beside compute control | beside bandwidth |
|---|---|---|---|
| L2-resident, 512 KiB (ns per dependent load) | 17.3 | 16.7 (0.96x) | 549 (**31.7x**) |
| DRAM-bound, 64 MiB | 152.0 | 154.8 (1.02x) | 1020 (**6.7x**) |

- Frozen gates: minimum delivered stream bandwidth is 60 % of the calibrated solo median (bw 1 thread 2.2, bw 2 threads 1.7 GB/s; compute control 12.0, 23.5, 36.0 GB/s for 1, 2, 3 threads); footprint at most 768 MiB; at most 200 minor and 0 major page faults during a run.

The bandwidth co-runner is therefore a very strong memory-system stressor (an L2-resident victim on another core is 32 times slower), far stronger than the CPU-only load of TASK-029. Whether PX4, which is mostly idle (about 16 % of one core) and has a small working set, notices is the empirical question this task exists to answer; it is not implied by the probe.

## 5. Conditions, outcomes and analysis (frozen in `mb_matrix.json`; summarised here)

Conditions: **C0** Pi alone; **CPU** compute-matched control (2 threads); **BW** bandwidth (2 threads); **PC** positive control (pilot only). Dose secondaries CPU1/BW1 (one thread) were declared conditional on calibration; calibration showed one bw thread already saturates DRAM, so they are **not planned**.

**Primary outcome:** target-clock actuator-publication interval **P99.9** (ms) per run over the frozen 20-300 s window.
**Secondary (descriptive, not confirmatory):** P99, stdev, fraction of intervals above 12 ms and 15 ms, host-observed arrival p95/P99.9, PX4 perf-counter mean/max per task, `SYS_STATUS` CPU (informational). **Descriptive only:** the single worst interval or gap (heavy-tailed).
**Confirmatory contrasts:** BW - CPU (memory effect beyond equal CPU demand), CPU - C0 (extra CPU work and its DVFS/thermal side effects), BW - C0 (total).

**Statistics.** Unit of analysis is the run. Kruskal-Wallis omnibus (reported). Two-sided Mann-Whitney per contrast, exact permutation p (ties handled) up to 12 runs per group, otherwise normal approximation with tie and continuity correction. **Holm** correction across the three contrasts. Effect sizes: Hodges-Lehmann shift (ms) and Cliff's delta, each with a percentile **bootstrap 95 % CI** (10,000 resamples of runs, fixed seed). Shapiro-Wilk is reported but the nonparametric analysis is primary. The implementation is validated against brute-force enumeration of the exact permutation distribution, closed-form chi-square survival functions and textbook examples (`test_membw.py`).
**Smallest effect of interest:** 0.5 ms (5 % of the 10 ms period). **Evidence rule:** a contrast is reported as evidence of an effect only if Holm-adjusted p < 0.05 **and** the bootstrap CI of the shift excludes 0 **and** |shift| >= 0.5 ms. If the CI lies entirely within +/- 0.5 ms the contrast is reported as "no effect larger than the SESOI detected"; otherwise "inconclusive". Range non-overlap is never evidence.

**Design and stopping rule.** Randomised complete blocks: each block holds C0, CPU and BW once, in an order drawn from a seeded RNG that depends only on (seed, block), so extending never reorders earlier blocks; Pi-alone controls are interleaved in every block. Minimum **10** valid blocks (30 valid runs). After 10, extend one block at a time up to **15** while the bootstrap CI half-width of any contrast exceeds the SESOI. The decision uses precision only, never p-values, effect signs or which condition is ahead. At 15, unresolved contrasts are reported inconclusive. No other interim looks.

**Validity, exclusions and attempts.** A run is valid only if its `cw-1.4.0` manifest validates and is primary-eligible: every frozen flight gate of `cw-1.2.0` (including no sequence anomaly and healthy estimator coverage) plus platform rules (quiet gate, no throttling, PX4 placement observed, perf window captured) plus co-runner rules (self-test, independent-reference checksums, window coverage, CPU-demand match, delivered-load minimum, bounded resources, placement observed, identity pinned to the committed files). At most two measured attempts per slot; attempts aborted before any measurement do not count but are recorded. Rejected attempts are kept, diagnosed and reported **by condition**, with a Fisher exact test on differential rejection, because differential rejection would itself bias the valid-run comparison. Sensitivity analyses (all flight-valid runs; block-paired differences) are reported next to, not instead of, the primary analysis.

## 6. Pilot and its gates (before any scale-up)

Three blocks of {C0, CPU, BW, PC} (12 slots), reported separately and never pooled into the confirmatory analysis. Gates (all must pass, else **stop and report the blocker; do not scale up**):
- **P1** at least 10 of 12 slots reach a valid run and no unexplained harness failure remains.
- **P2 (can the method separate memory pressure from CPU demand?)** calibration victim probe: BW slows the L2-resident victim by >= 10 % and the CPU control by <= 3 %; every valid BW run delivers at least the calibrated minimum bandwidth and every valid run of both modes has >= 0.95 CPU per thread.
- **P3 (is the timing metric adequate?)** target timestamps monotonic in every run; C0 between-run SD of the primary outcome <= 0.5 ms; PC exceeds the largest C0 value by >= 1 ms in every block.
- **P4** no throttling, temperature and quiet gates passed, no orphaned process, placements as declared.

## 7. Safety and scope

Pi only. Every run Disarmed on the simulated plant; no arming command, no motor, ESC, servo or propeller; the STM32 is not used, flashed or reset; no credentials in files or logs; no persistent network or security change. The Pi's `unattended-upgrades` is left alone. Any unexpected hardware state or validity failure stops the campaign for diagnosis.

## 8. Claims not made

No sensor-to-actuator latency (host and target-clock intervals are not that). No control quality or free flight: the scenario is an unarmed hold, so this says nothing about RQ4. No security overhead (RQ3: no signing, AEAD or KEM). No hardware-counted bandwidth or cache misses. No generalisation beyond the Pi 4B, this OS, kernel, `ondemand` governor and PX4 workload. No MCU result. No publication readiness.

## 9. Results

### 9.1 Calibration
Section 4b.

### 9.2 Pilot v1 (12 slots, 3 randomised blocks of C0, CPU, BW, PC; 2026-09-21; design v1 exactly as declared)

All 12 slots were filled by a valid run on the first attempt; there were **no rejected or aborted attempts**. Teardown was clean (no runner, PX4, `mb1` or `cr1` process anywhere; throttle `0x0`; the Pi stayed up throughout). Gates as declared (`evidence/task034/pilot/gate_report.json`, produced by `common_pil/membw/pilot_report.py`):

| Gate | Result | Evidence |
|---|---|---|
| P1 lifecycle | **PASS** | 12 of 12 slots valid (>= 10 required), no harness failure |
| P2 manipulation | **PASS** | victim probe: bw slows an L2-resident victim 31.7x and a DRAM-bound one 6.7x, the compute control 0.96x and 1.02x; bw delivered 2.71, 2.71, 2.84 GB/s (>= 1.7); every load run had >= 0.993 of a core per thread |
| P3a target timestamps monotonic | **PASS** | 0 backward steps in all 12 runs |
| P3b C0 between-run SD | **PASS** | 0.028 ms (limit 0.5 ms) |
| **P3c positive control detectable** | **FAIL** | PC exceeded the largest C0 by 0.48, 1.21 and 1.46 ms in blocks 1, 2, 3; the rule needs >= 1 ms in **every** block |
| P4 platform | **PASS (with caveat)** | no throttling, quiet gate passed, temperature within limit, placements as declared, clean teardown; **not** evidence that the earlier reset is understood |

**Consequence as declared:** one gate failed, so the pilot does not pass. The task stops here: the matrix was not started, no gate or condition was adjusted, and pilot data are not promoted (they are reported separately and never pooled into a confirmatory analysis).
The failure is a limit of the positive control, not of the timing metric: PC is three unpinned compute threads on four cores, so PX4 always has a free core and does not contend for a run queue. I reduced PC from six to three threads for the platform-stability reason in section 4 before the pilot, which removed the oversubscription that made the comparable TASK-029 load visible. That was my design error and it is why P3c is reported as FAIL and not re-scored.

Pilot data (n = 3 per condition; medians, [min, max]; descriptive, not confirmatory, not promoted):

| Outcome | C0 | CPU (compute-matched) | BW (bandwidth) | PC (3 unpinned compute) |
|---|---|---|---|---|
| Target interval P99.9 (ms) (primary outcome) | 11.70 [11.68, 11.73] | 12.06 [11.81, 12.44] | 19.26 [15.34, 19.64] | 12.94 [12.22, 13.19] |
| Target interval P99 (ms) | 10.83 [10.82, 10.87] | 10.66 [10.64, 10.86] | 11.26 [11.20, 11.39] | 10.77 [10.69, 10.96] |
| Target interval stdev (ms) | 0.39 | 0.33 | 0.63 | 0.41 |
| `ekf2: EKF update` mean / max (us) | 113 / 430 | 61 / 276 | 270 / 1322 | 62 / 351 |
| `mc_rate_control` mean (us) | 7.9 | 3.5 | 23.6 | 3.7 |
| Co-runner delivered kernel-visible GB/s | none | 39.3 - 40.0 | 2.71 - 2.84 | 60.0 - 60.1 |

What the pilot suggests (hypotheses for the fresh pilot and matrix, not findings):
- The bandwidth co-runner is associated with a much larger tail shift and a 2 to 7 times longer PX4 task execution time than the compute-matched control, at equal CPU demand. The 99th percentile barely moves while the 99.9th, the standard deviation and the task means do.
- **The compute control makes PX4 faster than the Pi alone** (`ekf2` mean 61 versus 113 us). This is consistent with the stock `ondemand` governor holding all cores at maximum frequency when two cores are saturated, whereas an idle Pi runs PX4 at a low clock. So the CPU - C0 contrast measures CPU load **including its frequency side effect**, not pure CPU-work interference; BW - CPU is the contrast that isolates memory pressure. The governor cannot be changed without root.
- The C0 primary outcome is very stable (SD 0.03 ms), so precision is limited by BW, not C0.
- Data from the PC blocks drift upward (12.2, 12.9, 13.2 ms) while the temperature after the run was 60 C; a thermal contribution is a hypothesis, not tested.

### 9.3 Pilot v2 attempt (2026-09-21; stopped at first failure)

Pilot v2 was started once against the frozen `mb-2` design. The first two scheduled
slots, CPU and PC2, passed all gates with successful process exits and clean
teardown. The first BW slot then failed its validity gate; the runner stopped
immediately, as required. No C0 slot and no later block were started, and no
retry was made.

The BW slot was otherwise healthy: the Pi remained at `throttled=0x0`, the quiet
gate passed, temperature was 44.3 C at teardown, the co-runner completed with
the declared load, target timestamps were present, and teardown left no target
or co-runner process. During the measurement window the host observed zero
forward sequence-gap events and zero missing frames, but **two sequence-reuse
anomalies**. In both cases the surrounding `HIL_ACTUATOR_CONTROLS` frames had
continuous target timestamps and no actuator-arrival gap; the anomaly was a
reused MAVLink sequence value (`121`) while the session's source/component
tracker had already seen that value from another decoded inbound message.

This is not evidence of a transport blackout or actuator-frame loss. It is,
however, a genuine protocol-observation ambiguity: the recorded event stream
cannot prove the ordering of all inbound messages at those points. The frozen
validity rule explicitly rejects any in-window sequence anomaly, so the BW
slot is not primary-eligible and the v2 pilot does not pass. The event evidence
does not establish whether the reuse is a PX4 multi-stream sequence property or
a target-side sequence-generation defect; no claim is made either way. A
future continuation must first source-trace or instrument that distinction,
then use the remaining declared attempt budget only if the diagnosis supports
it. The gate is not relaxed post hoc.

Pilot v2 consequence: **stop; do not scale up**. The matrix was not started,
the v2 gate report was not promoted, and no v1 or v2 results were pooled.

### 9.4 Diagnosis of the MAVLink sequence anomaly (host and source only; no Pi run; 2026-09-21)

Question: can the sequence-value reuse that rejected `pilot2-b01-BW-a1` come from something other than a target or transport
integrity problem, and is it observable enough to keep the gate honest? Nothing here changes the verdict on that slot: it stays
rejected by the frozen rule, its remaining attempt is unused, pilot v2 is not resumed, and no v1/v2 data are pooled.

**Source and build identity.** PX4 base `d6f12ad1c4f70ad3230afd7d86e971421e02fef4` with patches 0008/0010/0011 (W1-bootstrap-corrected,
`scumaker_pilotpi_arm64`); MAVLink submodule `33af200d`, pymavlink generator `fcaa2c7d` (both match the recorded build). The 0008 hunks in
`mavlink_receiver.cpp` only throttle the HIL battery publication; no patch touches sending or sequence numbering.

**Channel and instance allocation (all paths in `src/modules/mavlink/` at that commit).**
- `mavlink_main.cpp:87`: `mavlink_module_instances[MAVLINK_COMM_NUM_BUFFERS]`; `set_instance_id()` (`:246-270`) takes the lowest free slot and the
  channel is the instance id; a further instance beyond the limit is refused (`:2932`).
- `mavlink_main.cpp:112-118`: `mavlink_system.sysid/compid` are process-global, so **every instance in the process uses the same sysid/compid**.
- `mavlink_helpers.h` (v2.0 template, `_mav_finalize_message_chan_send`): the packet number is `buf[4] = status->current_tx_seq; ... status->current_tx_seq++;` on the
  per-channel `mavlink_status_t`, a plain read-modify-write done *before* `MAVLINK_START_UART_SEND` takes the send mutex.

Consequence (2a): two instances/channels sharing sysid/compid would carry independent counters and could reuse values against a tracker keyed on
(sysid, compid). Consequence (2b): a single channel written by two threads can also produce a reordered value or one value used by two different packets,
with no loss.

**Two senders on one channel.** `MavlinkReceiver` runs in its own pthread (`mavlink_receiver.cpp:3499-3512`). Its loop calls `_mission_manager.send()`,
`_parameters_manager.send()`, `_mavlink_ftp.send()` and `_mavlink_log_handler.send()` (`:3296-3308`), its `handle_message()` (`:381-401`) answers requests
(PARAM_VALUE, MISSION_*), and it sends PING and MESSAGE_INTERVAL directly (`:1738`, `:2306`), all through `_mavlink.get_channel()`, the same channel as the
main-thread streams (HEARTBEAT, HIL_ACTUATOR_CONTROLS, ATTITUDE, ...). So HIL_ACTUATOR_CONTROLS and PARAM_VALUE / MISSION_CURRENT share one counter with
no lock around the increment: the later-numbered packet can reach the wire first (a forward gap that is filled a few ms later by a "backwards" packet), and two threads can read the same value
(one value, two different packets). The same code runs on the STM32 target, whose USB CDC link is not UDP.

**Could a second instance reach the host?** In the failed run `target/commands.json` records exactly one `mavlink start` (`-u 14561 -o 14560 -t 192.168.50.1`) and both
`mavlink status` reads report one instance, channel 0, `Forwarding: Off`, UDP (14561, remote 14560), partner 192.168.50.1; PX4 reports `lost: 0` for the host stream it receives. The
host UDP transport accepts datagrams only from the configured peer. So a cross-instance or forwarded-channel collision is excluded **for that run**, by target evidence: `mavlink status` was read once at the start of the run (right after `mavlink start`) and once at the end (after the perf dump, about 309 s in) and both show the same single instance. It
is an inference from recorded commands, not a continuous observation.

**What the frozen tracker can and cannot tell apart.** It keeps only the last value per (sysid, compid) and (in cw-events-2) no payload digest and no type of the earlier holder.

| Question | Decidable from cw-events-2? |
|---|---|
| channel or instance collision | no (no channel on the wire; identical sysid/compid); only the target `mavlink status` evidence speaks to it |
| retransmission / duplicated datagram | no (no digest); partly: whether the earlier holder was an actuator frame |
| parser behaviour | no (frames arrive already parsed; the session does check unknown-dialect CRC) |
| genuine same-channel reuse vs race | no (the two are the same observation) |

The frozen rule also **drops the anomalous message** (an actuator frame lost from the interval series creates a 20 ms interval) and counts the gap before a late value as loss.
Both are measurement artefacts; they are small at 28,000 frames per run but real.

**Replay of all preserved raw logs** (`common_pil/membw/seq_diagnosis.py`; committed output `evidence/task034/sequence_diagnosis/`): 43 runs scanned, 17 sequence events in 8 runs, 7 in the frozen window in 4 runs.

| class | warm-up | window |
|---|---|---|
| forward gap of a receiver-thread message (PARAM_VALUE 5, MISSION_CURRENT 2) | 5 | 2 |
| "backwards" packet paired within 5 ms with such a gap | 5 | 2 |
| value reuse, earlier holder a different message (not an actuator frame) | 0 | 3 |
| byte-identical duplicated actuator datagram evidence | 0 | 0 |
| unpaired backwards / unclassifiable | 0 | 0 |

Exposure (runs of at least 290 s): TASK-029 Pi B1 2/8 runs, STM32+co-runner (C, USB CDC) 1/8, v2 BW 1/1, and 0 in pilot v1 (12 runs), v2 CPU, v2 PC2, B0, B_ref and STM32-alone. It is not specific to the Pi, to UDP or to bandwidth load (0/3 v1 BW runs), and the counts are too small
to attribute anything to load. Continuous actuator timing was not taken as proof of sequence integrity.

**Conclusion, with its label.** No evidence of a genuine target-side or transport integrity problem: no in-window event is a loss, every forward gap is a receiver-thread message that is
matched by a late packet, and none of the reuse cases repeats an actuator frame. What is left is an **unobservable channel-identity limitation** of the frozen tracker, consistent with (and, by source reading, possible from) the
same-channel two-sender race. The four paired gap/backwards cases (PARAM_VALUE, MISSION_CURRENT) fit the race directly. The three in-window value-reuse cases (the failed BW slot at 142.0 s and 286.0 s; one B1 run at 295.5 s) are HIL_ACTUATOR_CONTROLS reusing a value whose earlier holder was some other message that cw-events-2 did not name: they fit the race only if that holder was a receiver-thread message, and if it was a main-thread stream they would contradict it. That is not decidable from the preserved logs, and it is exactly what `cw-events-3` records; if pilot v3 shows such an event with a main-thread partner, `mb-3` blocks the run and this explanation is refuted for it. This is a code-reading and replay inference: cw-events-2 cannot prove it, PX4 was not run under a race detector, and the emitting thread is not identified.

**Smallest source-backed correction: design `mb-3`, contract `cw-1.5.0`** (section 11). It adds evidence the old tracker lacked (message type of both parties, payload digest, a closed log, target single-instance proof) and replaces "any
anomaly invalidates the run" by rules that still fail on loss, duplication, or anything the race cannot explain.

Not established: the cause of the reuse; that the race occurs at these particular moments; that pilot v3 will be free of blocking events; anything about Pi stability or memory bandwidth.

### 9.5 Pilot v3 (12 slots, 3 randomised blocks of C0, CPU, BW, PC2; design `mb-3`; 2026-09-21 22:03-23:36 EEST): sequence integrity passes, positive control FAILS

Run once with `membw_matrix_runner.py --stage pilot3` (seed `task034-pilot3-1`, design sha256 `217764d8...3d76`, placements unchanged). Pre-run: branch and PR state verified, Pi at throttle `0x0`, 37 C, load 0.15, kernel 5.15.0-1105-raspi, no PX4/MB1/co-runner/apt process, `unattended-upgrades` only as the idle signal-waiting daemon (no service was changed), ports 14560/14561 free. Post-run teardown (`evidence/task034/pilot_v3/teardown_check.json`): no PX4/MB1/CR1 process, throttle `0x0`, 36 C, no Pi reset (uptime continuous). All 12 slots were accepted on **attempt 1**, exit code 0; there is no attempts log because there was no failed or aborted attempt. Vehicle Disarmed throughout; no STM32, no service, OS or parameter change.

Gate report (`gate_report.json`, recomputed from the exact raw runs after replay of every co-runner log): **P1 lifecycle PASS** (12/12), **P2 manipulation PASS** (BW delivered 2.69-2.83 GB/s >= 1.7; minimum co-runner CPU fraction 0.93; victim probe from calibration: BW slows an L2 victim 31.7x and a DRAM victim 6.7x, CPU control 0.96x / 1.02x), **P3a target timestamps PASS** (0 defects), **P3b C0 between-run SD PASS** (0.12 ms <= 0.5), **P3c positive control FAIL**, **P4 platform PASS** (12/12 clean). Overall: **pilot v3 does not pass; the declared consequence is stop and report the methodological blocker; do not scale up.** Matrix3 was not started.

Per-run target-clock actuator-interval P99.9 (ms; pilot data, descriptive only, not promoted, not pooled):

| condition | block 1 | block 2 | block 3 |
|---|---|---|---|
| C0 | 11.629 | 11.859 | 11.816 |
| CPU | 12.555 | 12.962 | 11.984 |
| BW | 15.698 | 17.422 | 19.978 |
| PC2 | 11.260 | 11.840 | 11.787 |

**P3c:** PC2 minus the largest C0 (11.859) is -0.599 / -0.019 / -0.072 ms; every block needs >= +1 ms. The positive control produced no measurable tail effect, so, as at pilot v1, the instrument has not shown that it can see a known tail perturbation from a placement perturbation. The threshold is not changed and the result is not re-scored. (BW is 4.1-8.2 ms above C0 within its block in this pilot, and 3.1-8.0 ms above CPU; that is a hypothesis-generating pilot observation and is not a confirmatory result, and it does not repair the failed gate.)

**What the raw evidence says about PC2 (diagnosis; host analysis only, nothing retried).** The manipulation itself held: in all three PC2 runs the two spinners ran on CPUs 0-1 (observed affinity), those CPUs were 100 % busy, PX4 was confined to CPUs 0-1, and the CPU-demand check passed (>= 0.93 of a core each). PX4 nevertheless kept its 10 ms cadence at the P99.9 level. Two observations bear on why, both from the recorded data and neither tested as a cause: (i) the Linux scheduler is expected to let a waking thread preempt a 100 %-duty spinner of the same class (PX4 threads are SCHED_OTHER, nice 0, like the spinners), so run-queue sharing at this duty cycle need not delay PX4 much (not measured here); (ii) frequency is a second, opposing effect: with the `ondemand` governor the Pi idles at 800 MHz in C0 (median sampled frequency 0.8 GHz) and is at 1.8 GHz whenever a co-runner keeps cores busy, and PX4's own `ekf2` cycle averages 112-115 us in C0 against 60-65 us in CPU and PC2 (270 us in BW). A placement perturbation that also raises the clock can cancel itself in the tail. Both are hypotheses. The frozen design cannot fix the governor (no root on the Pi, and changing it would be a platform change), and a different positive control would be a new design version with a fresh pilot, for the authors to decide; this task did not design or run one.

**Sequence integrity under `cw-1.5.0` (`sequence_integrity_summary.json`).** Every slot: log closed, tracker `rt-1`/0.5 s, zero byte-identical duplicates, zero unresolved backward values, zero lost values (whole log), zero unexplained events, zero duplicate or unexplained-backward target stamps, and the target's end-of-run `mavlink status` reporting exactly one instance, channel 0, `Forwarding: Off`, UDP 14561/14560, partner 192.168.50.1 (one `mavlink start` in each record). Three of the twelve runs (b01 BW, b01 C0, b02 C0) each had one forward gap that a late packet filled within the horizon, in the window; in all three the partner was a `MISSION_CURRENT` message (receiver-thread), pairs `ATTITUDE|MISSION_CURRENT`, `HIL_ACTUATOR_CONTROLS|MISSION_CURRENT`, `MISSION_CURRENT|LOCAL_POSITION_NED`. Two of the three were the no-co-runner C0 condition, so the reorder is not caused by the memory load. The frozen `cw-1.4.0` rule would have rejected these three runs (legacy `sequence_anomalies` = 1 each; recorded as a sensitivity number). This is the prediction of the two-sender-race explanation (a receiver-thread message is always involved) observed on 3 of 3 events; it is still an inference from 3 events, and it does not identify the emitting thread.

**One unexplained observation, not gated.** In `pilot3-b02-CPU` PX4's own `mavlink status` reports `lost: 255` for the host-to-target stream (255 is what PX4's counter shows after a repeated or reordered sequence value; all other runs report `lost: 0`) and 5 fewer received messages (31794 vs 31798-31800); the host log shows 27,993 sensor sends against 27,997-27,998 in the neighbouring runs and a 54 ms maximum send gap (inside the 100 ms gate). No target-to-host sequence event occurred in that run. It is recorded, not investigated further, and does not change any gate.

Not established: why PC2 has no effect; that pilot v3's BW excess would survive a confirmatory matrix; anything about the unresolved Pi reset risk (uptime was continuous over this pilot, which is a point observation, not proof).



### 9.6 Pilot v4 (12 slots, 3 randomised blocks of C0, CPU, BW, PC3; design `mb-4`; resumed after 12.1/12.2; 2026-09-21 22:03 EEST - 2026-09-22 15:48 EEST): all gates PASS, including the positive control

Run with `membw_matrix_runner.py --stage pilot4` (seed `task034-pilot4-1`, design sha256 `c691bdcf...`, placements unchanged from v2/v3). The campaign spanned a deliberate overnight pause (6/12 slots accepted, block 2's PC3 interrupted pre-measurement -- section 12.1) and a reviewed accounting-tooling recovery (section 12.2) before the remaining 6 slots ran to completion on 2026-09-22. Pre-resume: branch/PR state, raw evidence and hashes reconfirmed; Pi at throttle `0x0`, 37 C, load1 0.08, kernel 5.15.0-1105-raspi (unchanged), no PX4/MB1/co-runner process, no listener on 14560/14561, `unattended-upgrades` idle (a burst of small package updates had finished about 10 minutes earlier -- no kernel change). The Pi had also been power-cycled once between sessions (an orderly-looking ~12 h off period, not the earlier unexplained mid-run reset pattern; not independently confirmable as deliberate from software alone). Post-run teardown (`evidence/task034/pilot_v4/teardown_check.json`): no PX4/MB1/CR1 process, throttle `0x0`, 36 C. All 12 slots accepted (block 2 PC3 on its recovered attempt 2; every other slot on attempt 1), driver exit 0. Vehicle Disarmed throughout; no STM32, no service/OS/parameter change.

Gate report (`gate_report.json`, recomputed from the exact raw runs after replay of every co-runner log): **P1 lifecycle PASS** (12/12), **P2 manipulation PASS** (BW delivered 2.70-2.80 GB/s >= 1.7; minimum co-runner CPU fraction 0.993; victim probe unchanged from calibration: BW slows an L2 victim 31.7x and a DRAM victim 6.7x), **P3a target timestamps PASS** (0 defects), **P3b C0 between-run SD PASS** (0.138 ms <= 0.5), **P3c positive control PASS**, **P4 platform PASS** (12/12 clean). Overall: **pilot v4 PASSES every declared gate.** Per the protocol this stops at the matrix4 decision gate; matrix4 is not started automatically.

**P3c, in detail.** Every PC3 run recorded >= 250 verified pulses (270/270/270, all with `exe_verified`/`stopped_verified` true) and, independently, the target-clock stream itself showed 273 intervals of >= 15 ms in every block against a required 243 (90 % of 270) -- the self-attested pulse record and the target-clock evidence agree. PC3 minus the largest C0 (11.664 ms) is +19.77 / +19.95 / +19.84 ms, far past the +1.0 ms threshold and consistent with the ~20 ms pulse duration appearing directly in the P99.9 statistic. The instrument has now demonstrably detected a known, mechanism-driven timing perturbation, which pilot v1 (PC) and pilot v3 (PC2) could not show.

Per-run target-clock actuator-interval P99.9 (ms; pilot data, descriptive only, not promoted, not pooled with any other pilot):

| condition | block 1 | block 2 | block 3 |
|---|---|---|---|
| C0 | 11.664 | 11.407 | 11.447 |
| CPU | 13.622 | 12.184 | 11.631 |
| BW | 16.163 | 16.576 | 19.504 |
| PC3 | 31.436 | 31.609 | 31.501 |

BW exceeds C0 by 4.5-8.1 ms within blocks in this pilot (hypothesis-generating only; not a confirmatory result and not evaluated against any gate).

**Sequence integrity under `cw-1.5.0`.** All 12 slots: log closed, zero lost values, zero byte-identical duplicates, zero unresolved backward values, zero unexplained events, zero duplicate or unexplained-backward target stamps, single MAVLink instance on channel 0 with forwarding off in every slot (`sequence_integrity_summary.json`). One in-window benign event across the whole pilot (`pilot4-b01-BW`: one `same_seq_distinct_message`, the frozen rule's sensitivity count is 1); every other slot has zero events of any class.

Not established: that BW's excess in this pilot survives a confirmatory matrix; anything about the Pi power-cycle between sessions (recorded, not investigated further); publication readiness.

**Matrix4 decision gate.** Pilot v4 passes; `membw_matrix_runner.require_verified_pilot` will accept `matrix4` only against this exact, replay-verified, PASSING report. Matrix4 (15 blocks, 45 runs, about six hours) is a separate, deliberate decision -- not started by this session.
## 10. Design v2 (amended after pilot v1; frozen; pilot v2 stopped after its first BW slot, see 9.3 and 9.4)

Pilot v1 stays as run and immutable: its files (`mb_matrix.json`, `mb_placements.json`, `mb1_spec.json`, `mb1.c`, `reference.py`) are pinned by hash in `evidence/task034/v1_frozen_hashes.json` and a test fails if any changes; its manifests pin them too and validate only against the v1 registry (selected by the manifest's own `matrix_id`), so a v1 result cannot be re-labelled as v2 or vice versa. Disclosure: `mb_matrix.json` received two wording-only edits after the pilot and before the pin (the power-safety note and the CPU1/BW1 "not planned" notes); no threshold, condition or gate changed. The failed P3c result and its gate report are untouched.

v2 is a versioned registry, `mb-2`: `common_pil/membw/mb_matrix_v2.json` (sha256 `eab96d7f724da94d44d9ad48850ed267f468730951947f39b7656433f91544cd`) and `common_pil/membw/mb_placements_v2.json` (sha256 `6255a85b56959967430a21858a0e3db72a8bc35da229e120f66f9ecf3edbfe83`). `mb1_spec.json`, `mb1.c` and `reference.py` are unchanged, so MB1 itself is the same workload. A v2 manifest records the design hash, stage, seed, block and scheduled run order it was produced under, and validation recomputes them.

**Amendments (each also listed in `amendments_from_v1` in the matrix file):**
1. **Positive control PC2** replaces PC: the compute-matched threads pinned to PX4's own cores 0-1 (`contended` placement), so PX4 shares both run queues with 100 %-duty spinners. Chosen by scheduler mechanism before any PC2 run and independent of the BW result; same two-core power envelope as CPU/BW; no all-core load. The **1 ms threshold is unchanged**, evaluated on fresh blocks, not loosened. Because PX4 legitimately uses about 0.25 of each of these cores, the 0.95-of-a-core matching gate cannot apply to PC2; `mb1_spec.json` is frozen by hash, so v2 declares a per-condition override in its own registry (PC2 only: spinners must get at least 0.5 of a core and deliver at least 15 GB/s of the 39 GB/s a clean two-core control delivers). The override cannot reach any other condition (tested).
2. **Fresh pilot v2** (`pilot2`): 3 new randomised blocks of {C0, CPU, BW, PC2}, new seed, gates P2-P4 unchanged. P1 now requires all 12 valid slots, rather than v1's 10/12, because the matrix prerequisite and replay-backed pilot report require complete blocks. This stricter v2 rule is declared before any v2 run. Pilot v2 is never pooled with pilot v1 or the matrix.
3. **Confirmatory analysis respects the randomised blocks.** Contrasts are formed within blocks (paired): Friedman omnibus; exact Wilcoxon signed-rank tests on the within-block differences (zeros dropped, ties by midranks, exact null by dynamic programme); the Hodges-Lehmann estimate of the paired differences with percentile bootstrap intervals that **resample whole blocks** (10,000 resamples, fixed seed); Holm across the three contrasts. The 95 % intervals are descriptive; familywise 98.33 % intervals (Bonferroni across the three confirmatory contrasts) govern magnitude claims. The unpaired v1 analysis remains only as a labelled sensitivity view. Tested: a synthetic 15-block dataset with large between-block drift and a constant 1.0 ms within-block effect gives a paired CI half-width below 0.1 ms where the unpaired analysis cannot resolve it.
4. **The 0.5 ms evidence label requires multiplicity-controlled magnitude evidence.** "Effect of at least the SESOI supported" needs Holm-adjusted p < 0.05 **and** the familywise 98.33 % CI entirely beyond +/-0.5 ms. A CI that excludes 0 but reaches into +/-0.5 ms is labelled "non-zero shift detected; a magnitude of at least the SESOI is not established". This corrects the earlier use of three separate 95 % CIs, which did not control the familywise error for claims beyond the SESOI.
5. **Fixed 15-block matrix** (`matrix2`: 45 runs, about six hours), analysed once at completion. The outcome-dependent extension rule is removed (a test asserts no extension wording remains in the v2 file or the analysis output), and there is no block-count argument on the runner. Fewer than 15 complete blocks means the analysis reports "incomplete" and produces no confirmatory inference.
6. **Resume and analysis fail closed** (`common_pil/membw/slots.py`, shared by the runner and `analyse_cli.py`). They raise, and never guess or skip, on: more than one accepted run for a slot; an accepted run bound to another design hash, stage, seed, block, condition or scheduled run order; a manifest that is missing, edited (hash differs from the one its result recorded), no longer validates, or is not primary-eligible; an accepted run without a successful process-exit record; an attempt directory without a readable result; a directory that matches no scheduled slot (stale seed, block outside 1..15, unknown condition, v1 stage name); an attempts log that names a directory that does not exist; and an exhausted measured-attempt budget (raised on resume, after the attempt that exhausted it has been recorded). A nonzero runner exit is a failed attempt even if it produced an accepted-looking result. Incomplete blocks stop the runner's prerequisite check for `matrix2` and make the analysis refuse. `matrix2` independently recomputes the pilot gates from each accepted run's hash-verified manifest and replayed raw logs, checks the calibration and teardown identities, then requires its immutable gate report to match and every gate to PASS. Each failure mode has a test.

**What v2 does not change:** the primary outcome, SESOI, contrasts, exclusion and attempt rules, hygiene gates (quiet Pi, throttle flags, no all-core load, thread cap 3), the flight gates, MB1 and its calibration, and every claim boundary in section 8.

**Still open (decisions that are not mine to make, and nothing has been done about them):** whether the Pi's `unattended-upgrades` may be held for the campaign (root, persistent); a power-supply and cable check; persistent throttle-flag logging during runs; whether to attempt a supervised reproduction of the earlier reset (I recommend against it). No Pi service was changed and no Pi run was made in this amendment.

**For the reviewer, please attack:** (a) whether PC2 is a legitimate mechanism-driven positive control and not tuning toward a pass; (b) whether a per-condition override in the v2 registry is an acceptable way to relax the matching gate for PC2 only; (c) the blocked analysis, especially the exact signed-rank with zeros dropped and the bootstrap over blocks; (d) the label rule; (e) whether 15 fixed blocks is defensible given pilot v1's spread on BW; (f) the fail-closed slot logic for holes I missed; (g) whether pilot v1 immutability is really preserved (hash pins, manifest validation under the v1 registry).

Commands (do not run without deliberate approval): `python3 common_pil/membw_matrix_runner.py --stage pilot2` (starts Pi runs), then `python3 common_pil/membw/analyse_cli.py --stage pilot2 --runs-dir evidence/runs/task034 --out evidence/task034/pilot_v2` and `python3 common_pil/membw/pilot_report.py --design mb-2` (after recording the teardown check in `evidence/task034/pilot_v2/`). The v2 gate report reads and replays accepted raw runs directly; it never trusts a separately copied CSV or manifest directory.

## 11. Design v3 (`mb-3`, contract `cw-1.5.0`): sequence-integrity amendment (host-only; pilot v3 not run)

Reason: section 9.4. `mb-2` and pilot v2 stay as recorded; `mb_matrix_v2.json` and `mb_placements_v2.json` are pinned by hash in `evidence/task034/v2_frozen_hashes.json` (pilot2 manifests bind them) and a test fails if either changes. A manifest names its `matrix_id`; `mb-1`/`mb-2` runs validate only under `cw-1.4.0` with the frozen anomaly gate, `mb-3` runs only under `cw-1.5.0`, and neither can be relabelled as the other (tests). `common_pil/membw/mb_matrix_v3.json` copies conditions, co-runner, placements, outcomes, statistics, SESOI, fixed 15 blocks, hygiene and the pilot P1-P4 gates from v2 unchanged (test) and differs by: new stages `pilot3`/`matrix3` with new seeds, the contract, and the `sequence_integrity` section. Slots and directories cannot collide with pilot2.

Instrumentation (opt-in, never the default): `PlantSession(sequence_mode="diagnostic")` writes `cw-events-3` (`common_pil/events.py`) and runs the reorder-tolerant, digest-aware tracker `rt-1` (`common_pil/seqtrack.py`, horizon 0.5 s). It emits the frozen rule's own events unchanged (so the legacy anomaly count remains as a sensitivity number), no longer drops the anomalous message (only a byte-identical duplicate is skipped), records `seq_event` classes (`forward_gap`, `late_arrival`, `same_seq_distinct_message`, `byte_identical_duplicate`, `unresolved_backward`, `loss_expired`) with the message types and digests of both parties, an `inbound_message` record for non-actuator messages, and one `seq_close`. `cw-metrics-1.2.0` adds `host_observed.sequence_integrity` and orders target intervals by the target `time_usec` (arrival-order inversions reported separately). The frozen mode is unchanged and remains the default (tests). A property test simulates PX4's shared-counter race (pure races give zero loss; injected losses are counted exactly).

`cw-1.5.0` validity (fail-closed; every rule is mutation-tested): a run is valid only if the log is closed and there is **no** byte-identical duplicate, **no** unresolved backward value, **no** lost value (whole log), **no** duplicate target `time_usec`, **no** reorder or shared value that the two-sender race cannot explain (at least one party must be a receiver-thread message type; STATUSTEXT and COMMAND_ACK are deliberately excluded because PX4 sends them from the main loop), **no** backward step of the target `time_usec` beyond what late-arriving actuator frames explain, the declared tracker identity (`rt-1`, 0.5 s) recorded in the manifest, **and** the target's own command record proves one `mavlink start`, one instance on channel 0, `Forwarding: Off` and the declared UDP endpoint (`experiment.platform.mavlink`, parsed from the existing `mavlink status`; no target-side change, no extra load). The number of benign late arrivals and their delays are recorded, not gated.

The pilot report and analysis recompute the sequence-integrity block and the target-clock defect counts from the raw event log and fail closed if the manifest differs (mutation-tested). Why validity is preserved: the primary outcome is the target-clock interval, which the correction does not touch, and it becomes more faithful (no frame is dropped, reordered frames are sorted by the target clock). Nothing that would indicate loss, duplication or a second sender is relaxed; the only events that stop invalidating a run are those that, by the source, a single channel with two sending threads produces, and only when the target proves a single instance. The rules apply identically to all conditions; rejection incidence by condition is still analysed. Limit: a genuine network reorder of two main-thread frames would be unexplained and therefore blocks the run; a race cannot be told from a same-channel counter defect, and this design does not claim to.

Consequences: the rejected `pilot2-b01-BW-a1` is not re-scored under `cw-1.5.0`; pilot v3 (`pilot3`, 3 blocks, 12 slots) must be run fresh after independent review, and `matrix3` requires a complete, replay-verified, PASSING pilot3 report. No Pi measurement was made for this amendment.

## 12. Design v4 (`mb-4`): direct, supervised instrument positive control (host-only amendment, 2026-09-22)

Pilot v3 is complete, immutable and failed P3c (section 9.5). Matrix3 was not started. TASK-034 was then handed over. The v3 design and placement bytes are pinned in `evidence/task034/v3_frozen_hashes.json`; v1/v2 pins and all pilot evidence remain untouched. No v3 run is rescored or pooled into v4.

**Scientific reason for the amendment.** PC2 was a load/placement perturbation, not a known timing perturbation. The `ondemand` governor changed clock frequency at the same time, so its lack of a tail effect does not prove the actuator-interval instrument is insensitive. V4 uses PC3 only in the fresh pilot: send `SIGSTOP` to the supervisor-owned, Disarmed PX4 process for 20 ms once per second at elapsed 25–294 s, then `SIGCONT` in a `finally` path. This is a direct perturbation of a 10 ms publication cadence; about 270 pulses fall within the 20–300 s primary window, far more than the roughly 28 tail observations needed to move the nearest-rank P99.9 of ~28,000 intervals. The actual response is still a test, not assumed. Each pulse records its scheduled slot, actual start/end, executable identity and observed Linux stopped state; at least 250 distinct, timely, 10–100 ms in-window pulses plus a clean resume are required. A missing, mistimed or failed pulse makes PC3 invalid. The pulse record is copied in `target/result.json`, SHA-bound in the manifest and replayed before the pilot gate report is trusted. A teardown path sends a rescue `SIGCONT` even after error. Only the owned PX4 PID is signalled; no root, service or persistent Pi configuration change.

The **P3c threshold remains +1.0 ms in every block against the largest C0**, and P3a/P3b/P1/P2/P4 remain. PC3 is a positive control of the *timing measurement*, not an estimate of cache/DRAM interference and not part of the confirmatory contrasts. It is not meant to mimic BW. The new `pilot4` has three separately seeded blocks of C0/CPU/BW/PC3; only a replay-verified, all-PASS pilot4 permits `matrix4`. Matrix4 still has exactly 15 complete C0/CPU/BW blocks, the identical primary outcome, SESOI, pairing, Holm/Bonferroni decisions, sequence-integrity contract (`cw-1.5.0`), placement, hygiene and stop rules. The physical Pi reset risk remains unresolved; no all-core load is introduced.

**Unrelated `lost:255` observation.** PX4 v1.17's `MavlinkReceiver::update_rx_stats()` computes a byte-sized expected sequence and, if a new value is smaller, adds 255 before subtracting. At a wrap boundary, two successive messages with sequence 255 can therefore add 255 to the displayed lost counter even though that observation by itself does not establish 255 dropped datagrams. The preserved `pilot3-b02-CPU` evidence does not include an independent host→target packet sequence trace or a target-side packet capture, so a repeated/reordered value, a host send irregularity and real transport loss cannot be distinguished conclusively. This is a source-backed interpretation of the counter, **not a finding of no loss**. V4 does not relax any traffic, target-clock, sequence-integrity or acceptance gate on its basis.

This section freezes the method **before any pilot4 measurement**. Implementation and synthetic host tests do not constitute a Pi result. A deliberate pilot4 run is the next measurement step after reviewing the patch and confirming the quiet-Pi/Disarmed preflight; no matrix4 run is justified before pilot4 passes.

### 12.1 Independent pre-run review and hardening (2026-09-22; before any pilot4 measurement)

A read-only agent that did not write the patch reviewed commit 8576a2f (verdict: safe to run; no handled failure path leaves PX4 stopped; only the owned PX4 child is ever signalled, after a liveness and `/proc/pid/exe` identity check; SIGCONT is unconditional). Confirmed findings fixed host-side before the run, with tests, and the design and controller pinned in `evidence/task034/v4_frozen_hashes.json`: (1) PC3 launch is refused unless the stage is the pilot stage that declares PC3; (2) a pre-READY preflight aborts before measurement if the pulse path cannot work (so no measured attempt is spent); (3) the pilot report requires the target-clock stream to show at least 90 % as many intervals of >= 15 ms as recorded pulses, so the self-attested pulse record cannot pass on its own; the +1.0 ms P3c gate is unchanged; (4) wording: the 20 ms pulse and the 250-pulse minimum were chosen after pilot v3 failed, by mechanism, not fitted to a number, and PC3 shows only that the pipeline sees stalls of 10 ms or more (sub-millisecond sensitivity is P3b's job). Runbook note: if the supervisor process is killed with SIGKILL during a pulse, PX4 can be left stopped; the next run's `pgrep -x px4` preflight refuses to start, and the operator must `kill -CONT` then stop that owned PX4 before any rerun.

### 12.2 Pilot4 pause recovery: a forward fix plus one named, evidence-pinned exception (2026-09-22)

Pilot4 stopped after 6/12 accepted slots when a deliberate `SIGINT` interrupted `pilot4-b02-PC3` attempt 1 during the
pre-measurement quiet-gate wait (`common_pil/pi_primary_runtime.py`'s `wait_until_quiet`), before PX4/MB1 started and before
`run_one()` ever wrote a `run_result.json` for that attempt (the first write happened later, after the quiet-gate and
cooldown waits and the preflight `pgrep` checks). `common_pil/membw/slots.py`'s own fail-closed rule then refused to resume:
an attempt directory with no readable `run_result.json` is an unconditional `SlotError`, and the same check sits inside
`pilot_report.verified_report`, so no pilot4 gate report could ever be produced while that directory stood as-is. Diagnosis:
an internal handoff note.

Two changes, both host-only, both tested, reviewed before use on the Pi (section 9.4's review-then-execute pattern repeated):

1. **Forward fix.** `pi_primary_runtime.run_one()` now writes a minimal `run_result.json`
   (`measurement_persisted_before_teardown: false`, `primary_comparative: null`, `phase: "preflight"`) immediately after
   `out_dir.mkdir()`, before any hygiene wait or network call. Every future attempt directory therefore has a readable
   result from the instant it exists, so `slots.py`'s *existing, unchanged* classification (`measured` vs `aborted`) handles
   any future pre-measurement interruption correctly with no exception needed.
2. **One named, evidence-pinned exception**, for the already-happened `pilot4-b02-PC3` interruption only, which predates the
   forward fix and will never have a `run_result.json`. `evidence/task034/pilot4_preflight_abort_exceptions.json` pins, by
   SHA-256 of their exact JSON content, that directory's `process_exit.json` (`returncode: -2`, no claimed
   `primary_comparative`) and its single matching entry in `attempts_pilot4.json` (`reached_measurement: false`,
   `measurement_error: null`). `slots.inspect_slot` accepts the exception **only** when the directory name is listed **and**
   both hashes match **and** neither `run_result.json` nor `manifest.json` exists **and** the attempts-log match is unique
   **and** the returncode is a signal death with no claimed success -- otherwise it raises exactly as before. This is not a
   general rule: 20 tests (`common_pil/membw/test_slots_preflight_abort.py`) each try to break the narrowness (wrong hash,
   wrong name, an extra manifest, an ambiguous or `reached_measurement: true` attempts-log match, a zero returncode, a
   claimed success) and confirm `SlotError` still fires; two more confirm the pinned registry's hashes match the real,
   git-ignored on-disk evidence, and that pilot4 no longer raises with this exception classifying the slot `aborted` (not
   accepted, budget untouched). The original attempt-1 directory and `attempts_pilot4.json` are unedited.

Effect: `pilot4-b02-PC3` is now `open` for a fresh attempt 2; blocks 2 and 3 correctly report incomplete; nothing about the
six already-accepted slots, the P1-P4 gates, the +1.0 ms P3c threshold, or any other TASK-034 design changed.

## 13. Matrix4: confirmatory result (design `mb-4`; 2026-09-23 15:39-21:25 EEST)

Ran `membw_matrix_runner.py --stage matrix4` once, resuming nothing (fresh stage), after pilot v4 passed every gate
(section 9.6) and a gate-report canonical-comparison bug in the shared verification tooling (`pilot_report.py`,
`membw_matrix_runner.require_verified_pilot`) was found, fixed and independently reviewed -- see
an internal handoff note. That bug (a Python-int-vs-JSON-string dict-key mismatch)
would have made `require_verified_pilot` refuse *every* completed pilot report on *every* design the first time a pilot
actually passed, which had never happened before pilot v4; the fix is a canonical JSON round-trip comparator, proven not to
weaken the check (a genuinely edited report is still rejected) and to restore exact reproducibility of the old, immutable
pilot v2/v3 reports. Pre-launch: Pi at throttle `0x0`, 36.5 C, load 0/0/0, no PX4/MB1/co-runner process, no listener on
14560/14561, no local runner already active, `require_verified_pilot` PASSED against the real, unedited `pilot_v4/gate_report.json`.

**Run.** 15 blocks x {C0, CPU, BW} = 45 runs, seed `task034-matrix4-1`, design sha256 `c691bdcf...`. All 45 slots accepted
on attempt 1 (no failed or aborted attempt at any slot); driver exit 0. Vehicle Disarmed throughout; no STM32, no
service/OS/parameter change. Post-run teardown (`evidence/task034/matrix_v4/teardown_check.json`): no PX4/MB1/CR1 process,
throttle `0x0`, 35.5 C. **Platform note, disclosed not hidden:** the Pi's kernel changed from `5.15.0-1105-raspi` (pilot v4)
to `5.15.0-1106-raspi` via an `unattended-upgrades` reboot at 11:51 EEST, four hours before matrix4 started; every one of the
45 matrix4 runs shares the same kernel throughout (confirmed per-manifest), so this is a between-campaign platform fact, not
a within-matrix4 confound, and no throttle/reset/quiet-gate failure occurred at any point.

**Evidence integrity.** All 45 manifests replay-verified against their raw logs (`manifest_consistent` true throughout);
sequence integrity clean in every run (zero lost values, zero byte-identical duplicates, zero unresolved backward values,
zero unexplained-by-race events, in-window and outside-window alike; 9 benign late arrivals and 2 benign same-seq-distinct
events total across all 45 runs, all explained by the documented two-sender race); single MAVLink instance on channel 0
with forwarding off confirmed in every run. Rejection by condition: 0 rejected/aborted attempts for C0, CPU or BW (no
differential-rejection concern; the Fisher-exact check in `analysis.json` is consequently uninformative here).

**Descriptive per-condition target-clock actuator-interval P99.9 (ms), 15 runs each:**

| condition | median | min | max | SD |
|---|---|---|---|---|
| C0 | 11.850 | 11.351 | 12.072 | 0.217 |
| CPU | 12.276 | 12.031 | 12.846 | 0.227 |
| BW | 15.423 | 13.743 | 16.714 | 0.890 |

**Confirmatory block-aware analysis** (Friedman omnibus, exact Wilcoxon signed-rank on within-block differences, paired
Hodges-Lehmann with a 10,000-resample block bootstrap, Holm across the three contrasts, Bonferroni 98.33 % familywise CIs
for magnitude claims -- exactly as frozen in section 10 amendment 3-4 and unchanged since):

- **Friedman omnibus** across C0/CPU/BW: chi-square(2) = 30.0, p = 3.06e-7.
- **memory_effect (BW vs CPU, the direct test of the bandwidth hypothesis beyond equal CPU demand):** exact signed-rank
  p = 6.10e-5 (all 15 blocks positive, w+ = 120, the minimum possible exact p at n = 15), Holm-adjusted p = 1.83e-4.
  Hodges-Lehmann paired median difference **+3.078 ms** (median paired difference +3.147 ms), 95 % CI [2.50, 3.42] ms,
  familywise 98.33 % CI **[2.34, 3.60] ms -- entirely beyond the +/-0.5 ms SESOI.**
  **Verdict: effect of at least the SESOI supported.**
- **total_effect (BW vs C0):** exact signed-rank p = 6.10e-5, Holm-adjusted p = 1.83e-4. Hodges-Lehmann **+3.599 ms**,
  familywise 98.33 % CI **[2.88, 4.21] ms -- entirely beyond the SESOI. Verdict: effect of at least the SESOI supported.**
- **cpu_effect (CPU vs C0, the DVFS/thermal-only comparison with no shared run queue):** exact signed-rank p = 6.10e-5,
  Holm-adjusted p = 1.83e-4. Hodges-Lehmann **+0.576 ms**, familywise 98.33 % CI **[0.39, 0.75] ms -- excludes zero but
  reaches into +/-0.5 ms. Verdict: non-zero shift detected; a magnitude of at least the SESOI is not established.**

**Conclusion, tied to RQ2 and stated at exactly the tier the evidence supports.** On this Raspberry Pi 4B, under this
frozen S1 unarmed HIL scenario, this MB1 bandwidth co-runner and this CPU-demand-matched control: shared-memory-bandwidth
pressure lengthens the PX4 actuator-interval P99.9 tail by a further ~3.1 ms beyond what equal CPU demand alone produces,
with a familywise-corrected confidence interval that clears the predeclared 0.5 ms smallest-effect-of-interest in every
block (15/15 positive) and survives Holm correction across all three contrasts. Equal CPU demand alone produces a smaller,
non-zero, and separately non-SESOI-established shift (~0.6 ms; plausibly DVFS/thermal, since PC3's earlier positive-control
work and this pilot's own C0/CPU medians show the `ondemand` governor keeps C0 at a lower clock than any loaded condition).
This is a genuine RQ2 finding for this platform and workload: **the bandwidth hypothesis is supported**, not merely a pilot
observation. It does not extend to the STM32, to a different governor/kernel, to armed flight, to a different co-runner
footprint, or to a claim of publication readiness by itself (SESOI, statistics and design were predeclared before this run;
sample size is 15 blocks per the plan's 10-15 target; effect sizes and uncertainty are reported; multiplicity is controlled;
what remains for a manuscript is the write-up, limitations discussion and integration with the other RQ2 conditions this
task's matrix omits by design, e.g. isolation/affinity mitigation, which is Phase 4 work, not part of this matrix).

Secondary/exploratory `perf` counter effect sizes (per-task cycle time, not gated, not part of the confirmatory claim) and
the unpaired sensitivity view are recorded in `evidence/task034/matrix_v4/analysis.json` for completeness; they are
consistent in direction with the confirmatory contrasts and are not treated as independent evidence.

Raw evidence (git-ignored): `evidence/runs/task034/matrix4-*`. Committed at the analysis checkpoint:
`evidence/task034/matrix_v4/` (analysis.json, per_run.csv, teardown_check.json). The 45 per-run manifests were subsequently
copied byte-for-byte from the preserved raw run directories into `evidence/task034/matrix_v4/manifests/` on 2026-09-24,
after all 45 raw manifest hashes matched the independent TASK-037 provenance snapshot. This archival addition changes no
run, gate, analysis, or result. Their identity remains pinned by `design_sha256` and each run's `manifest_sha256`/replay
verification in `analysis.json`; the raw logs remain necessary for independent replay.
