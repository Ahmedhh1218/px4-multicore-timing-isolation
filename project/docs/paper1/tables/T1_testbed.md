# Table 1 — Testbed, software and parameters

Sources: TASK-028 protocol §3, §5, §6; TASK-034 protocol §4, §13; TASK-035 A1/A2; `common_pil/armed_scenario_r1.json`;
`stm32_pil_harness/hil_plant_dynamics.py`; matrix4 manifests (`experiment.platform`); `evidence/task035/mx1/report.json`
(`platform_identity_constant`).

| Item | Experiment 1: disarmed timing (mb-4) | Experiment 2: closed-loop virtual plant (rq4-mx-1 A2) |
|---|---|---|
| Target | Raspberry Pi 4B, 8 GB; BCM2711, 4 × Cortex-A72, 1 MiB shared L2 | same unit |
| OS / kernel / libc | Ubuntu 22.04, 5.15.0-1106-raspi, glibc 2.35 | Ubuntu 22.04, 5.15.0-1108-raspi, glibc 2.35 |
| Governor / scheduling | ondemand (stock; no root); SCHED_OTHER, nice 0 | same |
| PX4 | v1.17.0 (d6f12ad), scumaker_pilotpi_arm64, non-lockstep; workload W1 | W1H = W1 + patch 0012 (drv_hrt.cpp only) |
| W1 changes from stock | patches 0008 (HIL battery publication throttled to 250 ms), 0010 (estimator-selector single-instance fast path) and 0011 (IMU integrator starts with a zero first interval); EKF2_PREDICT_US = 40000, EKF2_MULTI_IMU = 1, IMU_GYRO_RATEMAX = 800, SENS_IMU_MODE = 0 | same, plus THR_MDL_FAC = 1 and COM_OBL_RC_ACT = 4 (offboard loss → land) |
| Airframe | 1001 (HIL quadrotor X) | same |
| Placement | PX4 on CPUs 0–1; co-runner on CPUs 2–3 | same (PX4 thread placement observed per run) |
| Plant | custom Python 6-DOF rigid body on Windows 11 / WSL2 (Section 3.2); 1 kg, 10 ms semi-implicit Euler step, quadratic rotor thrust with scale s = 0.62 N per allocator unit, 30 ms motor lag, linear drag; no accelerometer or gyro noise, seeded magnetometer noise; no wind | same equations and constants except s = 0.754358 (hover match); neither configuration calibrated against a physical airframe |
| Link and streams | direct Ethernet, UDP; host → PX4: HIL_SENSOR 100 Hz, HIL_GPS 5 Hz, HEARTBEAT 1 Hz (host clock); PX4 → host: HIL_ACTUATOR_CONTROLS | same, plus COMMAND_LONG scenario commands, position setpoints at 25 Hz and state telemetry |
| Scenario | Disarmed hold, 300 s; primary window 20–300 s | arm, climb to 2.5 m, offboard: hold, 2 m step, three 2 m legs at 0.5 m/s closing a 2 × 2 m square, hold (44 s tracking span), land; timing over the armed span |
| Conditions | C0, CPU (L1-resident, 12 KiB/thread), BW (96 MiB/thread); 2 threads on CPUs 2–3 | C0, BW |
| Blocks | 15 randomised complete blocks (45 runs) | 8 randomised complete blocks, order balanced (16 runs) |
| Primary outcome | target-clock actuator-interval P99.9 | 3-D tracking RMSE (truth − reference) |
| SESOI | 0.5 ms | 0.016 m (5 % of a pilot run's RMSE) |
