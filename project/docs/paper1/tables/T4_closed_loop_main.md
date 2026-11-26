# Table 4 — Closed-loop experiment: primary outcome, manipulation check and actuator timing (bandwidth co-runner − PX4 alone)

Values copied verbatim from the frozen closed-loop table `evidence/task035/mx1/c4/T6_c4_table.md` (sha256 `19700eee…`), itself generated from `evidence/task035/mx1/report.json` (sha256 `30d433b8…`); positive blocks = frozen fraction × 8. Paired within 8 complete blocks. Every other frozen secondary outcome is in Appendix Table A.2.

| Outcome | HL shift | 95 % CI (percentile bootstrap) | Positive blocks | Exact signed-rank p |
|---|---|---|---|---|
| 3-D tracking RMSE (primary) | -0.0027 m | [-0.0109, +0.0052] m | 4/8 | 0.5469 |
| actuator-interval P99.9 (manipulation check) | +4.389 ms | [+3.057, +5.678] ms | 8/8 | 0.0078 |
| actuator-interval P99 | +0.506 ms | [+0.331, +0.654] ms | 8/8 | descriptive |
| actuator-interval SD | +0.172 ms | [+0.108, +0.237] ms | 8/8 | descriptive |
| fraction of intervals > 15 ms | +0.00118 | [+0.00087, +0.00157] | 8/8 | descriptive |
| host-observed arrival P99.9 | +6.116 ms | [+4.355, +6.314] ms | 8/8 | descriptive |
| estimate-versus-truth RMSE | -0.0033 m | [-0.0146, +0.0088] m | 3/8 | descriptive |

All 16 runs accepted on the first attempt (no abort, invalid or stopped run). Frequency covariate (recorded, not gated): fraction of readings at the maximum, BW 0.978 and C0 0.003; median 1.8 and 0.8 GHz. p-values are shown only for the primary outcome and the manipulation check; the other rows are descriptive.

The frozen analysis labelled the primary “no effect larger than the SESOI detected (a CI bound, not an equivalence test)”. That label is kept for provenance only; the interval is not a validated bound and ±0.016 m is not an equivalence margin (Section 4.3). The contrast is a total effect that includes the governor's response; one Pi 4B, PX4 W1H, virtual actuators and a simulated plant.
