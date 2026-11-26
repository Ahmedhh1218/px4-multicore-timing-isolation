# Table A.2 — Experiment 2: every secondary outcome (bandwidth co-runner − PX4 alone, 8 blocks)

Values copied verbatim from the frozen closed-loop table `evidence/task035/mx1/c4/T6_c4_table.md` (sha256 `19700eee…`); positive blocks = frozen fraction × 8. Descriptive only, with no multiplicity control; percentile-bootstrap 95 % intervals. The primary outcome and the manipulation check are in Table 4.

| Outcome | HL shift | 95 % CI | Positive blocks |
|---|---|---|---|
| 3-D tracking RMSE, initial hold (0–6 s) | +0.0029 m | [-0.0022, +0.0084] m | 5/8 |
| 3-D tracking RMSE, step phase (6–24 s) | -0.0050 m | [-0.0169, +0.0079] m | 3/8 |
| 3-D tracking RMSE, square legs (24–36 s) | -0.0012 m | [-0.0158, +0.0132] m | 3/8 |
| 3-D tracking RMSE, final hold (36–44 s) | -0.0018 m | [-0.0160, +0.0175] m | 3/8 |
| step overshoot (percentage points) | -6.474 pp | [-14.790, +1.358] pp | 2/8 |
| step rise time, 10–90 % | +0.100 s | [-0.035, +0.253] s | 6/8 |
| step settling time (±0.15 m band) | -1.947 s | [-4.690, +0.172] s | 3/8 |
| step steady-state error (last 3 s) | -0.0022 m | [-0.0115, +0.0074] m | 3/8 |
| PX4 estimate versus plant truth, 3-D RMSE | -0.0033 m | [-0.0146, +0.0088] m | 3/8 |
| PX4 estimate versus reference, 3-D RMSE | -0.0003 m | [-0.0068, +0.0071] m | 3/8 |
| differential motor-command RMS, armed span | +0.00017 | [-0.00035, +0.00062] | 4/8 |
| actuator-interval P99 | +0.506 ms | [+0.331, +0.654] ms | 8/8 |
| actuator-interval SD | +0.172 ms | [+0.108, +0.237] ms | 8/8 |
| fraction of intervals > 10 ms | +0.0292 | [-0.0834, +0.0744] | 5/8 |
| fraction of intervals > 15 ms | +0.00118 | [+0.00087, +0.00157] | 8/8 |
| estimated fraction of missed 10 ms output slots | +0.00125 | [+0.00090, +0.00160] | 8/8 |
| host arrival-interval P99.9 | +6.116 ms | [+4.355, +6.314] ms | 8/8 |

Phase windows follow the frozen scenario. Overshoot changes are differences of percentages (pp, percentage points). The missed-slot fraction is missed / (missed + intervals) with missed = Σ max(0, round(Δt / 10 ms) − 1); it is an interval-derived estimate, not a PX4 scheduling deadline-miss count. The differential motor-command RMS is the RMS deviation of the four normalised motor commands from their mean over the armed span.
