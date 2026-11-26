# Table A.1 — Experiment 1 pilot designs and the instrument positive control

Source: the frozen Experiment 1 ledger and positive-control records (`evidence/task037_results_package/T1_experiment_ledger.md`, `F5_rq2_positive_control_history_plotted_data.json`). Margin = positive-control P99.9 minus the largest C0 P99.9 of the same pilot, per pilot block; the rule required at least 1 ms in every block. Pilot data were never pooled with the experiment.

| Design | Runs | Positive control | Margin per block (ms) | Outcome |
|---|---|---|---|---|
| pilot v1 | 12/12 valid | three unpinned compute threads | 0.48, 1.21, 1.46 | failed |
| pilot v2 | 3 slots ran | not reached | – | stopped at the first BW slot (sequence-anomaly check) |
| pilot v3 | 12/12 valid | compute threads pinned to PX4's cores | -0.60, -0.02, -0.07 | failed |
| pilot v4 | 12/12 valid | supervised 20 ms stop of the PX4 process once per second | 19.77, 19.95, 19.84 | passed |
| Experiment 1 (mb-4) | 45 accepted | – | – | 0 rejected, 0 aborted |
