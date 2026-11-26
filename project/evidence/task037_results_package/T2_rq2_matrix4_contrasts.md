# T2. RQ2 matrix4 (mb-4) contrasts: target-clock actuator-interval P99.9

15 paired blocks, 45 accepted runs, fixed design analysed once (`evidence/task034/matrix_v4/analysis.json`). SESOI 0.5 ms.

| Contrast | Paired HL (ms) | 95 % CI (ms) | Familywise 98.33 % CI (ms) | Holm p | Blocks positive | Frozen verdict |
|---|---|---|---|---|---|---|
| CPU − C0 | 0.576 | [0.438, 0.724] | [0.390, 0.748] | 0.00018 | 100 % | non-zero shift detected; a magnitude of at least the SESOI is not established (familywise 98.33% CI reaches into +/-SESOI) |
| BW − CPU | 3.078 | [2.504, 3.419] | [2.342, 3.605] | 0.00018 | 100 % | effect of at least the SESOI supported (familywise 98.33% CI entirely beyond +/-SESOI) |
| BW − C0 | 3.599 | [2.954, 4.097] | [2.882, 4.208] | 0.00018 | 100 % | effect of at least the SESOI supported (familywise 98.33% CI entirely beyond +/-SESOI) |

| Condition | Median P99.9 (ms) | Min | Max |
|---|---|---|---|
| C0 | 11.850 | 11.351 | 12.072 |
| CPU | 12.276 | 12.031 | 12.846 |
| BW | 15.423 | 13.743 | 16.714 |

Friedman (15 blocks, 3 conditions): Q = 30.0, p = 3.1e-07.
