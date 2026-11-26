# T1. Experiment ledger (accepted, failed and abandoned work)

Counts are read from the cited committed source. Where only a text record exists, the row says so. Failed and abandoned methods are listed under their original labels and are never relabelled; the full narrative is in `docs/MSC_EVIDENCE_INVENTORY.md` §4.

| RQ | Work | Attempts / valid | Failed, rejected or aborted | Outcome (original label) | Source |
|---|---|---|---|---|---|
| RQ1 | TASK-028 D1 baseline | 3 + 3 accepted runs (STM32 + Pi) | earlier rejected attempts: see source | descriptive D1 | `evidence/task028_primary/summary.json`; protocol §23 |
| RQ1 | RQ1-TC1 (D1-TC) | host-only analysis, run once | - | descriptive D1-TC; independent recompute 276/276 | `evidence/rq1_tc1/rq1_tc1_v1_2026-09-30.json` |
| RQ1 | TASK-039 repeated campaign | host-timing methods + 1 pilot window | WSL QPC FAIL; native Python FAIL; compiled-C FAIL; T2 r3/r4 FAIL; pilot window STOPPED before measurement | CLOSED (time box), no RQ1 result; v3 narrowed host-side PASS only | `docs/TASK-039_CLOSURE_2026-10-03.md` and `evidence/task039_closure/PROVENANCE_INDEX.md` (PR #36 @ 512dfe0) |
| RQ2 | TASK-029 shared/heterogeneous | 26 accepted (incl. 6 reused D1 baselines) | 4 rejected, 2 aborted before measurement | descriptive (D2) | `evidence/task029_shared/summary.json` |
| RQ2 | TASK-034 pilot v1 (mb-1) | 12/12 valid | positive control P3c FAIL | FAILED pilot | `evidence/task034/pilot/gate_report.json` |
| RQ2 | TASK-034 pilot v2 | 3 slots ran | STOPPED at the first BW slot (sequence-anomaly gate) | STOPPED pilot; no committed summary (M4) | `docs/MSC_EVIDENCE_INVENTORY.md` §4 |
| RQ2 | TASK-034 pilot v3 (mb-3) | 12/12 valid | positive control P3c FAIL | FAILED pilot | `evidence/task034/pilot_v3/gate_report.json` |
| RQ2 | TASK-034 pilot v4 (mb-4) | 12/12 valid | positive control P3c PASS | pilot passed | `evidence/task034/pilot_v4/gate_report.json` |
| RQ2 | TASK-034 matrix4 (mb-4) | 45 accepted | 0 rejected, 0 aborted | confirmatory C1/C2 | `evidence/task034/matrix_v4/analysis.json` |
| RQ3 | TASK-036 P2 matrix | 38 attempts, 35 accepted | 3 invalid (S1 sequence anomalies) | qualified C3 (primary 11 blocks; 12-block sensitivity not Holm-significant) | `report_corrected_v2_2026-09-27.json` |
| RQ4 | TASK-035 rq4-mx-1 stage MX | 16 attempts, 16 accepted | 0 invalid, 0 stopped, 0 aborted | qualified C4 | `evidence/task035/mx1/report.json` |

Further failed or abandoned methods recorded only in text (TASK-026/027 bring-up, TASK-035 Stage 0/1 and A1 M1 STOP, TASK-036 P1/P2 tooling findings) are listed in `docs/MSC_EVIDENCE_INVENTORY.md` §4 and are not re-counted here.
