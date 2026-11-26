# Table K1 — Closed-loop experiment: sensor-data cadence logged by PX4 and the host/Pi timescale (post hoc, exploratory)

Source: `evidence/task040_k1/k1_result.json` (sha256 `013dd438…`), method and criteria in `evidence/task040_k1/README.md` (declared before computation). Pi-clock window: PX4's own OFFBOARD span. Frozen analyses are unchanged.

| Quantity | Value |
|---|---|
| runs assessable (hash-matched ULog, integration-span check, no dropout overlapping the window) | 16 / 16 |
| host send rate, host clock (Hz), range over runs | 100.00–100.00 |
| logged `sensor_combined` publication rate, Pi clock (Hz), range over runs | 95.49–99.24 |
| PX4 OFFBOARD span on the Pi clock for the host's 44.0 s reference (s), range | 44.51–46.39 |
| publication rate, median C0 / BW (Hz) | 97.03 / 97.17 |
| publication rate, paired BW − C0 HL (Hz); blocks + / −; exact p (descriptive screen) | 0.08; 4 / 4; 0.95 |
| sensor-stamp interval P99.9, paired BW − C0 HL (ms); blocks +; exact p | 1.40; 5/8; 0.31 (sensor-input boundary, not the actuator tail; Section 5.6) |
