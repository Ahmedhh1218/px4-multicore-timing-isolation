#!/usr/bin/env python3
"""Paper 1 tables generated only from frozen, sha256-pinned outputs (TASK-040). No statistic is computed: every value is
copied from its source and rounded half-up for printing.

  python3 docs/paper1/make_tables.py render   # writes docs/paper1/tables/*.md
  python3 docs/paper1/make_tables.py check    # re-renders in memory and requires byte identity with the committed files
"""
import hashlib
import json
import re
import sys
from decimal import ROUND_HALF_UP, Decimal
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/paper1/tables"
PINS = {
    "evidence/task034/matrix_v4/analysis.json": "c04acbb4a4f521a0d1080af85a8ec8117586eca107f5cda3312797bc3ad98e04",
    "evidence/task040_k1/k1_result.json": "013dd438b982079d92e517f59acedc0749f528df005e32cb466700e487788235",
    "evidence/task035/mx1/c4/T6_c4_table.md": "19700eee5df608a2bfa5cc9551b8ad3f0f227d01b9708882f5d70116b784fbfd",
    "evidence/task037_results_package/F5_rq2_positive_control_history_plotted_data.json":
        "6c411e1d874af7600b01cdc60661efa52c26ae5f3886bf66b67b55ea0c69f372",
    "evidence/task037_results_package/T1_experiment_ledger.md":
        "5c613e4b6bd934d4b9b9393b652951a5db8ed3a6f4ae05101bbba6a4a9dfe257",
}
# Appendix Table A.2: every frozen secondary outcome of Experiment 2, with reader-facing labels (frozen field -> label)
A2_ROWS = [("tracking_rmse_3d_hold_m", "3-D tracking RMSE, initial hold (0–6 s)"),
           ("tracking_rmse_3d_step_m", "3-D tracking RMSE, step phase (6–24 s)"),
           ("tracking_rmse_3d_square_m", "3-D tracking RMSE, square legs (24–36 s)"),
           ("tracking_rmse_3d_final_hold_m", "3-D tracking RMSE, final hold (36–44 s)"),
           ("step_overshoot_percent", "step overshoot (percentage points)"),
           ("step_rise_time_10_90_s", "step rise time, 10–90 %"),
           ("step_settling_time_s", "step settling time (±0.15 m band)"),
           ("step_steady_state_error_m", "step steady-state error (last 3 s)"),
           ("estimate_rmse_3d_m", "PX4 estimate versus plant truth, 3-D RMSE"),
           ("px4_view_rmse_3d_m", "PX4 estimate versus reference, 3-D RMSE"),
           ("control_effort_differential_rms", "differential motor-command RMS, armed span"),
           ("actuator_interval_p99_ms", "actuator-interval P99"),
           ("actuator_interval_stdev_ms", "actuator-interval SD"),
           ("actuator_fraction_above_10ms", "fraction of intervals > 10 ms"),
           ("actuator_fraction_above_15ms", "fraction of intervals > 15 ms"),
           ("actuator_deadline_miss_rate", "estimated fraction of missed 10 ms output slots"),
           ("host_arrival_p99_9_ms", "host arrival-interval P99.9")]
# Focused main-text Table 4: rows copied verbatim (as strings) from the frozen closed-loop table; the remaining secondary
# outcomes are Appendix Table A.2 (frozen field, reader-facing label)
T4_ROWS = [("tracking_rmse_3d_m", "3-D tracking RMSE (primary)"),
           ("actuator_interval_p99_9_ms", "actuator-interval P99.9 (manipulation check)"),
           ("actuator_interval_p99_ms", "actuator-interval P99"),
           ("actuator_interval_stdev_ms", "actuator-interval SD"),
           ("actuator_fraction_above_15ms", "fraction of intervals > 15 ms"),
           ("host_arrival_p99_9_ms", "host-observed arrival P99.9"),
           ("estimate_rmse_3d_m", "estimate-versus-truth RMSE")]
TASKS = [("ekf2", "estimator (`ekf2`)"), ("sensors", "sensor processing (`sensors`)"),
         ("rate_control", "rate controller"), ("att_control", "attitude controller"),
         ("control_allocator", "control allocator"), ("commander", "commander")]
SECONDARY = [("p99_ms", "P99 interval (ms)", 2), ("stdev_ms", "interval SD (ms)", 2),
             ("frac_gt_12ms", "fraction of intervals > 12 ms", 4), ("frac_gt_15ms", "fraction of intervals > 15 ms", 4),
             ("max_ms", "longest interval (ms)", 2), ("host_p99_9_ms", "host-observed arrival P99.9 (ms)", 2)]


def load(rel, raw=False):
    p = ROOT / rel
    digest = hashlib.sha256(p.read_bytes()).hexdigest()
    if digest != PINS[rel]:
        sys.exit(f"refusing: {rel} sha256 {digest} != pinned {PINS[rel]}")
    return p.read_text() if raw else json.loads(p.read_text())


def table_4main(t6):
    rows = {}
    for line in t6.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if line.startswith("| `") and len(cells) == 5:
            rows[cells[0].split("`")[1]] = cells[1:]
    freq = {c[0]: c[1:] for c in ([x.strip() for x in l.strip().strip("|").split("|")] for l in t6.splitlines())
            if c[0] in ("BW", "C0")}
    primary_label = next(l for l in t6.splitlines() if l.startswith("Frozen primary label:")).strip()
    lim_head = t6.index("**Limitations (must travel with every use of this table):**")
    limits = [l.strip() for l in t6[lim_head:].splitlines()[1:] if re.match(r"\d\. ", l.strip())][:4]
    if len(limits) != 4:
        sys.exit("refusing: expected four frozen limitations in T6")
    attempts = next(l for l in t6.splitlines() if l.startswith("| Attempts |")).split("|")[2].strip()
    lines = ["# Table 4 — Closed-loop experiment: primary outcome, manipulation check and actuator timing (bandwidth co-runner − PX4 alone)",
             "",
             "Values copied verbatim from the frozen closed-loop table `evidence/task035/mx1/c4/T6_c4_table.md` (sha256 `19700eee…`), "
             "itself generated from `evidence/task035/mx1/report.json` (sha256 `30d433b8…`); positive blocks = frozen fraction × 8. "
             "Paired within 8 complete blocks. Every other frozen secondary outcome is in Appendix Table A.2.",
             "",
             "| Outcome | HL shift | 95 % CI (percentile bootstrap) | Positive blocks | Exact signed-rank p |",
             "|---|---|---|---|---|"]
    for key, label in T4_ROWS:
        hl, c, fb, p = rows[key]
        k = Decimal(fb) * 8
        if k != k.to_integral_value():
            sys.exit(f"refusing: fraction of blocks positive {fb} is not a multiple of 1/8")
        shown_p = p if key in ("tracking_rmse_3d_m", "actuator_interval_p99_9_ms") else "descriptive"
        lines.append(f"| {label} | {hl} | {c} | {int(k)}/8 | {shown_p} |")
    attempts_ok = attempts.startswith("16 (ABORTED 0, ACCEPTED 16, INVALID 0, STOPPED 0)")
    if not attempts_ok:
        sys.exit(f"refusing: unexpected attempt record {attempts!r}")
    ghz = lambda khz: f"{Decimal(khz) / Decimal(1000000):.1f}"
    lines += ["",
              "All 16 runs accepted on the first attempt (no abort, invalid or stopped run). "
              f"Frequency covariate (recorded, not gated): fraction of readings at the maximum, BW {freq['BW'][0]} and C0 {freq['C0'][0]}; "
              f"median {ghz(freq['BW'][1])} and {ghz(freq['C0'][1])} GHz. "
              "p-values are shown only for the primary outcome and the manipulation check; the other rows are descriptive.",
              "",
              f"The frozen analysis labelled the primary {primary_label.removeprefix('Frozen primary label: ')} "
              "That label is kept for provenance only; the interval is not a validated bound and ±0.016 m is not an equivalence margin "
              "(Section 4.3). The contrast is a total effect that includes the governor's response; one Pi 4B, PX4 W1H, virtual "
              "actuators and a simulated plant.",
              ""]
    return "\n".join(lines)


def r(x, nd):
    q = Decimal(1).scaleb(-nd)
    out = str(Decimal(repr(x)).quantize(q, rounding=ROUND_HALF_UP))
    return out[1:] if out.startswith("-") and Decimal(out) == 0 else out


def ci(v, nd):
    return f"[{r(v[0], nd)}, {r(v[1], nd)}]"


def table_s(a):
    an = a["analysis"]
    sec = an["secondary_paired_effect_sizes_no_inference"]
    perf = an["exploratory_perf_counter_effect_sizes"]["counters"]
    prim = an["contrasts"]
    lines = [
        "# Table S — Disarmed timing experiment: where the shift sits in the interval distribution, and inside PX4",
        "",
        "Source: `evidence/task034/matrix_v4/analysis.json` (sha256 `c04acbb4…`), design `mb-4`. Generated by "
        "`docs/paper1/make_tables.py`. Medians, shifts and intervals are copied from the analysis; the BW/CPU ratios in Panel B are "
        "derived from the unrounded medians. Paired Hodges–Lehmann (HL) shifts with 95 % "
        "block-bootstrap intervals over 15 blocks.",
        "",
        "**Panel A: interval distribution (declared secondaries; descriptive, no inference, no multiplicity control).** "
        "The P99.9 row is the frozen primary, shown with its 95 % interval for comparison; its Bonferroni-adjusted intervals are in Table 2.",
        "",
        "| Outcome | BW − CPU | CPU − C0 | BW − C0 |",
        "|---|---|---|---|",
    ]
    order = ("memory_effect", "cpu_effect", "total_effect")
    lines.append("| **P99.9 interval (ms), primary** | " + " | ".join(
        f"{r(prim[k]['hodges_lehmann_paired'], 2)} {ci(prim[k]['hl_ci95'], 2)}" for k in order) + " |")
    for key, label, nd in SECONDARY:
        lines.append(f"| {label} | " + " | ".join(
            f"{r(sec[key][k]['hodges_lehmann_paired'], nd)} {ci(sec[key][k]['hl_ci95'], nd)}" for k in order) + " |")
    lines += [
        "",
        "**Panel B: PX4 perf-counter mean elapsed duration of instrumented work-item regions (µs; exploratory, declared without p-values and outside the Holm family).** "
        "Elapsed duration is not isolated CPU execution and may include pre-emption or waiting. Window means from PX4's `perf` counters; medians over 15 runs per condition, and the paired BW − CPU HL with its 95 % interval.",
        "",
        "| Task | C0 | CPU | BW | BW − CPU (HL, 95 % CI) | BW / CPU |",
        "|---|---|---|---|---|---|",
    ]
    for key, label in TASKS:
        c = perf[f"perf_{key}_avg_us"]
        m = c["medians"]
        me = c["memory_effect"]
        lines.append(f"| {label} | {r(m['C0'], 1)} | {r(m['CPU'], 1)} | {r(m['BW'], 1)} | "
                     f"{r(me['hodges_lehmann_paired_us'], 1)} {ci(me['hl_ci95'], 1)} | {r(m['BW'] / m['CPU'], 1)} |")
    lines += ["",
              "The BW/CPU ratio is computed from the unrounded condition medians (a derived descriptive, not a statistic of the design); printed medians may not reproduce it exactly. "
              "That CPU < C0 in every task is consistent with the stock `ondemand` governor raising the clock under load, and was not tested as a cause.",
              ""]
    return "\n".join(lines)


def table_k1(k):
    p = k["paired_bw_minus_c0"]
    rate, p999 = p["w_offboard_rate_hz"], p["w_offboard_interval_p99_9_ms"]
    rates = [x["w_offboard"]["rate_hz"] for x in k["runs"]]
    spans = [x["w_offboard"]["window_s"] for x in k["runs"]]
    hosts = [x["host"]["host_send_rate_hz"] for x in k["runs"]]
    lines = [
        "# Table K1 — Closed-loop experiment: sensor-data cadence logged by PX4 and the host/Pi timescale (post hoc, exploratory)",
        "",
        "Source: `evidence/task040_k1/k1_result.json` (sha256 `013dd438…`), method and criteria in `evidence/task040_k1/README.md` "
        "(declared before computation). Pi-clock window: PX4's own OFFBOARD span. Frozen analyses are unchanged.",
        "",
        "| Quantity | Value |",
        "|---|---|",
        f"| runs assessable (hash-matched ULog, integration-span check, no dropout overlapping the window) | {k['summary']['assessable']} / {k['summary']['runs']} |",
        f"| host send rate, host clock (Hz), range over runs | {r(min(hosts), 2)}–{r(max(hosts), 2)} |",
        f"| logged `sensor_combined` publication rate, Pi clock (Hz), range over runs | {r(min(rates), 2)}–{r(max(rates), 2)} |",
        f"| PX4 OFFBOARD span on the Pi clock for the host's 44.0 s reference (s), range | {r(min(spans), 2)}–{r(max(spans), 2)} |",
        f"| publication rate, median C0 / BW (Hz) | {r(rate['c0_median'], 2)} / {r(rate['bw_median'], 2)} |",
        f"| publication rate, paired BW − C0 HL (Hz); blocks + / −; exact p (descriptive screen) | {r(rate['hodges_lehmann'], 2)}; "
        f"{rate['blocks_positive']} / {rate['blocks_negative']}; {r(rate['signed_rank']['p'], 2)} |",
        f"| sensor-stamp interval P99.9, paired BW − C0 HL (ms); blocks +; exact p | {r(p999['hodges_lehmann'], 2)}; "
        f"{p999['blocks_positive']}/8; {r(p999['signed_rank']['p'], 2)} (sensor-input boundary, not the actuator tail; Section 5.6) |",
        "",
    ]
    return "\n".join(lines)


def t6_rows(t6):
    rows = {}
    for line in t6.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if line.startswith("| `") and len(cells) == 5:
            rows[cells[0].split("`")[1]] = cells[1:]
    return rows


def table_a1(pc, ledger):
    """Experiment 1 pilot designs: the frozen positive-control margins (per pilot block) and the ledger's run counts."""
    led = {}
    for line in ledger.splitlines():
        c = [x.strip() for x in line.strip().strip("|").split("|")]
        if len(c) == 6 and c[0] == "RQ2" and c[1].startswith("TASK-034"):
            led[c[1]] = c[2:5]
    want = ["TASK-034 pilot v1 (mb-1)", "TASK-034 pilot v2", "TASK-034 pilot v3 (mb-3)", "TASK-034 pilot v4 (mb-4)",
            "TASK-034 matrix4 (mb-4)"]
    if sorted(led) != sorted(want):
        sys.exit(f"refusing: unexpected Experiment 1 ledger rows {sorted(led)}")
    margins = {}
    for p in pc["pilots"]:
        tag = p["pilot"].split("\n")[0]
        vals = [p["per_block_ms"][k] for k in sorted(p["per_block_ms"], key=int)]
        margins[tag] = (", ".join(r(v, 2) for v in vals), p["status"])
    control = {"v1": "three unpinned compute threads", "v3": "compute threads pinned to PX4's cores",
               "v4": "supervised 20 ms stop of the PX4 process once per second"}
    lines = ["# Table A.1 — Experiment 1 pilot designs and the instrument positive control",
             "",
             "Source: the frozen Experiment 1 ledger and positive-control records "
             "(`evidence/task037_results_package/T1_experiment_ledger.md`, `F5_rq2_positive_control_history_plotted_data.json`). "
             "Margin = positive-control P99.9 minus the largest C0 P99.9 of the same pilot, per pilot block; the rule required "
             "at least 1 ms in every block. Pilot data were never pooled with the experiment.",
             "",
             "| Design | Runs | Positive control | Margin per block (ms) | Outcome |",
             "|---|---|---|---|---|"]
    for key, tag in (("TASK-034 pilot v1 (mb-1)", "v1"), ("TASK-034 pilot v2", "v2"), ("TASK-034 pilot v3 (mb-3)", "v3"),
                     ("TASK-034 pilot v4 (mb-4)", "v4")):
        runs, fail, _ = led[key]
        if tag in margins:
            m, status = margins[tag]
            lines.append(f"| pilot {tag} | {runs} | {control[tag]} | {m} | {'passed' if status == 'PASS' else 'failed'} |")
        else:
            lines.append(f"| pilot {tag} | {runs} | not reached | – | stopped at the first BW slot (sequence-anomaly check) |")
    runs, fail, _ = led["TASK-034 matrix4 (mb-4)"]
    lines += [f"| Experiment 1 (mb-4) | {runs} | – | – | {fail} |", ""]
    return "\n".join(lines)


def table_a2(t6):
    rows = t6_rows(t6)
    lines = ["# Table A.2 — Experiment 2: every secondary outcome (bandwidth co-runner − PX4 alone, 8 blocks)",
             "",
             "Values copied verbatim from the frozen closed-loop table `evidence/task035/mx1/c4/T6_c4_table.md` (sha256 `19700eee…`); "
             "positive blocks = frozen fraction × 8. Descriptive only, with no multiplicity control; percentile-bootstrap 95 % "
             "intervals. The primary outcome and the manipulation check are in Table 4.",
             "",
             "| Outcome | HL shift | 95 % CI | Positive blocks |",
             "|---|---|---|---|"]
    for key, label in A2_ROWS:
        hl, c, fb, _ = rows[key]
        k = Decimal(fb) * 8
        if k != k.to_integral_value():
            sys.exit(f"refusing: fraction of blocks positive {fb} is not a multiple of 1/8")
        hl, c = hl.replace(" %", " pp"), c.replace(" %", " pp")
        lines.append(f"| {label} | {hl} | {c} | {int(k)}/8 |")
    lines += ["",
              "Phase windows follow the frozen scenario. Overshoot changes are differences of percentages (pp, percentage points). "
              "The missed-slot fraction is missed / (missed + intervals) with missed = Σ max(0, round(Δt / 10 ms) − 1); it is an "
              "interval-derived estimate, not a PX4 scheduling deadline-miss count. The differential motor-command RMS is the RMS "
              "deviation of the four normalised motor commands from their mean over the armed span.",
              ""]
    return "\n".join(lines)


def render():
    return {"T4_closed_loop_main.md": table_4main(load("evidence/task035/mx1/c4/T6_c4_table.md", raw=True)),
            "T_S_tail_pertask.md": table_s(load("evidence/task034/matrix_v4/analysis.json")),
            "T_K1_input_cadence.md": table_k1(load("evidence/task040_k1/k1_result.json")),
            "TA1_pilot_history.md": table_a1(load("evidence/task037_results_package/F5_rq2_positive_control_history_plotted_data.json"),
                                             load("evidence/task037_results_package/T1_experiment_ledger.md", raw=True)),
            "TA2_closed_loop_secondary.md": table_a2(load("evidence/task035/mx1/c4/T6_c4_table.md", raw=True))}


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "check"
    files = render()
    if mode == "render":
        OUT.mkdir(parents=True, exist_ok=True)
        for name, text in files.items():
            (OUT / name).write_text(text)
        print("rendered", sorted(files))
    else:
        bad = [n for n, t in files.items() if not (OUT / n).exists() or (OUT / n).read_text() != t]
        if bad:
            sys.exit(f"not byte-identical: {bad}")
        print("byte-identical:", sorted(files))


if __name__ == "__main__":
    main()
