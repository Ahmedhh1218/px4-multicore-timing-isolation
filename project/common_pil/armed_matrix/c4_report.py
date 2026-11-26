"""Figure F12 and table T6 for the qualified RQ4 result C4 (TASK-035, `rq4-mx-1` amendment A2, stage MX).

Host-only. The ONLY input is the frozen confirmatory report `evidence/task035/mx1/report.json`. No raw log is read, no
statistic is recomputed and nothing is fitted: every plotted point and every table number is copied from the report.
The report is refused unless it is exactly that report (SHA-256, spec digest, stage, label).

    python3 -m common_pil.armed_matrix.c4_report render --report evidence/task035/mx1/report.json --out-dir evidence/task035/mx1/c4
    python3 -m common_pil.armed_matrix.c4_report check  --report evidence/task035/mx1/report.json --out-dir evidence/task035/mx1/c4

`check` re-renders into memory and requires the committed files to be byte-identical, the plotted data to equal the
report's paired differences, and every number printed in the table to equal the report value at its stated precision.
"""
import argparse
import hashlib
import io
import json
import re
import sys
from pathlib import Path

REPORT_SHA256 = "30d433b891c14dc5d4032d20382647b0f3006daa18c08b635997113cdb0adb48"
SPEC_SHA256 = "531d1c1ac0d5fbb3824bc34f3d69cb9f4a33ad43c38d55f09a26dead025bf5f8"
LABEL = "no effect larger than the SESOI detected (a CI bound, not an equivalence test)"

# The qualified wording and limitations exactly as recorded by TASK-037 (docs/MSC_EVIDENCE_INVENTORY.md, C4).
C4_WORDING = ("BW increased actuator-interval P99.9 by about 4.39 ms, while the eight-block primary analysis detected no "
              "3-D tracking-RMSE effect larger than the 0.016 m SESOI.")
LIMITATIONS = (
    "not an equivalence test (a CI bound)",
    "no timing-to-tracking positive control: it does not show the metric could detect a smaller timing-induced change",
    "the co-runner contrast is the total effect, including DVFS (uncontrolled `ondemand` governor)",
    "no STM32, physical-actuation or flight claim; one Pi 4B, PX4 W1H (A2 HRT fix), virtual actuators, simulated plant",
)
FILES = {"svg": "F12_c4_paired_blocks.svg", "data": "F12_c4_plotted_data.json", "table": "T6_c4_table.md"}


class ReportError(ValueError):
    pass


def load_report(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != REPORT_SHA256:
        raise ReportError("not the frozen C4 report (SHA-256 differs)")
    r = json.loads(raw)
    if (r.get("spec_sha256"), r.get("stage"), r.get("primary", {}).get("label")) != (SPEC_SHA256, "MX", LABEL):
        raise ReportError("report spec, stage or label is not the frozen C4 one")
    blocks = r["primary"]["blocks"]
    if r["manipulation_check"]["blocks"] != len(blocks) or len(r["primary"]["paired_differences"]) != len(blocks):
        raise ReportError("primary and manipulation do not cover the same number of complete blocks")
    # The manipulation check lists its differences without block ids: bind both lists to block ids through the
    # report's own per-run values (BW - C0 per block), so every plotted point sits at its true block.
    runs = {(x["block"], x["condition"]): x for x in r["per_run"]}
    for key, metric in (("primary", "tracking_rmse_3d_m"), ("manipulation_check", "actuator_interval_p99_9_ms")):
        per_block = [runs[(b, "BW")][metric] - runs[(b, "C0")][metric] for b in blocks]
        if any(abs(a - b) > 1e-9 for a, b in zip(per_block, r[key]["paired_differences"])):
            raise ReportError(f"{key} paired differences are not in primary.blocks order")
    return r


def plotted_data(r):
    """Exactly what F12 draws, copied from the report."""
    p, m = r["primary"], r["manipulation_check"]
    return {
        "source_report_sha256": REPORT_SHA256,
        "blocks": list(p["blocks"]),
        "primary": {"outcome": p["outcome"], "unit": "m", "contrast": p["contrast"],
                    "paired_differences": list(p["paired_differences"]), "hodges_lehmann": p["hodges_lehmann_paired"],
                    "hl_ci95": list(p["hl_ci95"]), "sesoi": p["sesoi_m"], "signed_rank_p": p["signed_rank"]["p"]},
        "manipulation": {"outcome": "actuator_interval_p99_9_ms", "unit": "ms",
                         "paired_differences": list(m["paired_differences"]),
                         "hodges_lehmann": m["hodges_lehmann_paired"], "hl_ci95": list(m["hl_ci95"]),
                         "criterion_ms": 1.0, "signed_rank_p": m["signed_rank"]["p"],
                         "reproduced": m["reproduced"]},
    }


def _fmt_p(p):
    return f"{p:.4f}" if p >= 0.001 else f"{p:.1e}"


def make_figure(r):
    """The F12 matplotlib figure, drawn only from `plotted_data(r)`."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    matplotlib.rcParams["svg.hashsalt"] = "task035-c4-f12"
    matplotlib.rcParams["svg.fonttype"] = "none"
    d = plotted_data(r)
    blocks = d["blocks"]
    fig = plt.figure(figsize=(11, 8.2))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 0.36], hspace=0.5, wspace=0.28, left=0.08, right=0.98, top=0.92,
                          bottom=0.02)
    for col, key in enumerate(("primary", "manipulation")):
        ax = fig.add_subplot(gs[0, col])
        s = d[key]
        lo, hi = s["hl_ci95"]
        ax.axhline(0.0, color="0.3", lw=0.8)
        if key == "primary":
            ax.axhspan(-s["sesoi"], s["sesoi"], color="tab:green", alpha=0.12, lw=0,
                       label=f"±SESOI ({s['sesoi']:.3f} m)")
            title = "Primary: 3-D tracking RMSE, BW − C0 (m)"
            ann = (f"HL {s['hodges_lehmann']:+.4f} m\n95% CI [{lo:+.4f}, {hi:+.4f}] m\n"
                   f"exact signed-rank p = {_fmt_p(s['signed_rank_p'])}")
        else:
            ax.axhline(s["criterion_ms"], color="tab:red", ls="--", lw=0.9,
                       label=f"manipulation criterion (+{s['criterion_ms']:.1f} ms)")
            title = "Manipulation check: actuator-interval P99.9, BW − C0 (ms)"
            ann = (f"HL {s['hodges_lehmann']:+.2f} ms\n95% CI [{lo:+.2f}, {hi:+.2f}] ms\n"
                   f"exact signed-rank p = {_fmt_p(s['signed_rank_p'])}")
        ax.axhspan(lo, hi, color="tab:blue", alpha=0.18, lw=0, label="HL 95% CI")
        ax.axhline(s["hodges_lehmann"], color="tab:blue", lw=1.4, label="Hodges-Lehmann shift")
        ax.plot(blocks, s["paired_differences"], "o", color="black", ms=6, label="paired difference per block")
        ax.set_xticks(blocks)
        ax.set_xlabel("block")
        ax.set_title(title, fontsize=10.5)
        ax.text(0.02, 0.97, ann, transform=ax.transAxes, va="top", fontsize=9,
                bbox=dict(boxstyle="round", fc="white", ec="0.7"))
        ax.legend(fontsize=8, loc="upper center", bbox_to_anchor=(0.5, -0.14), ncol=2, frameon=False)
        ax.grid(alpha=0.3)
    fig.suptitle("F12  RQ4 C4: Pi 4B virtual-plant matrix rq4-mx-1 A2 (8 blocks, BW vs C0), frozen report only",
                 fontsize=12)
    cap = fig.add_subplot(gs[1, :])
    cap.axis("off")
    lines = ["C4 (qualified): " + C4_WORDING, f"Frozen label: “{LABEL}”.", "Limitations:"]
    lines += [f"  ({i}) {x}" for i, x in enumerate(LIMITATIONS, 1)]
    lines.append(f"Source: evidence/task035/mx1/report.json (sha256 {REPORT_SHA256[:16]}…), spec {SPEC_SHA256[:16]}….")
    cap.text(0.0, 1.0, "\n".join(lines), va="top", ha="left", fontsize=9, wrap=True)
    return fig


_CLIP_ID = re.compile(r'(?<=id=")p[0-9a-f]{10}(?=")|(?<=url\(#)p[0-9a-f]{10}(?=\))')


def stable_clip_ids(svg):
    """matplotlib names each clip path by hashing its float clip rectangle, so last-bit float differences between
    machines change the id while the drawing is identical. Rename them clip0, clip1, ... in order of appearance."""
    ids = {}
    return _CLIP_ID.sub(lambda m: ids.setdefault(m.group(0), f"clip{len(ids)}"), svg)


def render_svg(r):
    """F12 as SVG text (deterministic across machines: fixed hash salt, no date or creator metadata, text kept as
    text, clip-path ids renamed by order of appearance)."""
    import matplotlib.pyplot as plt
    fig = make_figure(r)
    buf = io.StringIO()
    fig.savefig(buf, format="svg", metadata={"Date": None, "Creator": None})
    plt.close(fig)
    return stable_clip_ids(buf.getvalue())


def _row(name, x, unit, digits):
    lo, hi = x["hl_ci95"]
    u = f" {unit}" if unit else ""
    return (f"| {name} | {x['hodges_lehmann_paired']:+.{digits}f}{u} | [{lo:+.{digits}f}, {hi:+.{digits}f}]{u} "
            f"| {x['fraction_blocks_positive']:.3f} | {_fmt_p(x['signed_rank']['p'])} |")


SECONDARY_UNITS = {  # (unit, digits) for the descriptive rows; names are the report's keys
    "actuator_interval_p99_ms": ("ms", 3), "actuator_interval_stdev_ms": ("ms", 3),
    "actuator_deadline_miss_rate": ("", 5), "actuator_fraction_above_10ms": ("", 4),
    "actuator_fraction_above_15ms": ("", 5), "host_arrival_p99_9_ms": ("ms", 3),
    "tracking_rmse_3d_hold_m": ("m", 4), "tracking_rmse_3d_step_m": ("m", 4), "tracking_rmse_3d_square_m": ("m", 4),
    "tracking_rmse_3d_final_hold_m": ("m", 4), "estimate_rmse_3d_m": ("m", 4), "px4_view_rmse_3d_m": ("m", 4),
    "step_overshoot_percent": ("%", 3), "step_rise_time_10_90_s": ("s", 3), "step_settling_time_s": ("s", 3),
    "step_steady_state_error_m": ("m", 4), "control_effort_differential_rms": ("", 5),
}


def render_table(r):
    p, m = r["primary"], r["manipulation_check"]
    head = "| Contrast (BW − C0, paired within block) | Hodges-Lehmann | 95% CI | fraction of blocks positive | exact signed-rank p |"
    sep = "|---|---|---|---|---|"
    out = ["# T6  RQ4 C4: rq4-mx-1 A2 stage MX, frozen report only", "",
           f"Source: `evidence/task035/mx1/report.json` (sha256 `{REPORT_SHA256}`), spec `{SPEC_SHA256}`. "
           "Every number is copied from the report; nothing is recomputed. Generated by "
           "`python3 -m common_pil.armed_matrix.c4_report render`.", "",
           "**C4 (qualified):** " + C4_WORDING, "", f"Frozen primary label: “{LABEL}”.", "",
           "**Limitations (must travel with every use of this table):**", ""]
    out += [f"{i}. {x}" for i, x in enumerate(LIMITATIONS, 1)]
    out += ["", f"## Primary (confirmatory, {len(p['blocks'])} complete blocks, SESOI {p['sesoi_m']:.3f} m)", "", head, sep,
            _row(f"`{p['outcome']}` (primary)", p, "m", 4), "",
            "## Manipulation check (gate for interpreting the primary)", "", head, sep,
            _row("`actuator_interval_p99_9_ms` (manipulation)", m, "ms", 3), "",
            f"Criterion: {m['criterion']}. Reproduced: **{m['reproduced']}**.", "",
            "## Secondary outcomes (descriptive only, not confirmatory, no multiplicity control)", "", head, sep]
    for k, v in r["secondary_descriptive"].items():
        if not v.get("available"):
            out.append(f"| `{k}` | not available | | | |")
            continue
        unit, digits = SECONDARY_UNITS.get(k, ("", 5))
        out.append(_row(f"`{k}`", v, unit, digits))
    a = r["attempts_by_status"]
    di = r["differential_invalidity"]
    bal = r["analyzed_block_balance"]
    out += ["", "## Validity", "",
            "| Item | Value |", "|---|---|",
            f"| Attempts | {r['n_attempts']} ({', '.join(f'{k} {v}' for k, v in sorted(a.items()))}) |",
            f"| Complete blocks | {len(r['complete_blocks'])} of {len(r['complete_blocks']) + len(r['incomplete_blocks'])} (minimum {r['minimum_complete_blocks']}); incomplete {r['incomplete_blocks']} |",
            f"| Excluded blocks | {r['exclusions']['blocks_excluded']} |",
            f"| Differential invalidity (Fisher exact p) | {di['fisher_exact_p']:.3f} |",
            f"| Block order counts | {', '.join(f'{k} {v}' for k, v in sorted(bal['order_counts'].items()))} |",
            f"| Selection-risk flag | {r['selection_risk_flag']} |",
            f"| Platform identity constant | {r['platform_identity_constant']['constant']} |", "",
            "## Frequency covariate (recorded, not gated; why the contrast is a total effect including DVFS)", "",
            "| Condition | frequency readings at max | median kHz |", "|---|---|---|"]
    for c, v in sorted(r["frequency_summary_by_condition"].items()):
        out.append(f"| {c} | {v['fraction_at_max']:.3f} | {v['median_khz']:.0f} |")
    out += ["", "## Not measured in this design", ""] + [f"- {x}" for x in r["not_measured"]] + [""]
    return "\n".join(out)


def render(report_path, out_dir):
    r = load_report(report_path)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / FILES["svg"]).write_text(render_svg(r))
    (out / FILES["data"]).write_text(json.dumps(plotted_data(r), indent=1) + "\n")
    (out / FILES["table"]).write_text(render_table(r))
    return {k: hashlib.sha256((out / v).read_bytes()).hexdigest() for k, v in FILES.items()}


def check(report_path, out_dir):
    """Every problem with the committed outputs against the frozen report (empty list = consistent)."""
    r = load_report(report_path)
    out = Path(out_dir)
    problems = []
    want = {"svg": render_svg(r), "data": json.dumps(plotted_data(r), indent=1) + "\n", "table": render_table(r)}
    for k, text in want.items():
        f = out / FILES[k]
        if not f.is_file():
            problems.append(f"{FILES[k]} missing")
        elif f.read_text() != text:
            problems.append(f"{FILES[k]} differs from a fresh render of the report")
    if problems:
        return problems
    d = json.loads((out / FILES["data"]).read_text())
    if d["primary"]["paired_differences"] != r["primary"]["paired_differences"] or \
            d["manipulation"]["paired_differences"] != r["manipulation_check"]["paired_differences"]:
        problems.append("plotted paired differences differ from the report")
    svg = (out / FILES["svg"]).read_text()
    for s in (f"HL {r['primary']['hodges_lehmann_paired']:+.4f} m", f"HL {r['manipulation_check']['hodges_lehmann_paired']:+.2f} ms",
              "not an equivalence test", "positive control", "DVFS", "no STM32"):
        if s not in svg:
            problems.append(f"F12 lacks {s!r}")
    # every printed number in the table rows equals the report value rounded to the printed precision
    table = (out / FILES["table"]).read_text()
    src = {"primary": r["primary"], "manipulation": r["manipulation_check"], **r["secondary_descriptive"]}
    checked = set()
    for line in table.splitlines():
        mt = re.match(r"\| `([a-z0-9_]+)`(?: \((primary|manipulation)\))? \| ([+-][0-9.]+)[^|]*\| \[([+-][0-9.]+), ([+-][0-9.]+)\][^|]*\| ([0-9.]+) \| ([0-9.e+-]+) \|$", line)
        if not mt:
            continue
        key = mt.group(2) or mt.group(1)
        x = src[key]
        checked.add(key)
        vals = [(mt.group(3), x["hodges_lehmann_paired"]), (mt.group(4), x["hl_ci95"][0]), (mt.group(5), x["hl_ci95"][1]),
                (mt.group(6), x["fraction_blocks_positive"]), (mt.group(7), x["signed_rank"]["p"])]
        for printed, true in vals:
            digits = len(printed.split("e")[0].split(".")[1]) if "." in printed else 0
            if "e" in printed:
                ok = abs(float(printed) - true) <= abs(true) * 0.06
            else:
                ok = abs(float(printed) - true) <= 0.5 * 10 ** -digits + 1e-12
            if not ok:
                problems.append(f"T6 {key}: printed {printed} vs report {true}")
    expected = {"primary", "manipulation"} | {k for k, v in r["secondary_descriptive"].items() if v.get("available")}
    if checked != expected:
        problems.append(f"T6 rows checked {sorted(checked)} != expected {sorted(expected)}")
    for s in (C4_WORDING, LABEL, *LIMITATIONS):
        if s not in table:
            problems.append(f"T6 lacks {s[:40]!r}")
    return problems


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=("render", "check"))
    ap.add_argument("--report", required=True)
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args(argv)
    if a.action == "render":
        print(json.dumps(render(a.report, a.out_dir), indent=1))
        return 0
    problems = check(a.report, a.out_dir)
    print(json.dumps({"consistent": not problems, "problems": problems}, indent=1))
    return 0 if not problems else 1


if __name__ == "__main__":
    sys.exit(main())
