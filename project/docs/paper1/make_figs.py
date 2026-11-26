#!/usr/bin/env python3
"""Paper 1 Figs. 2, 3 and 5 in one journal-neutral style, as SVG and vector PDF (TASK-040, gate G7).

Host-only. No inferential statistic is recomputed and no raw log is read. The plotted values come from the unchanged frozen
plotted-data functions applied to the SHA-256-pinned frozen inputs:
- Fig. 2, Fig. 3: `pd_f2`, `pd_f3` of evidence/task037_results_package/make_results_package.py, on the mb-4
  per_run.csv and analysis.json;
- Fig. 5: `common_pil.armed_matrix.c4_report.load_report` + `plotted_data`, on the frozen MX report.json.
Each existing plotted-data dict must also equal the committed frozen `*_plotted_data.json` (itself pinned), or the render is
refused. Fig. 3b additionally shows arithmetic BW-minus-CPU differences at four recorded quantiles for every one of
the 15 paired blocks, derived without a fitted curve or new inference from the pinned `per_run.csv`. The generated
`Fig3_tail_profile_plotted_data.json` records every displayed value. Styling uses one font size, single/double-column
widths and greyscale; the captions in manuscript/08_figures_tables.md carry interpretation limits.

  python3 docs/paper1/make_figs.py render
  python3 docs/paper1/make_figs.py check     (re-render in memory; outputs byte-identical, sources unchanged)
"""
import csv
import hashlib
import importlib.util
import io
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs/paper1/figures"
sys.path.insert(0, str(ROOT))

PKG = "evidence/task037_results_package"
INPUTS = {  # same pins as make_results_package.INPUTS / c4_report.REPORT_SHA256 / task035 c4 README
    "mb4_per_run": ("evidence/task034/matrix_v4/per_run.csv",
                    "dbe75c00cd895ec502072e38136fdf75db1968c0bf5a6ae6ae3ae529f831bf6a"),
    "mb4_analysis": ("evidence/task034/matrix_v4/analysis.json",
                     "c04acbb4a4f521a0d1080af85a8ec8117586eca107f5cda3312797bc3ad98e04"),
    "mx1_report": ("evidence/task035/mx1/report.json",
                   "30d433b891c14dc5d4032d20382647b0f3006daa18c08b635997113cdb0adb48"),
    "f12_data": ("evidence/task035/mx1/c4/F12_c4_plotted_data.json",
                 "a6407a353626a805412a0d41d5fbd4a7dc0e2ad3ebcfd7b37c38dcbfd1ac8ea2"),
    "generator": (f"{PKG}/make_results_package.py", None),   # hash recorded, not pinned (code, not data)
}
FROZEN_PD = {"fig2": f"{PKG}/F2_rq2_matrix4_paired_blocks_plotted_data.json",
             "fig3": f"{PKG}/F3_rq2_matrix4_contrasts_plotted_data.json",
             "fig5": "evidence/task035/mx1/c4/F12_c4_plotted_data.json"}
NAMES = {"fig2": "Fig2_studyA_paired_blocks", "fig3": "Fig3_studyA_contrasts", "fig5": "Fig5_studyB_paired_differences"}
QUANTILES = (("p50_ms", "P50"), ("p95_ms", "P95"), ("p99_ms", "P99"), ("p99_9_ms", "P99.9"))

COL1, COL2 = 3.5, 7.16        # single- and double-column widths (in), common to most two-column templates
FONT = 8
CI95_LW, CIFW_LW = 3.0, 1.0


def sha(b):
    return hashlib.sha256(b).hexdigest()


def tail_profile(rows):
    """Pair only within recorded blocks; do not estimate an effect or interpolate quantiles."""
    indexed = {}
    for row in rows:
        key = (int(row["block"]), row["condition"])
        if key in indexed:
            sys.exit(f"duplicate matrix4 run in Fig. 3b: {key}")
        indexed[key] = row
    blocks = sorted({b for b, _ in indexed})
    if len(rows) != 45 or blocks != list(range(1, 16)) or any(
            {(b, arm) for arm in ("C0", "CPU", "BW")} - indexed.keys() for b in blocks):
        sys.exit("Fig. 3b requires exactly 15 complete three-arm blocks")
    pairs = []
    for b in blocks:
        cpu, bw = indexed[b, "CPU"], indexed[b, "BW"]
        pairs.append({"block": b, "bw_minus_cpu_ms": [float(bw[k]) - float(cpu[k]) for k, _ in QUANTILES]})
    return {"quantile_fields": [k for k, _ in QUANTILES], "quantile_labels": [v for _, v in QUANTILES],
            "pairs": pairs, "description": "descriptive arithmetic differences; no new test or interval"}


def load():
    pins = {}
    for key, (path, want) in INPUTS.items():
        b = (ROOT / path).read_bytes()
        if want is not None and sha(b) != want:
            sys.exit(f"refusing: {path} sha256 {sha(b)} != pinned {want}")
        pins[key] = {"path": path, "sha256": sha(b)}
    for key, path in FROZEN_PD.items():
        pins[f"frozen_plotted_data_{key}"] = {"path": path, "sha256": sha((ROOT / path).read_bytes())}
    spec = importlib.util.spec_from_file_location("mrp", ROOT / INPUTS["generator"][0])
    mrp = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mrp)
    from common_pil.armed_matrix import c4_report
    D = {"mb4_per_run": list(csv.DictReader(io.StringIO((ROOT / INPUTS["mb4_per_run"][0]).read_text()))),
         "mb4_analysis": json.loads((ROOT / INPUTS["mb4_analysis"][0]).read_text())}
    pd = {"fig2": mrp.pd_f2(D), "fig3": mrp.pd_f3(D),
          "fig5": c4_report.plotted_data(c4_report.load_report(ROOT / INPUTS["mx1_report"][0]))}
    for key, path in FROZEN_PD.items():
        if json.loads((ROOT / path).read_text()) != pd[key]:
            sys.exit(f"refusing: plotted data for {key} differs from the frozen {path}")
    pd["fig3"]["tail_profile"] = tail_profile(D["mb4_per_run"])
    return pd, pins


def _mpl():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    matplotlib.rcParams.update({
        "svg.hashsalt": "task040-paper1-figs", "svg.fonttype": "none", "pdf.fonttype": 42,
        "font.family": "DejaVu Sans", "font.size": FONT, "axes.titlesize": FONT, "axes.labelsize": FONT,
        "xtick.labelsize": FONT - 1, "ytick.labelsize": FONT - 1, "legend.fontsize": FONT - 1,
        "axes.linewidth": 0.6, "xtick.major.width": 0.6, "ytick.major.width": 0.6,
        "axes.spines.top": False, "axes.spines.right": False, "lines.solid_capstyle": "butt"})
    return plt


def _ci_glyph(ax, pos, hl, ci95, cifw=None, vertical=False):
    """The shared interval glyph: thin = familywise CI (if any), thick = 95 % CI, open circle = HL."""
    for ci, lw in ((cifw, CIFW_LW), (ci95, CI95_LW)):
        if ci is None:
            continue
        xy = ([pos, pos], ci) if vertical else (ci, [pos, pos])
        ax.plot(*xy, color="k", lw=lw, zorder=3)
    ax.plot([pos] if vertical else [hl], [hl] if vertical else [pos], "o", color="w", mec="k", mew=1.0, ms=5, zorder=4)


def fig2(pd, plt):
    fig, ax = plt.subplots(figsize=(COL1, 2.6))
    for _, v in sorted(pd["blocks"].items(), key=lambda kv: int(kv[0])):
        ax.plot(range(3), [v[c] for c in ("C0", "CPU", "BW")], color="0.30", lw=0.6, marker="o", ms=2)
    ax.set_xticks(range(3), ["C0\nPX4 alone", "CPU\n12 KiB/thread", "BW\n96 MiB/thread"])
    ax.set_xlim(-0.3, 2.3)
    ax.set_ylabel("run-level P99.9 interval (ms)")
    ax.grid(axis="y", color="0.9", lw=0.5)
    ax.set_axisbelow(True)
    return fig


def fig3(pd, plt):
    fig, (ax, tail) = plt.subplots(1, 2, figsize=(COL2, 2.9), gridspec_kw={"wspace": 0.36})
    fig.subplots_adjust(bottom=0.31)
    s = pd["sesoi_ms"]
    ax.axvspan(-s, s, color="0.93", lw=0, label=f"±SESOI ({s} ms)")
    ax.axvline(0, color="0.5", lw=0.6)
    n = len(pd["contrasts"])
    for i, c in enumerate(pd["contrasts"]):
        _ci_glyph(ax, n - 1 - i, c["hl"], c["ci95"], c["ci_familywise"])
    ax.set_yticks(range(n), [c["label"] for c in reversed(pd["contrasts"])])
    ax.set_ylim(-0.6, n - 0.4)
    ax.set_xlabel("paired HL shift in actuator-interval P99.9 (ms)")
    ax.set_title("(a) Paired shifts in P99.9", loc="left")
    fig.legend(handles=_legend(plt, sesoi=f"±SESOI ({s} ms)", familywise=True), loc="lower center",
               bbox_to_anchor=(0.5, 0.01), ncol=4, frameon=False, handlelength=1.6, columnspacing=0.9)
    profile = pd["tail_profile"]
    tail.axhline(0, color="0.5", lw=0.6)
    for pair in profile["pairs"]:
        tail.plot(range(len(QUANTILES)), pair["bw_minus_cpu_ms"], color="0.52", lw=0.65,
                  marker="o", ms=2.2, alpha=0.78)
    tail.set_xticks(range(len(QUANTILES)), profile["quantile_labels"])
    tail.set_xlim(-0.2, len(QUANTILES) - 0.8)
    tail.set_ylabel("BW − CPU run-level quantile (ms)")
    tail.set_title("(b) BW − CPU by quantile, 15 blocks", loc="left")
    tail.set_xlabel("run-level actuator-interval quantile")
    return fig


def _legend(plt, sesoi, familywise):
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    h = [Line2D([], [], color="w", marker="o", mec="k", ms=5, ls="", label="HL shift"),
         Line2D([], [], color="k", lw=CI95_LW, label="95 % CI")]
    if familywise:
        h.append(Line2D([], [], color="k", lw=CIFW_LW, label="Bonferroni 98.33 % CI"))
    h.append(Patch(color="0.93", label=sesoi))
    return h


def fig5(pd, plt):
    from matplotlib.lines import Line2D
    fig, axes = plt.subplots(1, 2, figsize=(COL2, 2.5), gridspec_kw={"wspace": 0.32})
    blocks = pd["blocks"]
    hl_x = max(blocks) + 1.2
    for ax, key in zip(axes, ("manipulation", "primary")):
        s = pd[key]
        ax.axhline(0, color="0.5", lw=0.6)
        if key == "primary":
            ax.axhspan(-s["sesoi"], s["sesoi"], color="0.93", lw=0)
            for bound in (-s["sesoi"], s["sesoi"]):
                ax.axhline(bound, color="0.75", lw=0.45)
            ax.set_ylabel("Δ tracking RMSE, BW − C0 (m)")
            ax.set_title("(b) Tracking RMSE (primary outcome)", loc="left")
            leg = _legend(plt, f"pilot-derived ±{s['sesoi']} m reference", familywise=False)
        else:
            ax.axhline(s["criterion_ms"], color="k", ls="--", lw=0.8)
            ax.set_ylabel("Δ P99.9 interval, BW − C0 (ms)")
            ax.set_title("(a) Timing-manipulation check", loc="left")
            leg = _legend(plt, "", familywise=False)[:2] + [
                Line2D([], [], color="k", ls="--", lw=0.8, label=f"criterion (+{s['criterion_ms']} ms)")]
        ax.plot(blocks, s["paired_differences"], "o", color="0.25", ms=3.5, zorder=3)
        _ci_glyph(ax, hl_x, s["hodges_lehmann"], s["hl_ci95"], vertical=True)
        ax.set_xticks(list(blocks) + [hl_x], [str(b) for b in blocks] + ["HL"])
        ax.set_xlabel("block")
        ax.set_xlim(min(blocks) - 0.6, hl_x + 0.6)
        leg = [Line2D([], [], color="0.25", marker="o", ms=3.5, ls="", label="paired difference")] + leg
        ax.legend(handles=leg, loc="upper center", bbox_to_anchor=(0.5, -0.24), ncol=2, frameon=False,
                  handlelength=1.6, columnspacing=1.0)
    axes[0].set_ylim(bottom=min(0, axes[0].get_ylim()[0]))
    return fig


_CLIP = re.compile(r'(?<=id=")p[0-9a-f]{10}(?=")|(?<=url\(#)p[0-9a-f]{10}(?=\))')


def _save(fig, plt):
    sb = io.StringIO()
    fig.savefig(sb, format="svg", metadata={"Date": None, "Creator": None}, bbox_inches="tight", pad_inches=0.02)
    ids = {}
    svg = _CLIP.sub(lambda m: ids.setdefault(m.group(0), f"clip{len(ids)}"), sb.getvalue())
    svg = ("\n".join(line.rstrip() for line in svg.splitlines()) + "\n").encode()
    pb = io.BytesIO()
    fig.savefig(pb, format="pdf", metadata={"CreationDate": None, "Creator": None, "Producer": None},
                bbox_inches="tight", pad_inches=0.02)
    plt.close(fig)
    return svg, pb.getvalue()


def build():
    pd, pins = load()
    plt = _mpl()
    out, figs = {}, {}
    for key, fn in (("fig2", fig2), ("fig3", fig3), ("fig5", fig5)):
        svg, pdf = _save(fn(pd[key], plt), plt)
        out[f"{NAMES[key]}.svg"], out[f"{NAMES[key]}.pdf"] = svg, pdf
        figs[key] = {"svg": f"{NAMES[key]}.svg", "svg_sha256": sha(svg), "pdf": f"{NAMES[key]}.pdf",
                     "pdf_sha256": sha(pdf), "plotted_data_equals": FROZEN_PD[key]}
    profile_bytes = (json.dumps(pd["fig3"]["tail_profile"], indent=1, sort_keys=True) + "\n").encode()
    out["Fig3_tail_profile_plotted_data.json"] = profile_bytes
    figs["fig3"]["additional_descriptive_panel"] = {"data": "Fig3_tail_profile_plotted_data.json",
                                                     "sha256": sha(profile_bytes),
                                                     "source": INPUTS["mb4_per_run"][0]}
    import matplotlib
    prov = {"generator": "docs/paper1/make_figs.py", "matplotlib": matplotlib.__version__, "inputs": pins,
            "figures": figs, "note": "existing panels equal frozen plotted-data files; Fig. 3b consists only of arithmetic paired differences from the pinned per_run.csv, with no new inference"}
    out["Fig2_3_5_provenance.json"] = (json.dumps(prov, indent=1, sort_keys=True) + "\n").encode()
    return out


def main(argv):
    mode = argv[1] if len(argv) > 1 else ""
    if mode not in ("render", "check"):
        sys.exit(__doc__)
    out = build()
    if mode == "render":
        for name, b in out.items():
            (OUT / name).write_bytes(b)
        print("\n".join(f"wrote {name}" for name in out))
        return 0
    bad = [n for n, b in out.items() if not (OUT / n).exists() or (OUT / n).read_bytes() != b]
    print("check: OK" if not bad else f"check: DIFFER {bad}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
