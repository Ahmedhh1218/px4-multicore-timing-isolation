#!/usr/bin/env python3
"""Paper 1 Fig. 5: one frozen RQ4 MX C0 run (the lowest block number; chosen by rule, not by outcome).

The frozen TASK-035 plotting code is the starting point. The paper renderer restores the
full interval range in the timeline and histogram; the source's 20 ms display cap omitted
one 24.814 ms interval. No analysis result is recalculated or changed.

Linkage:
- the raw log's sha256 must equal `per_run[...].log_sha256` in the frozen `evidence/task035/mx1/report.json` (pinned);
- the manifest must replay from the log (`armed_replay --check-manifest`).

The raw log is git-ignored and preserved in the private TASK-035 archive, so the figure is reproducible by anyone holding that archive.

  python3 docs/paper1/make_f4.py render --root evidence/runs/task035/mx1-mx
  python3 docs/paper1/make_f4.py check  --root evidence/runs/task035/mx1-mx
"""
import argparse
import hashlib
import io
import json
import subprocess
import sys
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
matplotlib.rcParams["svg.hashsalt"] = "task040-f4"
matplotlib.rcParams["pdf.fonttype"] = 42   # embedded TrueType, as Figs. 2, 3, 5 (JSA artwork: fonts embedded)

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from common_pil import armed_plot, armed_spec  # noqa: E402
from common_pil.armed_events import load_armed_log  # noqa: E402
from common_pil.armed_metrics import armed_window  # noqa: E402

REPORT = ROOT / "evidence/task035/mx1/report.json"
REPORT_SHA = "30d433b891c14dc5d4032d20382647b0f3006daa18c08b635997113cdb0adb48"
OUT = ROOT / "docs/paper1/figures"


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


W_IN, H_IN = 7.16, 7.4      # double-column width; text set to 6.5-7.5 pt at print size
LEGEND_LOC = {"Tracking error": "upper right"}  # placement only


def plotted_fingerprint(fig):
    """SHA-256 over every plotted array (line x/y data, collection offsets, bar/patch geometry) in drawing order."""
    import numpy as np
    h = hashlib.sha256()
    for ax in fig.axes:
        for ln in ax.get_lines():
            for arr in ln.get_data():
                h.update(np.asarray(arr, dtype=float).tobytes())
        for c in ax.collections:
            h.update(np.asarray(c.get_offsets(), dtype=float).tobytes())
        for pt in ax.patches:
            h.update(np.asarray(pt.get_path().vertices, dtype=float).tobytes())
            h.update(np.asarray(pt.get_patch_transform().get_matrix(), dtype=float).tobytes())
    return h.hexdigest()


def journal_style(fig):
    """Text and size only, applied to the unchanged TASK-035 drawing:
    - the internal run title (suptitle) and the diagnostic footer (phases, failsafe count, clock-domain note; the
      clock domains are in Fig. 1 and the caption) are removed;
    - the plotter's "deadline miss" wording is relabelled to the paper's term for the same frozen quantity
      (rq4-metrics-1: missed / (missed + intervals), missed = sum max(0, round(dt / 10 ms) - 1)), values unchanged;
    - the figure is resized to double-column width and every text is set to print at 6.5-7.5 pt; to fit that width,
      the top-down legend's "PX4 estimate (LOCAL_POSITION_NED)" is shortened to "PX4 estimate" (the caption's term),
      two legends are moved, the histogram title and label are wrapped, and column 0 is widened."""
    if fig._suptitle is not None:
        fig._suptitle.set_visible(False)
    footer = [ax for ax in fig.axes if not ax.axison]
    for ax in footer:
        ax.set_visible(False)
    fig.set_size_inches(W_IN, H_IN)
    # Letter panels in visual reading order. The source creates the down-axis
    # panel before the tracking-error panel, so creation order differs from
    # page order for (d) and (e).
    panel_by_axis = {0: "a", 1: "b", 2: "c", 3: "e", 4: "d", 5: "f", 6: "g"}
    for axis_index, ax in enumerate(fig.axes):
        if not ax.get_visible():
            continue
        ax.grid(False)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        for line in ax.lines:
            col = line.get_color()
            if col == armed_plot.TRUTH:
                line.set_color("#374151")
            elif col == armed_plot.EST:
                line.set_color("#9a5f46")
            elif col == armed_plot.REF:
                line.set_color("#171717")
        for loc in ("left", "center"):           # the plotter titles its panels with loc="left"
            title = ax.get_title(loc=loc)
            if title:
                ax.set_title("Interval histogram" if axis_index == 6 else title, loc=loc, fontsize=7.5)
        ax.xaxis.label.set_fontsize(7)
        ax.set_xlabel(ax.get_xlabel().replace("interval [ms] (target clock)", "interval (ms)")
                      .replace("tracking time [s] (host monotonic clock, origin = Offboard confirmed)", "tracking time (s)")
                      .replace("tracking time [s] (host)", "tracking time (s)")
                      .replace("time since arm [s] (x: host arrival; y: interval of target time_usec)", "time since arm (s)")
                      .replace("[s]", "(s)").replace("[m]", "(m)"))
        ax.yaxis.label.set_fontsize(7)
        ax.set_ylabel(ax.get_ylabel().replace("[ms]", "(ms)").replace("[m]", "(m)"))
        if axis_index == 6:
            ax.set_ylabel("count (log)")
        ax.tick_params(labelsize=6.5)
        for t in ax.texts:
            t.set_fontsize(6.5)
            t.set_text(t.get_text().replace("1.5 period (deadline miss)", "15 ms threshold (1.5 nominal periods)"))
        leg = ax.get_legend()
        if leg is not None:
            for t in leg.get_texts():
                t.set_fontsize(6.5)
                label = t.get_text().replace("PX4 estimate (LOCAL_POSITION_NED)", "PX4 estimate")
                label = "plant truth" if label in ("ground truth (plant)", "truth") else label
                t.set_text(label.replace("3D", "3-D"))
            for h in leg.legend_handles:
                if hasattr(h, "get_color") and hasattr(h, "set_color"):
                    col = h.get_color()
                    if col == armed_plot.TRUTH:
                        h.set_color("#374151")
                    elif col == armed_plot.EST:
                        h.set_color("#9a5f46")
                    elif col == armed_plot.REF:
                        h.set_color("#171717")
            if axis_index in (1, 2, 3):
                leg.remove()
                title = ax.get_title(loc="left")
                ax.set_title(f"({panel_by_axis[axis_index]}) {title}", loc="left", fontsize=7.5)
                continue
            where = LEGEND_LOC.get(ax.get_title(loc="left"))
            if where:
                leg.set_loc(where)
            if ax.get_title(loc="left") == "north position vs reference":
                # The three-across legend crossed the descending trajectory at the right edge.
                # Stack it in the empty middle of the hold phase, below the y≈2 m traces.
                handles = leg.legend_handles
                labels = [t.get_text() for t in leg.get_texts()]
                leg.remove()
                ax.legend(handles, labels, fontsize=6.5, frameon=False, ncol=1,
                          loc="center", bbox_to_anchor=(0.48, 0.52))
        if axis_index in panel_by_axis:
            title = ax.get_title(loc="left")
            ax.set_title(f"({panel_by_axis[axis_index]}) {title}", loc="left", fontsize=7.5)
    # the footer row keeps its gridspec share; give it ~nothing so the panels use the space
    gs = fig.axes[0].get_subplotspec().get_gridspec()
    gs.set_height_ratios([1, 1, 1, 1.05, 0.01])
    gs.set_width_ratios([1.3, 1, 1])
    fig.axes[0].yaxis.labelpad = 1.0
    eng = fig.get_layout_engine()
    if eng is not None:
        eng.set(w_pad=0.06)
    # Name the reference phases above the north-position panel (text only; the phase boundaries are the plotter's
    # own vertical rules at 6, 24 and 36 s of the frozen 44 s reference).
    north = fig.axes[1]
    for x0, x1, name in ((0, 6, "hold"), (6, 24, "2 m step"), (24, 36, "square legs"), (36, 44, "hold")):
        north.text((x0 + x1) / 2, 1.0, name, transform=north.get_xaxis_transform(), ha="center", va="bottom",
                   fontsize=6.5, color="#555555")
    north.set_title(north.get_title(loc="left"), loc="left", fontsize=7.5, pad=11)
    down = fig.axes[3]
    down.set_ylabel("down (m), NED")


def show_full_tail(timeline, histogram, intervals):
    """Correct the source plotter's 20 ms display cap without changing any interval."""
    if not len(intervals) or not np.all(np.isfinite(intervals)):
        sys.exit("refusing: no finite actuator intervals for Fig. 5")
    displayed = np.asarray(timeline.lines[0].get_ydata(), dtype=float)
    if not np.array_equal(displayed, intervals):
        sys.exit("refusing: Fig. 5 timeline does not match the raw interval series")
    original_ceiling = float(timeline.get_ylim()[1])
    timeline.set_ylim(0, max(20.0, float(np.max(intervals)) * 1.06))
    for patch in list(histogram.patches):
        patch.remove()
    counts, edges, _ = histogram.hist(intervals, bins=60, color="#374151")
    if (int(np.sum(counts)) != len(intervals) or edges[0] > np.min(intervals)
            or edges[-1] < np.max(intervals) or timeline.get_ylim()[1] <= np.max(intervals)):
        sys.exit("refusing: Fig. 5 omits or clips actuator intervals")
    return {"interval_count": len(intervals), "max_interval_ms": float(np.max(intervals)),
            "original_timeline_ceiling_ms": original_ceiling,
            "display_timeline_ceiling_ms": float(timeline.get_ylim()[1]),
            "histogram_count": int(np.sum(counts))}


def armed_intervals(log):
    events = log.events
    t_arm, t_dis = armed_window(events)
    frames = [e for e in events if e["kind"] == "actuator_received" and e.get("armed")
              and t_arm is not None and t_arm <= e["t_monotonic"] <= (t_dis or events[-1]["t_monotonic"])]
    if len(frames) < 3:
        sys.exit("refusing: too few armed actuator frames for Fig. 5")
    return np.diff(np.asarray([e["target_time_usec"] for e in frames], dtype=float)) / 1e3


def build(root, fmt="svg"):
    if sha(REPORT) != REPORT_SHA:
        sys.exit("refusing: report.json is not the frozen report")
    rep = json.loads(REPORT.read_text())
    c0 = sorted((r for r in rep["per_run"] if r["condition"] == "C0"), key=lambda r: r["block"])[0]
    attempt = root / c0["attempt"]
    log = attempt / "live" / "events.jsonl.gz"
    if sha(log) != c0["log_sha256"]:
        sys.exit(f"refusing: {log} sha256 differs from report per_run log_sha256")
    rp = subprocess.run([sys.executable, "-m", "common_pil.armed_replay", str(log), "--check-manifest",
                         str(attempt / "live" / "manifest.json")], cwd=ROOT, capture_output=True, text=True)
    replay = json.loads(rp.stdout[rp.stdout.index("{"):])
    if rp.returncode != 0 or not replay.get("reproduces_manifest"):
        sys.exit("refusing: manifest does not replay from the raw log")
    spec = armed_spec.load_armed_scenario(str(armed_spec.ARMED_SCENARIO_PATH))
    raw = load_armed_log(str(log))
    fig = armed_plot.make_figure(raw, spec, "")
    before = plotted_fingerprint(fig)
    journal_style(fig)
    after = plotted_fingerprint(fig)
    if before != after:
        sys.exit("refusing: journal styling changed plotted data")
    timeline, histogram = fig.axes[5:7]
    if not timeline.get_title(loc="left").startswith("(f) Actuator output cadence"):
        sys.exit("refusing: unexpected Fig. 5 panel layout")
    tail_display = show_full_tail(timeline, histogram, armed_intervals(raw))
    if fmt == "pdf":
        buf = io.BytesIO()
        fig.savefig(buf, format="pdf", metadata={"CreationDate": None, "Producer": None})
        return buf.getvalue(), None
    buf = io.BytesIO()
    fig.savefig(buf, format="svg", metadata={"Date": None})
    # Matplotlib's multiline font paths carry trailing spaces. Remove only
    # end-of-line whitespace so the committed vector file passes diff checks;
    # coordinates and plotted data are unchanged.
    svg = b"\n".join(line.rstrip() for line in buf.getvalue().splitlines()) + b"\n"
    prov = {"figure": "F4_mx_c0_block1_trajectory.svg", "attempt": c0["attempt"], "block": c0["block"],
            "condition": "C0", "selection_rule": "lowest block number among C0 runs (not outcome-based)",
            "raw_log": f"{c0['attempt']}/live/events.jsonl.gz", "raw_log_sha256": c0["log_sha256"],
            "report": "evidence/task035/mx1/report.json", "report_sha256": REPORT_SHA,
            "manifest_replay": "reproduces_manifest true", "renderer": "common_pil.armed_plot.make_figure (unchanged), then make_f4.journal_style (other plotted arrays unchanged), then show_full_tail (paper-specific correction of source plotter's clipping)",
            "source_plot_fingerprint": before,
            "plotted_data_fingerprint": plotted_fingerprint(fig),
            "tail_display": tail_display,
            "svg_sha256": hashlib.sha256(svg).hexdigest()}
    return svg, json.dumps(prov, indent=1, sort_keys=True) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["render", "check"])
    ap.add_argument("--root", required=True, type=Path)
    a = ap.parse_args()
    svg, prov = build(a.root)
    pdf, _ = build(a.root, "pdf")
    f, p = OUT / "F4_mx_c0_block1_trajectory.svg", OUT / "F4_provenance.json"
    if a.mode == "render":
        OUT.mkdir(parents=True, exist_ok=True)
        f.write_bytes(svg)
        f.with_suffix(".pdf").write_bytes(pdf)
        p.write_text(prov)
        print("rendered", f)
    else:
        if f.read_bytes() != svg or p.read_text() != prov or f.with_suffix(".pdf").read_bytes() != pdf:
            sys.exit("F4 not byte-identical")
        print("F4 byte-identical")


if __name__ == "__main__":
    main()
