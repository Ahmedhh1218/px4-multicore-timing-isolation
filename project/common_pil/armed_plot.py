#!/usr/bin/env python3
"""First control-quality figure for an armed virtual-plant run (TASK-035).

    python3 -m common_pil.armed_plot RUN/events.jsonl.gz --out figure.png [--title TEXT]

Everything is drawn from the raw log and the frozen scenario spec (the same
inputs as the replay tool). Colours: ground truth = blue, PX4 estimate =
orange, commanded reference = dark grey dashed (slots 1-2 of the validated
categorical palette plus a neutral); lines also differ in style so identity
never depends on colour alone. Clock domains are named on every panel:
host monotonic time for truth/reference/estimate, target hrt for actuator timing.
"""
import argparse
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

from common_pil import armed_spec  # noqa: E402
from common_pil.armed_events import load_armed_log  # noqa: E402
from common_pil.armed_metrics import armed_window, extract_armed_metrics  # noqa: E402

TRUTH, EST, REF, GRID, INK, MUTED = "#2a78d6", "#eb6834", "#3a3a38", "#dcdcd8", "#0b0b0b", "#52514e"
AXES = ("north", "east", "down")


def _s(events, kind, *keys):
    rows = [e for e in events if e["kind"] == kind]
    return (np.array([e["t_monotonic"] for e in rows]), *[np.array([e[k] for e in rows], float) for k in keys])


def _style(ax):
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    ax.grid(color=GRID, linewidth=0.6)
    ax.set_axisbelow(True)
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.xaxis.label.set_color(MUTED)
    ax.yaxis.label.set_color(MUTED)
    ax.title.set_color(INK)


def make_figure(log, spec, title=None):
    ev = log.events
    m = extract_armed_metrics(log, spec)
    t_arm, t_dis = armed_window(ev)
    t0 = m["timeline_host_s"]["track_start"]
    t1 = m["timeline_host_s"]["track_end"]
    origin = t_arm if t_arm is not None else ev[0]["t_monotonic"]
    tt, pos = _s(ev, "truth", "pos")
    lt, lpos = _s(ev, "local_position_est", "pos")
    fig = plt.figure(figsize=(13, 11), constrained_layout=True)
    gs = fig.add_gridspec(5, 3, height_ratios=[1, 1, 1, 1.05, 0.28])
    outcome = m["outcome"]
    head = title or spec["scenario"]["id"]
    fig.suptitle(f"{head}\nplatform: {log.header['platform']}   outcome: {outcome['outcome']} "
                 f"({outcome['reason']})   virtual plant, virtual actuators", fontsize=11, color=INK)

    # ---- (1) top-down path
    ax = fig.add_subplot(gs[0:2, 0])
    if t0 is not None:
        sel = (tt >= t0) & (tt <= t1)
        segs = armed_spec.reference_segments(spec)
        rp = np.array([segs[0]["p0"]] + [s["p1"] for s in segs])
        ax.plot(rp[:, 1], rp[:, 0], color=REF, ls="--", lw=1.6, label="commanded reference")
        ax.plot(pos[sel, 1], pos[sel, 0], color=TRUTH, lw=1.8, label="ground truth (plant)")
        sl = (lt >= t0) & (lt <= t1)
        ax.plot(lpos[sl, 1], lpos[sl, 0], color=EST, lw=1.2, ls=":", label="PX4 estimate (LOCAL_POSITION_NED)")
    ax.set_xlabel("east [m]")
    ax.set_ylabel("north [m]")
    ax.set_title("Tracking phase, top-down (NED)", fontsize=10, loc="left")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(fontsize=8, frameon=False, loc="upper left")
    _style(ax)

    # ---- (2) position vs time, per axis
    for i, name in enumerate(AXES):
        ax = fig.add_subplot(gs[i, 1:3])
        if t0 is not None:
            span = t1 - t0
            grid = np.linspace(0, span, 800)
            ax.plot(grid, [armed_spec.reference_at(spec, x)[0][i] for x in grid], color=REF, ls="--", lw=1.4,
                    label="reference")
            sel = (tt >= t0) & (tt <= t1)
            ax.plot(tt[sel] - t0, pos[sel, i], color=TRUTH, lw=1.6, label="truth")
            sl = (lt >= t0) & (lt <= t1)
            ax.plot(lt[sl] - t0, lpos[sl, i], color=EST, lw=1.1, ls=":", label="PX4 estimate")
            for e in spec["reference"]["events"][1:]:
                ax.axvline(e["t_s"], color=GRID, lw=0.8)
        ax.set_ylabel(f"{name} [m]")
        ax.set_title(f"{name} position vs reference", fontsize=9, loc="left")
        if i == 0:
            ax.legend(fontsize=8, frameon=False, ncol=3, loc="upper left")
        if i == 2:
            ax.set_xlabel("tracking time [s] (host monotonic clock, origin = Offboard confirmed)")
        _style(ax)

    # ---- (3) tracking error vs time
    ax = fig.add_subplot(gs[2:3, 0])
    if t0 is not None:
        sel = (tt >= t0) & (tt <= t1)
        rel = tt[sel] - t0
        ref = np.array([armed_spec.reference_at(spec, x)[0] for x in rel])
        err = pos[sel] - ref
        ax.plot(rel, np.linalg.norm(err, axis=1), color=INK, lw=1.4, label="3D")
        for i, (name, ls) in enumerate(zip(AXES, ("-", "--", ":"))):
            ax.plot(rel, err[:, i], color=(TRUTH, EST, MUTED)[i], lw=1.0, ls=ls, label=name)
        ax.legend(fontsize=8, frameon=False, ncol=2)
    ax.set_xlabel("tracking time [s] (host)")
    ax.set_ylabel("truth - reference [m]")
    ax.set_title("Tracking error", fontsize=10, loc="left")
    _style(ax)

    # ---- (4) actuator: interval timeline + histogram, target clock
    frames = [e for e in ev if e["kind"] == "actuator_received" and e.get("armed")
              and t_arm is not None and t_arm <= e["t_monotonic"] <= (t_dis or ev[-1]["t_monotonic"])]
    ax = fig.add_subplot(gs[3, 0:2])
    axh = fig.add_subplot(gs[3, 2])
    if len(frames) > 2:
        tu = np.array([f["target_time_usec"] for f in frames], float)
        iv = np.diff(tu) / 1e3
        th = np.array([f["t_monotonic"] for f in frames])[1:] - origin
        ax.plot(th, iv, color=TRUTH, lw=0.5, marker=".", ms=1.5)
        ax.axhline(spec["metrics"]["actuator_timing"]["period_ms"], color=REF, ls="--", lw=1)
        ax.axhline(1.5 * spec["metrics"]["actuator_timing"]["period_ms"], color=EST, ls=":", lw=1)
        ax.text(th[-1], 1.5 * spec["metrics"]["actuator_timing"]["period_ms"], " 1.5 period (deadline miss)",
                fontsize=7, color=MUTED, ha="right", va="bottom")
        p99 = m["actuator_timing"]["interval_ms"]["p99"]
        top = float(np.percentile(iv, 99.9)) * 1.2 + 1
        ax.set_ylim(0, max(top, 20))
        axh.hist(np.clip(iv, 0, max(top, 20)), bins=60, color=TRUTH)
        axh.set_yscale("log")
        axh.set_xlabel("interval [ms] (target clock)")
        axh.set_title(f"P99 {p99:.1f} ms, miss rate "
                      f"{m['actuator_timing']['deadline_miss']['miss_rate'] * 100:.2f}%", fontsize=9, loc="left")
    ax.set_xlabel("time since arm [s] (x: host arrival; y: interval of target time_usec)")
    ax.set_ylabel("actuator frame interval [ms]")
    ax.set_title("Actuator output cadence (armed frames)", fontsize=10, loc="left")
    _style(ax)
    _style(axh)

    # ---- (5) footer: phases, failsafe/abort summary and clock domains
    st = [e for e in ev if e["kind"] == "vehicle_state"]
    ab = [e for e in ev if e["kind"] == "abort"]
    note = ["phases (s after arm): " + ", ".join(f"{k} {v - origin:.1f}" for k, v in m["timeline_host_s"]["phases"].items()),
            f"failsafe activations: {m['vehicle']['failsafe_activations']}   aborts: {[a['code'] for a in ab] or 'none'}   "
            f"vehicle_state samples: {len(st)}",
            "clock domains: host monotonic (truth, reference, estimate arrival); target hrt (actuator interval only)"]
    fax = fig.add_subplot(gs[4, :])
    fax.axis("off")
    fax.text(0.0, 1.0, "\n".join(note), fontsize=7.5, color=MUTED, va="top", ha="left", transform=fax.transAxes)
    return fig


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("log")
    ap.add_argument("--out", required=True)
    ap.add_argument("--title")
    ap.add_argument("--scenario", default=str(armed_spec.ARMED_SCENARIO_PATH))
    args = ap.parse_args(argv)
    spec = armed_spec.load_armed_scenario(args.scenario)
    fig = make_figure(load_armed_log(args.log), spec, args.title)
    fig.savefig(args.out, dpi=150)
    print(args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
