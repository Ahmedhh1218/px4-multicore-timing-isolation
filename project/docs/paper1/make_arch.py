#!/usr/bin/env python3
"""Paper 1 Figs. 1 and 2: testbed architecture and the message sequence behind the timing measure (TASK-040).

Explanatory schematics, not data. Every box and arrow is traced to the implementation (see FIGURE_TRACE.md):
- host side: common_pil/session.py (10 ms scheduler, 1 ms receive poll, late-tick resync, held command),
  stm32_pil_harness/hil_plant_dynamics.py (plant), stm32_pil_harness/hil_plant_mavlink.py (HIL_SENSOR / HIL_GPS encoders),
  common_pil/armed_scenario_r1.json (Experiment 2 commands, 25 Hz setpoints, telemetry streams);
- PX4 v1.17.0: mavlink_receiver.cpp handle_message_hil_sensor (HRT stamp on receipt), sensors, ekf2, mc_* controllers,
  control_allocator, simulation/pwm_out_sim/PWMSim.cpp updateOutputs (HRT stamp immediately before publishing
  actuator_outputs_sim), mavlink/streams/HIL_ACTUATOR_CONTROLS.hpp (newest sample only; stream configured at 200 Hz);
- platform: BCM2711 (4 x Cortex-A72, 32 KiB L1 data cache per core, shared 1 MiB L2, LPDDR4), placement and co-runner
  working sets from the frozen protocols (Table 1). The governor is shown as a label, not as a resource spanning the cores,
  because a shared frequency domain is not evidenced in this repository.

  python3 docs/paper1/make_arch.py render [--png DIR]   # writes figures/F1_architecture.{svg,pdf}, F2_sequence.{svg,pdf}
  python3 docs/paper1/make_arch.py check                # re-render in memory; outputs must be byte-identical
"""
import io
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
matplotlib.rcParams.update({"svg.hashsalt": "task040-arch-v1", "svg.fonttype": "none", "pdf.fonttype": 42,
                            "font.family": "DejaVu Sans", "font.size": 7})
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Rectangle  # noqa: E402

OUT = Path(__file__).resolve().parent / "figures"
MM = 1 / 25.4
INK = "#1f2a36"
PX4_F, PX4_E = "#dce9f5", "#2b5d8a"        # PX4 (cores 0-1)
COR_F, COR_E = "#fbe4d0", "#a8541c"        # co-runner (cores 2-3)
SHR_F = "#e8e8e8"                           # shared hardware resource
HOST_F, HOST_E = "#f4f4f4", "#555555"
MEAS = "#8a1c1c"                            # measurement points
FS, FS_S = 7.2, 6.6                         # body and small text (pt); >= 6 pt at print size


def canvas(w_mm, h_mm):
    fig = plt.figure(figsize=(w_mm * MM, h_mm * MM))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, w_mm)
    ax.set_ylim(0, h_mm)
    ax.set_aspect("equal")
    ax.axis("off")
    return fig, ax


def box(ax, x, y, w, h, fill="#ffffff", edge=INK, *, lw=0.6, dashed=False, r=0.8, hatch=None, z=1):
    p = FancyBboxPatch((x, y), w, h, boxstyle=f"round,pad=0,rounding_size={r}", facecolor=fill, edgecolor=edge,
                       linewidth=lw, linestyle=(0, (3, 1.6)) if dashed else "-", hatch=hatch, zorder=z)
    ax.add_patch(p)
    return p


def txt(ax, x, y, s, *, size=FS, weight="normal", ha="center", va="center", color=INK, style="normal", z=5):
    return ax.text(x, y, s, fontsize=size, weight=weight, ha=ha, va=va, color=color, style=style,
                   linespacing=1.15, zorder=z)


def arrow(ax, a, b, *, color=INK, lw=0.7, dashed=False, style="-|>", rad=0.0, z=3, ms=6):
    p = FancyArrowPatch(a, b, arrowstyle=style, mutation_scale=ms, color=color, linewidth=lw, zorder=z,
                        linestyle=(0, (3, 1.6)) if dashed else "-", connectionstyle=f"arc3,rad={rad}",
                        shrinkA=0, shrinkB=0)
    ax.add_patch(p)
    return p


def poly(ax, pts, *, color=INK, lw=0.7, dashed=False, head=True, z=3):
    """Orthogonal connector through pts; arrow head on the last segment."""
    for (x0, y0), (x1, y1) in zip(pts[:-2], pts[1:-1]):
        ax.plot([x0, x1], [y0, y1], color=color, lw=lw, ls=(0, (3, 1.6)) if dashed else "-", zorder=z,
                solid_capstyle="butt")
    arrow(ax, pts[-2], pts[-1], color=color, lw=lw, dashed=dashed, style="-|>" if head else "-", z=z)


def marker(ax, x, y, label):
    """Circled measurement-point label."""
    ax.add_patch(plt.Circle((x, y), 1.9, facecolor="#ffffff", edgecolor=MEAS, linewidth=0.8, zorder=6))
    txt(ax, x, y - 0.05, label, size=FS_S, weight="bold", color=MEAS, z=7)


def panel_label(ax, x, y, s):
    txt(ax, x, y, s, size=8, weight="bold", ha="left", va="top")


# ------------------------------------------------------------------------------------------------ Fig. 1
def fig1():
    W, H = 190, 104
    fig, ax = canvas(W, H)

    # ---------------- (a) platform, resource sharing and clocks: x 1..63
    panel_label(ax, 1, H - 0.6, "(a)")
    txt(ax, 7, H - 2.7, "Hardware, placement and clocks", weight="bold", ha="left")
    box(ax, 2, 81, 60, 15, HOST_F, HOST_E)
    txt(ax, 32, 92.6, "Host PC", weight="bold")
    txt(ax, 32, 87.6, "Windows 11 + WSL2 Ubuntu 22.04;\nPython plant, MAVLink endpoint, log", size=FS_S)
    txt(ax, 32, 83.2, "host CLOCK_MONOTONIC", size=FS_S, style="italic")
    arrow(ax, (20, 81), (20, 73.5), style="<|-|>")
    txt(ax, 22, 77.3, "point-to-point Ethernet,\nUDP (MAVLink)", size=FS_S, ha="left")
    box(ax, 2, 0.6, 60, 72.9, "#ffffff", INK, lw=0.8)
    txt(ax, 32, 70.2, "Raspberry Pi 4B (BCM2711, 8 GB)", weight="bold")
    txt(ax, 32, 66.2, "Ubuntu 22.04, Linux 5.15 (raspi)", size=FS_S)
    txt(ax, 32, 62.6, "Pi CLOCK_MONOTONIC = PX4 HRT", size=FS_S, style="italic")
    txt(ax, 32, 57.1, "CPU frequency: stock ondemand governor", size=FS_S)
    cx = [5, 18.9, 32.8, 46.7]
    for i, x in enumerate(cx):
        f, e = (PX4_F, PX4_E) if i < 2 else (COR_F, COR_E)
        box(ax, x, 34.0, 12.3, 18.0, f, e, lw=0.8)
        txt(ax, x + 6.15, 49.3, f"Core {i}", weight="bold", size=FS_S)
        txt(ax, x + 6.15, 43.6, "PX4\nthreads" if i < 2 else "co-\nrunner", size=FS_S)
        box(ax, x + 1.6, 35.2, 9.1, 3.6, "#ffffff", e, lw=0.5)
        txt(ax, x + 6.15, 37.0, "L1", size=FS_S)
    for x in (11.15, 25.05, 38.95, 52.85):
        arrow(ax, (x, 34.0), (x, 29.4), style="<|-|>", lw=0.5, ms=4)
    box(ax, 5, 23.6, 54, 5.8, SHR_F, "#777777")
    txt(ax, 32, 26.5, "shared L2 cache, 1 MiB", size=FS_S, weight="bold")
    arrow(ax, (32, 23.6), (32, 20.2), style="<|-|>", lw=0.5, ms=4)
    box(ax, 5, 14.4, 54, 5.8, SHR_F, "#777777")
    txt(ax, 32, 17.3, "memory controller, LPDDR4 DRAM", size=FS_S, weight="bold")
    txt(ax, 5, 11.0, "Cores 2-3 (one thread per core):", size=FS_S, ha="left", weight="bold")
    for k, (code, s) in enumerate((("C0", "no co-runner (PX4 alone)"),
                                   ("CPU", "triad, 12 KiB per thread (L1)"),
                                   ("BW", "triad, 96 MiB per thread"))):
        txt(ax, 5, 8.1 - 2.6 * k, code, size=FS_S, ha="left", weight="bold")
        txt(ax, 12.5, 8.1 - 2.6 * k, s, size=FS_S, ha="left")

    # ---------------- (b) software and data path: x 66..189
    X0 = 66
    panel_label(ax, X0, H - 0.6, "(b)")
    txt(ax, X0 + 6, H - 2.7, "Software components, data path and measurement points", weight="bold", ha="left")
    hx, hw = X0 + 2, 42                      # host column 68..110
    px, pw = 136, 51                         # PX4 column 136..187
    gx = (hx + hw + px) / 2                  # 123.5
    txt(ax, hx + hw / 2, 95.3, "Host (host clock)", size=FS_S, weight="bold", color=HOST_E)
    txt(ax, px + pw / 2, 95.3, "PX4 v1.17.0, cores 0-1 (Pi clock)", size=FS_S, weight="bold", color=PX4_E)
    ax.plot([gx, gx], [30, 93], color="#aaaaaa", lw=0.5, ls=(0, (1, 1.5)), zorder=0)
    txt(ax, gx, 95.3, "UDP", size=FS_S, color="#666666")

    def hbox(y, h, s, dashed=False):
        box(ax, hx, y, hw, h, HOST_F, HOST_E, dashed=dashed)
        txt(ax, hx + hw / 2, y + h / 2, s, size=FS_S)

    def pbox(y, h, s, fill=PX4_F, dashed=False):
        box(ax, px, y, pw, h, fill, PX4_E, dashed=dashed)
        txt(ax, px + pw / 2, y + h / 2, s, size=FS_S)

    hbox(83.0, 10.0, "Scenario driver (Exp. 2 only):\narm, take-off, offboard, land;\nsetpoints at 25 Hz", dashed=True)
    hbox(71.5, 7.5, "Scheduler: one step per 10 ms;\nresync if > 1 period late")
    hbox(61.5, 6.5, "6-DOF plant step, h = 10 ms")
    hbox(49.5, 8.5, "Sensor model: HIL_SENSOR\n100 Hz, HIL_GPS 5 Hz,\nHEARTBEAT 1 Hz")
    hbox(16.0, 10.5, "Receiver (1 ms poll):\nlogs arrival a, time_usec t,\nsequence number")
    hbox(5.0, 8.0, "Newest received command\nheld for the next step")

    pbox(83.0, 10.0, "commander, navigator\n(Exp. 2: modes and offboard\nsetpoints)", fill="#ffffff", dashed=True)
    pbox(71.5, 7.5, "mavlink receiver: decodes HIL_SENSOR;\nHRT stamp on receipt")
    pbox(61.5, 6.5, "sensors (IMU integration), ekf2")
    pbox(49.5, 8.5, "position control (Exp. 2),\nattitude and rate control")
    pbox(40.0, 6.0, "control_allocator")
    pbox(29.0, 8.0, "pwm_out_sim: t = HRT time, then\npublishes actuator_outputs_sim")
    pbox(16.0, 9.0, "mavlink HIL_ACTUATOR_CONTROLS\nstream: up to 200 Hz, newest\nsample, time_usec = t")

    cxh = hx + hw / 2
    arrow(ax, (cxh, 71.5), (cxh, 68.0))
    arrow(ax, (cxh, 61.5), (cxh, 58.0))
    arrow(ax, (cxh, 16.0), (cxh, 13.0))
    poly(ax, [(hx, 9.0), (hx - 1.6, 9.0), (hx - 1.6, 64.75), (hx, 64.75)])
    poly(ax, [(hx + hw, 53.75), (gx + 4, 53.75), (gx + 4, 75.25), (px, 75.25)])
    txt(ax, gx - 5.5, 57.2, "HIL_SENSOR,\nHIL_GPS", size=FS_S)
    arrow(ax, (hx + hw, 88.0), (px, 88.0), dashed=True)
    txt(ax, gx, 90.8, "commands,\nsetpoints", size=FS_S)
    cxp = px + pw / 2
    poly(ax, [(px + pw, 88.0), (px + pw + 1.4, 88.0), (px + pw + 1.4, 53.75), (px + pw, 53.75)], dashed=True)
    for y0, y1 in ((71.5, 68.0), (61.5, 58.0), (49.5, 46.0), (40.0, 37.0), (29.0, 25.0)):
        arrow(ax, (cxp, y0), (cxp, y1))
    arrow(ax, (px, 23.0), (hx + hw, 23.0))
    txt(ax, gx, 26.3, "HIL_ACTUATOR_\nCONTROLS", size=FS_S)
    arrow(ax, (px, 18.5), (hx + hw, 18.5), dashed=True)
    txt(ax, gx, 15.0, "Exp. 2: state\ntelemetry", size=FS_S)

    marker(ax, px - 2.6, 33.0, "1")
    marker(ax, hx + 3.2, 21.25, "2")
    box(ax, px, 1.0, pw, 12.2, "#ffffff", MEAS, lw=0.6)
    txt(ax, px + 1.6, 7.1,
        "(1) primary: difference of Pi-clock\n     stamps t, successive delivered frames\n"
        "(2) secondary: host arrival interval,\n     includes transport and polling",
        size=FS_S, ha="left", color=MEAS)
    return fig


# ------------------------------------------------------------------------------------------------ Fig. 2
def fig2():
    W, H = 140, 86
    fig, ax = canvas(W, H)
    L = {"plant": 11, "recv": 35, "px4": 64, "pwm": 90, "send": 114}
    heads = [("plant", "Host scheduler\nand plant", HOST_F, HOST_E), ("recv", "Host receiver\nand log", HOST_F, HOST_E),
             ("px4", "PX4 input\nand control", PX4_F, PX4_E), ("pwm", "pwm_out_sim", PX4_F, PX4_E),
             ("send", "MAVLink\nsender", PX4_F, PX4_E)]
    for key, name, f, e in heads:
        x = L[key]
        box(ax, x - 10.5, H - 12, 21, 7.6, f, e)
        txt(ax, x, H - 8.2, name, size=FS_S, weight="bold")
        ax.plot([x, x], [2, H - 12], color="#999999", lw=0.5, ls=(0, (2, 1.6)), zorder=1)
    txt(ax, 23, H - 2.2, "host clock", size=FS_S, style="italic", color=HOST_E)
    txt(ax, 89, H - 2.2, "Pi clock (PX4 HRT)", size=FS_S, style="italic", color=PX4_E)

    def msg(y, a, b, label="", *, dashed=False, color=INK, dy=1.5, ha="center", lx=None):
        x0, x1 = L[a], L[b]
        arrow(ax, (x0, y), (x1, y), dashed=dashed, color=color)
        if label:
            txt(ax, (x0 + x1) / 2 if lx is None else lx, y + dy, label, size=FS_S, color=color, ha=ha)

    def act(key, y0, y1, host=False):
        x = L[key]
        ax.add_patch(Rectangle((x - 1.0, y1), 2.0, y0 - y1, facecolor=HOST_F if host else PX4_F,
                               edgecolor=HOST_E if host else PX4_E, lw=0.5, zorder=2))

    def note(key, y, s, ha="left", dx=2.0, color=INK):
        txt(ax, L[key] + (dx if ha == "left" else -dx), y, s, size=FS_S, ha=ha, color=color)

    def cycle(y, n, label_in):
        act("plant", y + 1.5, y - 1.5, host=True)
        msg(y - 1.5, "plant", "px4", label_in)
        act("px4", y - 1.5, y - 6.5)
        msg(y - 6.5, "px4", "pwm")
        act("pwm", y - 6.5, y - 9.0)
        note("pwm", y - 7.8, f"stamp t(n{n}), publish")
        return y - 7.8

    y1 = H - 17
    t0 = cycle(y1, "", "HIL_SENSOR (every 10 ms, host time)")
    note("px4", y1 - 3.0, "HRT stamp on receipt;\nsensors, ekf2, control,\nallocator")
    msg(y1 - 11.0, "send", "pwm", "read newest", dashed=True, color=PX4_E, dy=1.3)
    act("send", y1 - 11.0, y1 - 14.0)
    msg(y1 - 14.0, "send", "recv", "HIL_ACTUATOR_CONTROLS, time_usec = t(n)", dy=1.3)
    act("recv", y1 - 14.0, y1 - 16.5, host=True)
    note("recv", y1 - 18.3, "arrival a(n);\nnewest command held", ha="left")
    msg(y1 - 16.5, "recv", "plant", dashed=True, color=HOST_E)

    y2 = y1 - 25
    box(ax, 4, y2 - 33.5, 123, 37.0, "none", MEAS, dashed=True, lw=0.6, z=1)
    txt(ax, 125.5, y2 + 1.6, "possible case, not an observed trace", size=FS_S, ha="right", color=MEAS, style="italic")
    cycle(y2, "+1", "HIL_SENSOR")
    y3 = y2 - 15
    cycle(y3, "+2", "HIL_SENSOR")
    note("pwm", y3 - 11.6, "t(n+1) superseded before the\nsender ran: never sent", color=MEAS)
    msg(y3 - 16.5, "send", "pwm", "read newest", dashed=True, color=PX4_E, dy=1.3)
    act("send", y3 - 16.5, y3 - 21.5)
    msg(y3 - 21.5, "send", "recv", "time_usec = t(n+2)", dy=1.3)
    act("recv", y3 - 21.5, y3 - 24.0, host=True)
    note("recv", y3 - 25.6, "arrival a(n+2)", ha="left")

    # observed interval bracket at the right margin
    xb = 130
    ya, yb2 = t0, y3 - 7.8
    ax.plot([xb - 1.2, xb, xb, xb - 1.2], [ya, ya, yb2, yb2], color=MEAS, lw=0.8, zorder=4)
    for yy in (ya, yb2):
        ax.plot([L["send"] + 1.5, xb - 1.2], [yy, yy], color=MEAS, lw=0.4, ls=(0, (1, 1.2)), zorder=1)
    txt(ax, xb + 4.6, (ya + yb2) / 2, "observed interval\nt(n+2) - t(n)\n(both Pi clock)", size=FS_S,
        color=MEAS, ha="center").set_rotation(90)
    return fig


def _bytes(fig):
    sb = io.StringIO()
    fig.savefig(sb, format="svg", metadata={"Date": None, "Creator": None})
    svg = ("\n".join(line.rstrip() for line in sb.getvalue().splitlines()) + "\n").encode()
    pb = io.BytesIO()
    fig.savefig(pb, format="pdf", metadata={"CreationDate": None, "Creator": None, "Producer": None})
    return svg, pb.getvalue(), fig


def build():
    out = {}
    for name, fn in (("F1_architecture", fig1), ("F2_sequence", fig2)):
        svg, pdf, fig = _bytes(fn())
        out[f"{name}.svg"], out[f"{name}.pdf"] = svg, pdf
        out[f"__fig__{name}"] = fig
    return out


def main(argv):
    mode = argv[1] if len(argv) > 1 else ""
    if mode not in ("render", "check"):
        sys.exit(__doc__)
    out = build()
    figs = {k[7:]: v for k, v in out.items() if k.startswith("__fig__")}
    files = {k: v for k, v in out.items() if not k.startswith("__fig__")}
    if mode == "render":
        for name, b in files.items():
            (OUT / name).write_bytes(b)
        if "--png" in argv:
            d = Path(argv[argv.index("--png") + 1])
            d.mkdir(parents=True, exist_ok=True)
            for name, fig in figs.items():
                fig.savefig(d / f"{name}.png", dpi=600)
        print("\n".join(f"wrote {n}" for n in files))
        return 0
    bad = [n for n, b in files.items() if not (OUT / n).exists() or (OUT / n).read_bytes() != b]
    print("arch check: OK" if not bad else f"arch check: DIFFER {bad}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
