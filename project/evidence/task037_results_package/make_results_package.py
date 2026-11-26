"""TASK-037 MSc results evidence package (host-only; no hardware; no new statistic).

Every figure and table is drawn ONLY from frozen, committed outputs. Each input is pinned by sha256 and checked
before reading; a mismatch refuses the render. No raw log is read, and nothing is fitted or recomputed: plotted points
and printed numbers are copied from the inputs (the one arithmetic step, the RQ2 per-block C0/CPU/BW values, is a
read of per_run.csv, and the checker ties its implied paired differences to the frozen analysis).

Outputs (in this directory):
  F2_rq2_matrix4_paired_blocks.svg, F3_rq2_matrix4_contrasts.svg, F5_rq2_positive_control_history.svg,
  F11_rq3_p2_paired_differences.svg, F_rq1_d1_descriptive_panel.svg   (+ *_plotted_data.json for each)
  T2_rq2_matrix4_contrasts.md, T5_rq3_p2_availability_secondary.md, T_rq1_d1_descriptive.md,
  T1_experiment_ledger.md, T3_threats_to_validity.md, RESULTS_SUMMARY.md, inputs_pinned.json
RQ4 reuses the existing F12/T6 (evidence/task035/mx1/c4/), pinned here, not regenerated.

Usage: python3 evidence/task037_results_package/make_results_package.py render
       python3 evidence/task037_results_package/make_results_package.py check     (re-render in memory; byte-identical)
"""
import csv
import hashlib
import io
import json
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
PR36 = "512dfe0"                       # TASK-039 closure documents (draft PR #36 head); read via `git show`

INPUTS = {
    "mb4_analysis": ("evidence/task034/matrix_v4/analysis.json", "c04acbb4a4f521a0d1080af85a8ec8117586eca107f5cda3312797bc3ad98e04"),
    "mb4_per_run": ("evidence/task034/matrix_v4/per_run.csv", "dbe75c00cd895ec502072e38136fdf75db1968c0bf5a6ae6ae3ae529f831bf6a"),
    "mb4_design": ("common_pil/membw/mb_matrix_v4.json", "c691bdcf88e2496e74d4c655957b7833b29253e97fa952241235e5cbd2a786e2"),
    "pilot_v1": ("evidence/task034/pilot/gate_report.json", "fab646255d19be6a75243cc2b380353f75e81e9797d3004ca2a88adfb3529592"),
    "pilot_v3": ("evidence/task034/pilot_v3/gate_report.json", "06856ccb4a41dd7af5ab303727a088b7a8ec4bff482b4f2028e90d4987af9230"),
    "pilot_v4": ("evidence/task034/pilot_v4/gate_report.json", "114785fbbb292294b2c5f7151c8b3062c466be414fa303634f366499e3efb322"),
    "p2_report": ("evidence/task036_security/p2_matrix_analysis/report_corrected_v2_2026-09-27.json", "3f1541a2b908b2c142f11f7dc160d2ce203a3ad995e83a1c57bc952eb11812c4"),
    "sup1_v2": ("evidence/task036_security/p2_matrix_analysis/supplement_perf_bw_v2_2026-09-30.json", "172c59c1a8f18420c5dd64ef9e1998350f6e8f67e6144de9b4728b97b676df7d"),
    "d1_summary": ("evidence/task028_primary/summary.json", "b624419126bcd44105d1d201badf9ce6c88ce6fa943f9275088bff663c430f1d"),
"d1_pi_r1": ("evidence/task028_primary/pi_r1_manifest.json", "1b59814613d887bbf3130ae566e79d5def12dbbe97568e5788806c0451c45b8b"),
    "d1_pi_r2": ("evidence/task028_primary/pi_r2_manifest.json", "1ff9f484b35d80163ab2a09a4a0c1fc8db435797e4ce202245e0c49df7a52d02"),
    "d1_pi_r3": ("evidence/task028_primary/pi_r3_manifest.json", "11a209b8aaa40948ea720d6fea283e6749509d86bc0fbedb8c04f95e4e4c84b5"),
    "d1_stm32_r1": ("evidence/task028_primary/stm32_r1_manifest.json", "c88637070eecac3b30cbc284859207e3112bb5afc5d76863a0f8e12bf77641e9"),
    "d1_stm32_r2": ("evidence/task028_primary/stm32_r2_manifest.json", "eae46eebbbdf09a7f7697302ecd73227db176f45bc433fd80fd933a577896d31"),
    "d1_stm32_r3": ("evidence/task028_primary/stm32_r3_manifest.json", "23e2396fe729c3088ab317eb8167496d641081a6676c4860862851b6924bc5a1"),
    "d1_tc": ("evidence/rq1_tc1/rq1_tc1_v1_2026-09-30.json", "7eac61aedb76c7d15c64e16b6af27ec7200fae9e4c898bf14eccf0796e9b9284"),
    "mx1_report": ("evidence/task035/mx1/report.json", "30d433b891c14dc5d4032d20382647b0f3006daa18c08b635997113cdb0adb48"),
    "t029_summary": ("evidence/task029_shared/summary.json", "668cb3148bf73f907a708ebe75d9d41c15cf6263487a698efc47ca5b43c1a507"),
    # reused RQ4 artefacts (pinned, not regenerated)
    "F12": ("evidence/task035/mx1/c4/F12_c4_paired_blocks.svg", "a6baf7e2e645e7f12749eceab95901a7a87a5b1569b3ac8521ce9a79c05a857c"),
    "T6": ("evidence/task035/mx1/c4/T6_c4_table.md", "19700eee5df608a2bfa5cc9551b8ad3f0f227d01b9708882f5d70116b784fbfd"),
}
GIT_INPUTS = {  # TASK-039 records arriving with PR #36: the working-tree file if present (after merge), else
    # `git show <commit>:<path>`; the sha256 must equal the pinned value either way
    "t039_closure": (PR36, "docs/TASK-039_CLOSURE_2026-10-03.md",
                     "e3435653bdd083f673be67dd308b87adbdb0e185d1c0547fa07b012967e00658"),
    "t039_index": (PR36, "evidence/task039_closure/PROVENANCE_INDEX.md",
                   "4a99c7699b0d615746a2f60d461e20956d0e2a67853a3c40ee759bc5159f14b1"),
    # living documents, pinned at main bfb64b3 (the state the T1/T3 citations were checked against)
    "inventory": ("bfb64b3", "docs/MSC_EVIDENCE_INVENTORY.md",
                  "f5f09f68baa2bf58c279a14daee5d84b753f566fafca8db00dd0ae66273c4314"),
    "programme": ("bfb64b3", "docs/MSC_PROGRAMME_STATUS.md",
                  "62c5e73f5b9725b1967a3424fd5213234abbe90f56ab91400978afb5b96a8130"),
}


def read_git_input(commit, path, want):
    """The working-tree file if it exists with the pinned hash, else the blob at the pinned commit."""
    p = REPO / path
    if p.exists() and sha(p.read_bytes()) == want:
        return p.read_bytes()
    return subprocess.run(["git", "show", f"{commit}:{path}"], cwd=REPO, capture_output=True, check=True).stdout
COND = ("C0", "CPU", "BW")
CONTRASTS_RQ2 = (("cpu_effect", "CPU − C0"), ("memory_effect", "BW − CPU"), ("total_effect", "BW − C0"))
SESOI_MS = 0.5        # mb-4 labels and P2 spec v2 sesoi_ms (checked against both sources in load())


def sha(b):
    return hashlib.sha256(b).hexdigest()


def load():
    data, pins = {}, {}
    for key, (path, want) in INPUTS.items():
        b = (REPO / path).read_bytes()
        if sha(b) != want:
            raise SystemExit(f"input {path} sha256 {sha(b)} != pinned {want}: refusing to render")
        pins[key] = {"path": path, "sha256": want}
        if path.endswith(".json"):
            data[key] = json.loads(b)
        elif path.endswith(".csv"):
            data[key] = list(csv.DictReader(io.StringIO(b.decode())))
        else:
            data[key] = b.decode()
    for key, (commit, path, want) in GIT_INPUTS.items():
        b = read_git_input(commit, path, want)
        if sha(b) != want:
            raise SystemExit(f"input {path} sha256 {sha(b)} != pinned {want}: refusing to render")
        pins[key] = {"commit": commit, "path": path, "sha256": want}
        data[key] = b.decode()
    if "+/- 0.5 ms" not in data["mb4_design"]["statistics"]["labels"]["no_effect_larger_than_sesoi"]:
        raise SystemExit("mb-4 SESOI is not 0.5 ms")
    if data["p2_report"]["primary_confirmatory"]["sesoi_ms"] != SESOI_MS:
        raise SystemExit("P2 SESOI is not 0.5 ms")
    return data, pins


def fx(x, d):
    """Round half up on the value's shortest decimal representation (so 40.175 prints 40.18, as the inventory quotes
    it, rather than binary-float 40.17)."""
    from decimal import ROUND_HALF_UP, Decimal
    q = Decimal(1).scaleb(-d)
    return str(Decimal(repr(float(x))).quantize(q, rounding=ROUND_HALF_UP))


def ci(c, d):
    return f"[{fx(c[0], d)}, {fx(c[1], d)}]"


def fp(p):
    return f"{p:.2g}" if p < 0.001 else f"{p:.4f}"


# ------------------------------------------------------------------------------------------------ plotted data
def pd_f2(D):
    out = {}
    for r in D["mb4_per_run"]:
        out.setdefault(int(r["block"]), {})[r["condition"]] = float(r["p99_9_ms"])
    return {"metric": "target-clock actuator-interval P99.9 (ms)", "blocks": {str(b): out[b] for b in sorted(out)}}


def pd_f3(D):
    c = D["mb4_analysis"]["analysis"]["contrasts"]
    return {"sesoi_ms": SESOI_MS, "contrasts": [
        {"key": k, "label": lab, "hl": c[k]["hodges_lehmann_paired"], "ci95": c[k]["hl_ci95"],
         "ci_familywise": c[k]["hl_ci_familywise_98_33"], "verdict": c[k]["verdict"]} for k, lab in CONTRASTS_RQ2]}


def pd_f5(D):
    out = []
    for key, name in (("pilot_v1", "v1\nPC: 3 unpinned threads"), ("pilot_v3", "v3\nPC2: matched threads\npinned to PX4 cores"),
                      ("pilot_v4", "v4\nPC3: supervised\n20 ms pauses")):
        g = D[key]["P3c_positive_control_detectable"]
        out.append({"pilot": name, "per_block_ms": g["pc_minus_max_c0_per_block_ms"], "threshold_ms": g["threshold_ms"],
                    "status": g["status"], "rule": g["rule"]})
    return {"metric": "positive-control P99.9 minus the largest C0 P99.9 (ms), per block", "pilots": out}


def pd_f11(D):
    r = D["p2_report"]
    out = {"sesoi_ms": SESOI_MS}
    for key, name in (("primary_confirmatory", "primary (11 complete blocks)"),
                      ("sensitivity_1_attempt1_confirmatory_with_eligible_inclusion", "inclusion sensitivity (12 blocks)")):
        out[key] = {"label": name, "blocks": r[key]["blocks"], "contrasts": [
            {"contrast": c["contrast"], "paired_differences_ms": c["paired_differences_ms"], "hl_ms": c["hodges_lehmann_ms"],
             "ci_familywise_ms": c["ci_familywise_ms"], "p_holm": c["p_holm"], "label": c["label"]} for c in r[key]["contrasts"]]}
    return out


RQ1_Q = ("p50", "p95", "p99", "p99_9", "max")


def pd_rq1(D):
    runs = []
    for r in D["d1_tc"]["part_s"]["per_run"]:
        runs.append({"run_id": r["run_id"], "platform": r["platform"],
                     "target_interval_ms": {q: r["target_interval_ms"][q] for q in RQ1_Q},
                     "host_arrival_interval_ms": {q: r["host_arrival_interval_ms"][q] for q in RQ1_Q}})
    return {"source": "D1-TC part_s.per_run (values read from the committed D1 manifests)", "runs": runs}


# ------------------------------------------------------------------------------------------------ figures
def _mpl():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    matplotlib.rcParams["svg.hashsalt"] = "task037-results-package"
    matplotlib.rcParams["svg.fonttype"] = "none"
    matplotlib.rcParams["font.size"] = 9
    return plt


_CLIP = re.compile(r"p[0-9a-f]{10}")


def _svg(fig, plt):
    buf = io.StringIO()
    fig.savefig(buf, format="svg", metadata={"Date": None, "Creator": None}, bbox_inches="tight")
    plt.close(fig)
    ids = {}
    return _CLIP.sub(lambda m: ids.setdefault(m.group(0), f"clip{len(ids)}"), buf.getvalue())


def fig_f2(pd):
    plt = _mpl()
    fig, ax = plt.subplots(figsize=(5.2, 3.6))
    for b, v in pd["blocks"].items():
        ax.plot(range(3), [v[c] for c in COND], color="0.6", lw=0.8, marker="o", ms=3)
    ax.set_xticks(range(3), ["C0 (alone)", "CPU (matched compute)", "BW (memory bandwidth)"])
    ax.set_ylabel("target-clock actuator-interval P99.9 (ms)")
    ax.set_title("RQ2 matrix4 (mb-4): 15 paired blocks, one line per block")
    return _svg(fig, plt)


def fig_f3(pd):
    plt = _mpl()
    fig, ax = plt.subplots(figsize=(5.6, 2.8))
    s = pd["sesoi_ms"]
    ax.axvspan(-s, s, color="0.9", label="±SESOI (0.5 ms)")
    ax.axvline(0, color="0.5", lw=0.6)
    for i, c in enumerate(pd["contrasts"]):
        y = len(pd["contrasts"]) - 1 - i
        ax.plot(c["ci_familywise"], [y, y], color="k", lw=1.0)
        ax.plot(c["ci95"], [y, y], color="k", lw=3.0)
        ax.plot([c["hl"]], [y], "o", color="w", mec="k", ms=5)
    ax.set_yticks(range(len(pd["contrasts"])), [c["label"] for c in reversed(pd["contrasts"])])
    ax.set_xlabel("paired Hodges-Lehmann shift in P99.9 (ms)\n(circle = HL; thick = 95 % CI; thin = familywise 98.33 % CI)")
    ax.set_ylim(-0.6, len(pd["contrasts"]) - 0.4)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.38), fontsize=7, frameon=False)
    ax.set_title("RQ2 matrix4 contrasts (frozen analysis)")
    return _svg(fig, plt)


def fig_f5(pd):
    plt = _mpl()
    fig, ax = plt.subplots(figsize=(5.4, 3.4))
    for i, p in enumerate(pd["pilots"]):
        vals = [p["per_block_ms"][k] for k in sorted(p["per_block_ms"], key=int)]
        ax.plot([i] * len(vals), vals, "o", ms=5, color="k" if p["status"] == "PASS" else "0.55")
        ax.annotate(p["status"], (i, max(vals)), textcoords="offset points", xytext=(8, 0), fontsize=8)
    ax.axhline(pd["pilots"][0]["threshold_ms"], color="k", ls="--", lw=0.8, label="P3c rule: ≥ 1 ms in every block")
    ax.set_yscale("symlog", linthresh=1.0)
    ax.set_ylim(-2, 40)
    ax.set_yticks([-1, 0, 1, 2, 5, 10, 20], ["−1", "0", "1", "2", "5", "10", "20"])
    ax.set_xlim(-0.5, len(pd["pilots"]) - 0.3)
    ax.set_xticks(range(len(pd["pilots"])), [p["pilot"] for p in pd["pilots"]], fontsize=7)
    ax.set_ylabel("PC P99.9 − max C0 P99.9 (ms), per block")
    ax.legend(loc="upper left", fontsize=7, frameon=False)
    ax.set_title("RQ2 method: positive-control history (pilots v1, v3, v4)")
    return _svg(fig, plt)


def fig_f11(pd):
    plt = _mpl()
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.0), sharey=True)
    s = pd["sesoi_ms"]
    for ax, key in zip(axes, ("primary_confirmatory", "sensitivity_1_attempt1_confirmatory_with_eligible_inclusion")):
        blk = pd[key]
        ax.axhspan(-s, s, color="0.9")
        ax.axhline(0, color="0.5", lw=0.6)
        for i, c in enumerate(blk["contrasts"]):
            d = c["paired_differences_ms"]
            ax.plot([i] * len(d), d, "o", ms=3, color="0.4", alpha=0.8)
            ax.plot([i - 0.2, i + 0.2], [c["hl_ms"]] * 2, color="k", lw=2)
            ax.plot([i + 0.25] * 2, c["ci_familywise_ms"], color="k", lw=1)
        ax.set_xticks(range(len(blk["contrasts"])), [c["contrast"] for c in blk["contrasts"]])
        ax.set_title(blk["label"], fontsize=9)
    axes[0].set_ylabel("paired difference in target-clock\nactuator-interval P99.9 (ms)")
    fig.suptitle("RQ3 P2 (Disarmed, Pi): per-block differences; bar = HL, line = familywise CI, band = ±0.5 ms SESOI",
                 fontsize=8, y=1.04)
    return _svg(fig, plt)


def fig_rq1(pd):
    plt = _mpl()
    fig, axes = plt.subplots(1, 2, figsize=(7.2, 3.0), sharey=True)
    for ax, key, title in ((axes[0], "target_interval_ms", "target clock (HIL_ACTUATOR_CONTROLS time_usec)"),
                           (axes[1], "host_arrival_interval_ms", "host-observed arrival (transport-inclusive)")):
        for r in pd["runs"]:
            ax.plot(range(len(RQ1_Q)), [r[key][q] for q in RQ1_Q], marker="o" if r["platform"] == "pi" else "s",
                    ms=3, lw=0.8, color="0.2" if r["platform"] == "stm32" else "0.6",
                    label=r["platform"].upper() if r["run_id"].endswith("1") or r["run_id"] == "stm32-r1-corrected" else None)
        ax.set_yscale("log")
        ax.set_yticks([10, 20, 30, 40, 60, 80], ["10", "20", "30", "40", "60", "80"])
        ax.minorticks_off()
        ax.set_xticks(range(len(RQ1_Q)), ["p50", "p95", "p99", "P99.9", "max"])
        ax.set_title(title, fontsize=8)
    axes[0].set_ylabel("actuator interval (ms, log)")
    axes[0].legend(fontsize=7, frameon=False)
    fig.suptitle("RQ1 D1/D1-TC: per-run interval quantiles, 3 runs per platform (descriptive, no test)", fontsize=8, y=1.04)
    return _svg(fig, plt)


# ------------------------------------------------------------------------------------------------ tables
def t2(D):
    a = D["mb4_analysis"]["analysis"]
    c, desc = a["contrasts"], a["descriptives"]
    L = ["# T2. RQ2 matrix4 (mb-4) contrasts: target-clock actuator-interval P99.9",
         "",
         f"15 paired blocks, 45 accepted runs, fixed design analysed once (`{INPUTS['mb4_analysis'][0]}`). SESOI 0.5 ms.",
         "",
         "| Contrast | Paired HL (ms) | 95 % CI (ms) | Familywise 98.33 % CI (ms) | Holm p | Blocks positive | Frozen verdict |",
         "|---|---|---|---|---|---|---|"]
    for k, lab in CONTRASTS_RQ2:
        x = c[k]
        L.append(f"| {lab} | {fx(x['hodges_lehmann_paired'], 3)} | {ci(x['hl_ci95'], 3)} | {ci(x['hl_ci_familywise_98_33'], 3)} "
                 f"| {fp(x['holm_adjusted_p'])} | {fx(x['fraction_blocks_positive'] * 100, 0)} % | {x['verdict']} |")
    L += ["", "| Condition | Median P99.9 (ms) | Min | Max |", "|---|---|---|---|"]
    for k in COND:
        L.append(f"| {k} | {fx(desc[k]['median'], 3)} | {fx(desc[k]['min'], 3)} | {fx(desc[k]['max'], 3)} |")
    L += ["", f"Friedman (15 blocks, 3 conditions): Q = {fx(a['friedman']['q'], 1)}, p = {fp(a['friedman']['p'])}.", ""]
    return "\n".join(L)


def t5(D):
    r, s = D["p2_report"], D["sup1_v2"]
    L = ["# T5. RQ3 P2 availability and secondary outcomes (descriptive)", "",
         f"Source: `{INPUTS['p2_report'][0]}` (report v2) and `{INPUTS['sup1_v2'][0]}` (SUP-1 v2). "
         f"Attempts {r['n_attempts']}, accepted {r['n_accepted']}, invalid {r['n_invalid']}. "
         "All secondary contrasts are descriptive (paired HL with a 95 % block-bootstrap CI; no Holm; no label).", "",
         "## Availability (Clopper-Pearson 95 %)", "",
         "| Rung | Direction | Sent | Delivered | Delivered fraction | CP95 |", "|---|---|---|---|---|---|"]
    for rung in ("S0", "S1", "S2"):
        for dirn in ("h2t", "t2h"):
            x = r["availability"][rung]["datagram"][dirn]
            f = x["delivered_fraction"]
            L.append(f"| {rung} | {dirn} | {x['sent']} | {x['delivered']} | {fx(f['estimate'], 6)} | {ci(f['cp95'], 6)} |")
    L += ["", "## Secondary contrasts from report v2 (descriptive)", "",
          "| Outcome | Contrast | HL | 95 % CI |", "|---|---|---|---|"]
    for key, digits in (("host_observed_arrival_p99_9_ms", 3), ("gateway_cpu_fraction", 4),
                        ("px4_process_cpu_s_during_session", 3), ("gateway_serving_rss_growth_kb", 0)):
        for x in r["secondary_outcomes"][key]:
            L.append(f"| {key} | {x['contrast']} | {fx(x['hodges_lehmann'], digits)} | {ci(x['ci95'], digits)} |")
    pe = r["secondary_outcomes"]["packet_expansion"]
    L += ["", f"Packet expansion (protocol constant, not measured): S1 +{pe['S1_bytes']} B, S2 +{pe['S2_bytes']} B per datagram.",
          "", "## CPU frequency (ondemand governor, descriptive)", "",
          "| Rung | Median (kHz) | Fraction at minimum | Fraction at maximum |", "|---|---|---|---|"]
    for rung in ("S0", "S1", "S2"):
        x = r["frequency_summary_by_rung"][rung]
        L.append(f"| {rung} | {fx(x['median_khz'], 0)} | {fx(x['fraction_at_min'], 3)} | {fx(x['fraction_at_max'], 4)} |")
    lan = s["lan_bytes_per_second"]
    L += ["", "## SUP-1 v2 (descriptive; window-scoped bytes/s; carries the M13 cadence caveat)", "",
          "| Outcome | Contrast | HL | 95 % CI |", "|---|---|---|---|"]
    for key in ("h2t_bytes_per_s", "t2h_bytes_per_s"):
        for x in lan["metrics"][key]["contrasts"]:
            L.append(f"| {key} | {x['contrast']} | {fx(x['hodges_lehmann'], 1)} | {ci(x['ci95'], 1)} |")
    for x in lan["hil_sensor_cadence_pi_clock"]["contrasts"]:
        L.append(f"| hil_sensor_cadence_pi_clock (Hz) | {x['contrast']} | {fx(x['hodges_lehmann'], 3)} | {ci(x['ci95'], 3)} |")
    pc = s["px4_perf_counters"]
    L += ["", f"PX4 perf counters (session-scoped, not window-scoped): {pc['n_counters_reduced']} counters, "
              f"{pc['n_descriptive_intervals']} descriptive intervals, {pc['n_intervals_excluding_zero']} excluding 0. "
              "Per the source, about 5 % are expected to exclude 0 by chance, so no single interval is a finding; they are "
              "not adjusted for the HIL_SENSOR cadence (M13). Per-counter rows are in the source, not repeated here.", ""]
    return "\n".join(L)


def t_rq1(D):
    ps = D["d1_tc"]["part_s"]["per_platform_median_range"]
    d1 = D["d1_summary"]
    L = ["# RQ1 descriptive table (D1 and D1-TC), n = 3 runs per platform", "",
         "Median [min, max] over the 3 runs. Descriptive only: no test, no inference. Host-observed values are "
         "transport-inclusive (USB CDC for the STM32, UDP/Ethernet for the Pi), and the STM32 runs at its own operating "
         "point (100 Hz HIL, EKF2_PREDICT_US = 40000).", "",
         "| Quantity | Source | STM32H750 (NuttX) | Raspberry Pi 4B (Linux) |", "|---|---|---|---|"]

    def mr(x, d):
        return f"{fx(x['median'], d)} [{fx(x['min'], d)}, {fx(x['max'], d)}]"
    for key, lab, d in (("target_interval_ms.p50", "target-clock interval p50 (ms)", 2),
                        ("target_interval_ms.p95", "target-clock interval p95 (ms)", 2),
                        ("target_interval_ms.p99_9", "target-clock interval P99.9 (ms)", 2),
                        ("target_p99_9_over_p50", "target tail ratio P99.9/p50", 2),
                        ("host_arrival_interval_ms.p95", "host arrival interval p95 (ms)", 2),
                        ("host_arrival_interval_ms.p99_9", "host arrival interval P99.9 (ms)", 2),
                        ("host_minus_target_ms.p99_9", "host − target P99.9 (difference of percentiles, ms)", 2)):
        L.append(f"| {lab} | D1-TC | {mr(ps['stm32'][key], d)} | {mr(ps['pi'][key], d)} |")
    for key, lab, d, scale in (("actuator_rate_hz", "actuator frame rate (Hz)", 1, 1),
                               ("actuator_max_gap_s", "maximum actuator gap (ms)", 1, 1000)):
        a, b = d1["stm32"]["metrics"][key], d1["raspberry_pi"]["metrics"][key]
        f = lambda x: f"{fx(x['median'] * scale, d)} [{fx(x['min'] * scale, d)}, {fx(x['max'] * scale, d)}]"
        L.append(f"| {lab} | D1 | {f(a)} | {f(b)} |")
    L += ["", "Sequence evidence (D1-TC part Q): the frozen `cw-events-2` tracker logged no gap or anomaly event inside "
              "any run's window, so the no-sequence-evidence distributions equal the all-interval ones. Nothing is "
              "attributed to transport or target.", ""]
    return "\n".join(L)


def t1(D):
    m4 = D["mb4_analysis"]
    g = {k: D[k] for k in ("pilot_v1", "pilot_v3", "pilot_v4")}
    r2, mx, s29 = D["p2_report"], D["mx1_report"], D["t029_summary"]
    n29_rej = sum(1 for a in s29["attempts"] if a.get("eligibility_blockers"))
    n29_ab = sum(1 for a in s29["attempts"] if not a.get("eligibility_blockers"))
    rows = [
        ("RQ1", "TASK-028 D1 baseline", f"{len(D['d1_summary']['stm32']['run_ids'])} + {len(D['d1_summary']['raspberry_pi']['run_ids'])} accepted runs (STM32 + Pi)", "earlier rejected attempts: see source", "descriptive D1", "`evidence/task028_primary/summary.json`; protocol §23"),
        ("RQ1", "RQ1-TC1 (D1-TC)", "host-only analysis, run once", "-", "descriptive D1-TC; independent recompute 276/276", "`evidence/rq1_tc1/rq1_tc1_v1_2026-09-30.json`"),
        ("RQ1", "TASK-039 repeated campaign", "host-timing methods + 1 pilot window", "WSL QPC FAIL; native Python FAIL; compiled-C FAIL; T2 r3/r4 FAIL; pilot window STOPPED before measurement", "CLOSED (time box), no RQ1 result; v3 narrowed host-side PASS only", f"`docs/TASK-039_CLOSURE_2026-10-03.md` and `evidence/task039_closure/PROVENANCE_INDEX.md` (PR #36 @ {PR36})"),
        ("RQ2", "TASK-029 shared/heterogeneous", f"{s29['accepted_runs']} accepted (incl. 6 reused D1 baselines)", f"{n29_rej} rejected, {n29_ab} aborted before measurement", "descriptive (D2)", "`evidence/task029_shared/summary.json`"),
        ("RQ2", "TASK-034 pilot v1 (mb-1)", f"{g['pilot_v1']['P1_lifecycle']['valid_runs']}/{g['pilot_v1']['P1_lifecycle']['slots']} valid", f"positive control P3c {g['pilot_v1']['P3c_positive_control_detectable']['status']}", "FAILED pilot", "`evidence/task034/pilot/gate_report.json`"),
        ("RQ2", "TASK-034 pilot v2", "3 slots ran", "STOPPED at the first BW slot (sequence-anomaly gate)", "STOPPED pilot; no committed summary (M4)", "`docs/MSC_EVIDENCE_INVENTORY.md` §4"),
        ("RQ2", "TASK-034 pilot v3 (mb-3)", f"{g['pilot_v3']['P1_lifecycle']['valid_runs']}/{g['pilot_v3']['P1_lifecycle']['slots']} valid", f"positive control P3c {g['pilot_v3']['P3c_positive_control_detectable']['status']}", "FAILED pilot", "`evidence/task034/pilot_v3/gate_report.json`"),
        ("RQ2", "TASK-034 pilot v4 (mb-4)", f"{g['pilot_v4']['P1_lifecycle']['valid_runs']}/{g['pilot_v4']['P1_lifecycle']['slots']} valid", f"positive control P3c {g['pilot_v4']['P3c_positive_control_detectable']['status']}", "pilot passed", "`evidence/task034/pilot_v4/gate_report.json`"),
        ("RQ2", "TASK-034 matrix4 (mb-4)", f"{m4['accepted_runs']} accepted", f"{sum(v['rejected_measured'] for v in m4['rejection_by_condition'].values())} rejected, {sum(v['aborted'] for v in m4['rejection_by_condition'].values())} aborted", "confirmatory C1/C2", "`evidence/task034/matrix_v4/analysis.json`"),
        ("RQ3", "TASK-036 P2 matrix", f"{r2['n_attempts']} attempts, {r2['n_accepted']} accepted", f"{r2['n_invalid']} invalid (S1 sequence anomalies)", "qualified C3 (primary 11 blocks; 12-block sensitivity not Holm-significant)", "`report_corrected_v2_2026-09-27.json`"),
        ("RQ4", "TASK-035 rq4-mx-1 stage MX", f"{mx['n_attempts']} attempts, {mx['attempts_by_status']['ACCEPTED']} accepted", f"{mx['attempts_by_status']['INVALID']} invalid, {mx['attempts_by_status']['STOPPED']} stopped, {mx['attempts_by_status']['ABORTED']} aborted", "qualified C4", "`evidence/task035/mx1/report.json`"),
    ]
    L = ["# T1. Experiment ledger (accepted, failed and abandoned work)", "",
         "Counts are read from the cited committed source. Where only a text record exists, the row says so. Failed and "
         "abandoned methods are listed under their original labels and are never relabelled; the full narrative is in "
         "`docs/MSC_EVIDENCE_INVENTORY.md` §4.", "",
         "| RQ | Work | Attempts / valid | Failed, rejected or aborted | Outcome (original label) | Source |",
         "|---|---|---|---|---|---|"]
    L += [f"| {' | '.join(r)} |" for r in rows]
    L += ["", "Further failed or abandoned methods recorded only in text (TASK-026/027 bring-up, TASK-035 Stage 0/1 and "
              "A1 M1 STOP, TASK-036 P1/P2 tooling findings) are listed in `docs/MSC_EVIDENCE_INVENTORY.md` §4 and are not "
              "re-counted here.", ""]
    return "\n".join(L)


THREATS = [
    ("Single hardware unit per platform (one Pi 4B, one WeAct STM32H750)", "all", "No unit-to-unit variation is measured.", "§1 scope"),
    ("Transport-inclusive RQ1 host metrics (USB CDC vs UDP/Ethernet)", "RQ1", "D1-TC adds the target-clock view; attribution of the STM32 tail is not possible.", "M8"),
    ("STM32 runs at its own operating point (100 Hz HIL, EKF2_PREDICT_US = 40000)", "RQ1", "Stated with every RQ1 number.", "M8"),
    ("Host-input timing not validated for a repeated RQ1 campaign", "RQ1", "TASK-039 host-timing methods failed or were narrowed; closed without a result.", "TASK-039 closure (PR #36)"),
    ("n = 3 per platform, post-hoc descriptive RQ1", "RQ1", "No test; reported as median and range.", "D1-TC"),
    ("ondemand CPU governor (DVFS) not controlled", "RQ2, RQ3, RQ4", "Co-runner contrasts are total effects including DVFS; frequency reported descriptively.", "C4"),
    ("Pi kernel drift between campaigns; unattended upgrades", "RQ2", "Kernel recorded per manifest.", "M7"),
    ("Host/Pi clock-rate mismatch: PX4 fed 96.2–99.9 Hz HIL_SENSOR in P2", "RQ3", "CD-1 exploratory sensitivity run; confounding not ruled out.", "M13"),
    ("Selection risk in RQ3 P2 (11-block primary vs 12-block inclusion)", "RQ3", "Both reported side by side (F11).", "C3"),
    ("Disarmed, simulated plant for RQ1-RQ3; virtual actuators for RQ4", "all", "No physical-actuation, armed-STM32 or flight claim.", "Claim boundaries"),
    ("RQ4 primary is a CI bound, not an equivalence test; no timing-to-tracking positive control", "RQ4", "Stated with C4.", "C4"),
    ("Positive controls for interference type failed in RQ2 pilots", "RQ2", "PC3 shows instrument sensitivity only (F5).", "§4 method caveat"),
    ("Raw-evidence provenance gaps for TASK-027 plots and some manifests", "support", "Hash-pinned post hoc; see the inventory.", "M1-M4"),
]


def t3(D):
    L = ["# T3. Threats to validity", "",
         "Each row cites its record in `docs/MSC_EVIDENCE_INVENTORY.md` (or the TASK-039 closure record).", "",
         "| Threat | RQ | Handling / status | Record |", "|---|---|---|---|"]
    L += [f"| {a} | {b} | {c} | {d} |" for a, b, c, d in THREATS]
    return "\n".join(L) + "\n"


# ------------------------------------------------------------------------------------------------ summary
def summary(D):
    c = D["mb4_analysis"]["analysis"]["contrasts"]
    p2 = {x["contrast"]: x for x in D["p2_report"]["primary_confirmatory"]["contrasts"]}
    s1 = {x["contrast"]: x for x in D["p2_report"]["sensitivity_1_attempt1_confirmatory_with_eligible_inclusion"]["contrasts"]}
    ps = D["d1_tc"]["part_s"]["per_platform_median_range"]
    m = c["memory_effect"]
    return "\n".join([
        "# Results summaries (claim-bounded; no new statistic)", "",
        "**RQ1 (descriptive only).** Across 3 runs per platform, the STM32's target-clock actuator interval had a median "
        f"P99.9 of {fx(ps['stm32']['target_interval_ms.p99_9']['median'], 2)} ms against "
        f"{fx(ps['pi']['target_interval_ms.p99_9']['median'], 2)} ms on the Pi (tail ratio "
        f"{fx(ps['stm32']['target_p99_9_over_p50']['median'], 2)} vs {fx(ps['pi']['target_p99_9_over_p50']['median'], 2)}). "
        "This is a descriptive difference at different operating points and transports, not a tested platform effect. "
        "A repeated campaign (TASK-039) was attempted and closed without a result.", "",
        "**RQ2 (confirmed on the Pi, C1).** In 15 paired blocks, the memory-bandwidth co-runner raised the target-clock "
        f"actuator-interval P99.9 by {fx(m['hodges_lehmann_paired'], 2)} ms over a CPU-matched control (familywise 98.33 % "
        f"CI {ci(m['hl_ci_familywise_98_33'], 2)} ms, entirely beyond the 0.5 ms SESOI). The CPU-only contrast is non-zero "
        "but its magnitude relative to the SESOI is not established (C2). Disarmed, simulated plant, one Pi.", "",
        "**RQ3 (qualified, C3).** On 11 complete blocks the S2 rung shifted the P99.9 by "
        f"{fx(p2['S2-S0']['hodges_lehmann_ms'], 2)} ms vs S0 (Holm p = {fp(p2['S2-S0']['p_holm'])}), but the 12-block "
        f"inclusion sensitivity does not reach Holm significance (p = {fp(s1['S2-S0']['p_holm'])}). All "
        f"{D['p2_report']['n_invalid']} INVALID attempts were S1 sequence anomalies: two at attempt 1 (blocks 2 and 5) "
        "and block 5's retry, which left block 5 incomplete. The sensitivity re-admits the "
        f"{len(D['p2_report']['sensitivity_1_eligible_attempt1_outcomes_included'])} attempt-1 outcomes, so selection-risk "
        "uncertainty remains material. Report both, with that clustering and the post-outcome correction chronology "
        "(first look `9ace14b`, corrections `da4ec0d` and `345094c`); carry M13 (input cadence 96.2–99.9 Hz). Disarmed, "
        "simulated plant, Pi only. RQ3 is not solved.", "",
        "**RQ4 (qualified, C4).** Reuse F12/T6 unchanged: BW increased actuator-interval P99.9 by about 4.39 ms, while the "
        "8-block primary detected no 3-D tracking-RMSE effect larger than the 0.016 m SESOI (a CI bound, not equivalence). "
        "Quoted from inventory C4.", ""])


# ------------------------------------------------------------------------------------------------ render / check
def build():
    D, pins = load()
    pds = {"F2_rq2_matrix4_paired_blocks": (pd_f2(D), fig_f2), "F3_rq2_matrix4_contrasts": (pd_f3(D), fig_f3),
           "F5_rq2_positive_control_history": (pd_f5(D), fig_f5), "F11_rq3_p2_paired_differences": (pd_f11(D), fig_f11),
           "F_rq1_d1_descriptive_panel": (pd_rq1(D), fig_rq1)}
    files = {}
    for name, (pd, fn) in pds.items():
        files[f"{name}.svg"] = fn(pd)
        files[f"{name}_plotted_data.json"] = json.dumps(pd, indent=1, sort_keys=True) + "\n"
    files["T2_rq2_matrix4_contrasts.md"] = t2(D)
    files["T5_rq3_p2_availability_secondary.md"] = t5(D)
    files["T_rq1_d1_descriptive.md"] = t_rq1(D)
    files["T1_experiment_ledger.md"] = t1(D)
    files["T3_threats_to_validity.md"] = t3(D)
    files["RESULTS_SUMMARY.md"] = summary(D)
    files["inputs_pinned.json"] = json.dumps(pins, indent=1, sort_keys=True) + "\n"
    return files


def main(argv):
    files = build()
    if argv[1:] == ["render"]:
        for n, t in files.items():
            (HERE / n).write_text(t)
        print(f"rendered {len(files)} files")
        return 0
    if argv[1:] == ["check"]:
        bad = [n for n, t in files.items() if not (HERE / n).exists() or (HERE / n).read_text() != t]
        print("byte-identical" if not bad else f"DIFFER: {bad}")
        return 0 if not bad else 1
    raise SystemExit(__doc__)


if __name__ == "__main__":
    sys.exit(main(sys.argv))
