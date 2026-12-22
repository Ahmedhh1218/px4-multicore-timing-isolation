#!/usr/bin/env python3
"""Regenerate the TASK-034 (design mb-2 or mb-3) analysis for one stage, fail-closed.

Two loading modes, both refusing ambiguous evidence with an error rather than dropping it:
- --runs-dir: scans the raw run directories, checks every slot (one accepted run bound to its design hash, stage, seed, block,
  condition and scheduled run order; hash-verified manifest; no duplicate, stale or foreign directories; attempts log
  consistent), replays every co-runner block against its raw log and recomputes each run's outcomes from raw events;
- --manifests-dir: the same slot and binding checks on committed manifests only (no raw logs, so no replay: labelled).
An incomplete stage produces no confirmatory inference: it exits non-zero unless --allow-incomplete, which then writes only counts.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(REPO))

from common_pil.manifest_rules import validate_manifest  # noqa: E402
from common_pil.membw import analysis, replay, registry, slots  # noqa: E402


def load_from_runs(runs_dir, stage, matrix_id):
    state = slots.inspect_stage(runs_dir, matrix_id, stage, validate_manifest, Path(runs_dir) / f"attempts_{stage}.json")
    rows, rejection = [], {}
    for s in state["slots"]:
        c = rejection.setdefault(s["condition"], {"accepted": 0, "rejected_measured": 0, "aborted": 0})
        c["rejected_measured"] += s["measured_failed"]
        c["aborted"] += s["aborted"]
        # plan 41.72 review r2: attempts that failed before measurement (run-result aborts; NOT preflight-abort
        # exceptions, which are not attempts); used only by failed_attempt_differential_fisher_p
        c["aborted_attempts"] = c.get("aborted_attempts", 0) + len(s.get("aborted_dirs", []))
        if s["state"] != "accepted":
            continue
        diffs = replay.replay(s["manifest"], s["dir"])
        if diffs:
            raise slots.SlotError(f"{s['dir'].name}: raw-log replay disagrees with the manifest: {diffs[:2]}")
        r = analysis.run_outcomes(s["manifest"], s["dir"])
        if not r["manifest_consistent"]:
            raise slots.SlotError(f"{s['dir'].name}: raw-recomputed primary outcome differs from the manifest")
        rows.append(r)
        c["accepted"] += 1
    return rows, rejection, state["incomplete_blocks"], True


def load_from_manifests(manifests_dir, stage, matrix_id):
    manifests = [json.loads(p.read_text()) for p in sorted(Path(manifests_dir).glob("*.json"))]
    info = slots.inspect_manifests(manifests, matrix_id, stage, validate_manifest)
    return manifests, info


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--design", choices=[d for d in registry.VERSIONS if d != "mb-1"], default=registry.CURRENT)
    ap.add_argument("--stage", required=True, help="a stage of the chosen versioned design (for example pilot4/matrix4 for mb-4)")
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--runs-dir")
    src.add_argument("--manifests-dir")
    ap.add_argument("--out", required=True)
    ap.add_argument("--resamples", type=int, default=10000)
    ap.add_argument("--allow-incomplete", action="store_true")
    a = ap.parse_args()
    if a.stage not in registry.stage_names(a.design):
        ap.error(f"stage {a.stage!r} is not a stage of design {a.design}: {registry.stage_names(a.design)}")
    matrix_id = a.design
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    try:
        if a.runs_dir:
            rows, rejection, incomplete, replayed = load_from_runs(a.runs_dir, a.stage, matrix_id)
        else:
            raise slots.SlotError("--manifests-dir mode is for slot/binding checks only; the confirmatory analysis needs raw logs (--runs-dir)")
    except slots.SlotError as exc:
        print(f"REFUSED (fail-closed): {exc}", file=sys.stderr)
        return 4
    if incomplete and not a.allow_incomplete:
        print(f"REFUSED: incomplete blocks {incomplete}; no confirmatory inference on an incomplete design", file=sys.stderr)
        return 5
    result = {"stage": a.stage, "design": matrix_id, "design_sha256": registry.matrix_sha256(matrix_id), "accepted_runs": len(rows),
              "incomplete_blocks": incomplete, "raw_log_replay_verified": replayed,
              "rejection_by_condition": {c: {k: v for k, v in d.items() if k != "aborted_attempts"} for c, d in rejection.items()}}
    fisher = {}
    conds = sorted(rejection)
    for i, c1 in enumerate(conds):
        for c2 in conds[i + 1:]:
            d1, d2 = rejection[c1], rejection[c2]
            fisher[f"{c1} vs {c2}"] = analysis.fisher_exact_2x2(d1["rejected_measured"], d1["accepted"], d2["rejected_measured"], d2["accepted"])
    result["rejection_differential_fisher_p"] = fisher
    fail = {}  # plan 41.72 (review r1): every failed attempt (measured rejections AND pre-measurement aborts) by condition
    for i, c1 in enumerate(conds):
        for c2 in conds[i + 1:]:
            d1, d2 = rejection[c1], rejection[c2]
            fail[f"{c1} vs {c2}"] = analysis.fisher_exact_2x2(d1["rejected_measured"] + d1.get("aborted_attempts", 0),
                                                              d1["accepted"],
                                                              d2["rejected_measured"] + d2.get("aborted_attempts", 0),
                                                              d2["accepted"])
    result["failed_attempt_differential_fisher_p"] = fail
    result["failed_attempts_by_condition"] = {c: {"rejected_measured": d["rejected_measured"],
                                                  "aborted_before_measurement": d.get("aborted_attempts", 0),
                                                  "accepted": d["accepted"]} for c, d in rejection.items()}
    if incomplete:
        result["status"] = "incomplete: counts only, no inference"
    elif registry.matrix(matrix_id)["stages"][a.stage]["role"] == "pilot":
        result["status"] = "complete pilot"
        result["pilot_gates_numeric"] = analysis.pilot_gates(rows, None, registry.matrix(matrix_id))
    else:
        result["status"] = "complete matrix"
        if matrix_id in registry.MEMGUARD_DESIGNS:  # TASK-043 mb-11: its own families (analysis_mb11; plan 49.5)
            if matrix_id == "mb-11":  # the Pi's frozen analysis, byte-identical to its power pin (plan 41.64)
                from common_pil.membw import analysis_mb11 as an11
                result["analysis"] = {"mb11": an11.analyse(rows, a.stage)}
            else:  # board replicas: the design-driven copy (pair tables from the design)
                from common_pil.membw import analysis_mb11i as an11
                result["analysis"] = {"mb11": an11.analyse(rows, a.stage, matrix_id)}
        else:
            result["analysis"] = analysis.analyse_blocked(rows, matrix_id, a.resamples)
        if matrix_id in registry.BURST_DESIGNS and matrix_id not in registry.MEMGUARD_DESIGNS:  # TASK-043 mb-9: compute family and joint reading (analysis_mb9)
            from common_pil.membw import analysis_mb9
            result["analysis"]["mb9"] = analysis_mb9.analyse(rows, matrix_id, result["analysis"], a.resamples)
    if rows:
        with open(out / "per_run.csv", "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=sorted({k for r in rows for k in r}))
            w.writeheader()
            w.writerows(sorted(rows, key=lambda r: (r["block"], r["run_order"])))
    (out / "analysis.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    print(json.dumps({k: result[k] for k in ("status", "accepted_runs", "incomplete_blocks")}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
