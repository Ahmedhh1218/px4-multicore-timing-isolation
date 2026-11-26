#!/usr/bin/env python3
"""Run the TASK-034 stages of the current design in the predeclared seeded block-balanced order; resumable and fail-closed.

Stages are fixed (pilot: 3 blocks, matrix: 15 blocks; current `pilot4`/`matrix4`, with previous designs kept versioned); there is no block-count argument and no outcome-dependent
extension. Before anything runs, and again after every run, the on-disk evidence is inspected by `membw/slots.py`; any
stale, duplicate, mismatched or unreadable slot stops the campaign (SlotError) instead of being worked around. A slot has at
most two measured attempts; an attempt aborted before any measurement is recorded but does not use the budget. Every
attempt directory is kept and nothing is replaced or relabelled.

This program starts Pi runs. It must only be launched deliberately, after review of the frozen design.
"""
import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO))

from common_pil.membw import pilot_report, registry, slots  # noqa: E402

MATRIX_ID = registry.CURRENT
RUNS = REPO / "evidence/runs/task034"


def attempts_path(runs_dir, stage):
    return Path(runs_dir) / f"attempts_{stage}.json"


def record_failed_attempt(runs_dir, stage, sid, state_before, state_after, result, returncode, stderr):
    path = attempts_path(runs_dir, stage)
    entries = json.loads(path.read_text()) if path.is_file() else []
    n = len(state_before["attempts"]) + 1
    new_dirs = [d for d in state_after["attempts"] if d not in state_before["attempts"]]
    entries.append({"slot": sid, "attempt": n, "run_dir": new_dirs[-1] if new_dirs else None, "returncode": returncode,
                    "reached_measurement": result.get("measurement_persisted_before_teardown") is True,
                    "primary_comparative": result.get("primary_comparative"),
                    "eligibility_blockers": result.get("eligibility_blockers"),
                    "measurement_error": result.get("measurement_error"), "stderr_tail": stderr.strip().splitlines()[-3:]})
    path.write_text(json.dumps(entries, indent=2))


def drive(stage, runs_dir, execute, validate, matrix_id=MATRIX_ID, log=print):
    """Run every open slot in scheduled order. Returns 0 when all slots are filled, 3 on the first failed slot.

    execute(sid, block, order, cond, attempt_no) must perform one run and create its directory under runs_dir.
    Raises slots.SlotError on any ambiguity (never returns a partial success).
    """
    runs_dir = Path(runs_dir)
    slots.check_no_foreign_dirs(runs_dir, matrix_id, stage)
    slots.check_attempts_file(attempts_path(runs_dir, stage), runs_dir)
    fixed = registry.matrix(matrix_id)["stages"][stage]["fixed_blocks"]
    for block, order, cond, sid in slots.expected_slots(matrix_id, stage):
        state = slots.inspect_slot(runs_dir, matrix_id, stage, block, order, cond, validate)
        if state["state"] == "accepted":
            log(f"skip {sid} (accepted: {state['dir'].name})")
            continue
        n = len(state["attempts"]) + 1
        log(f"[{time.strftime('%H:%M:%S')}] START {sid} order {order} attempt {n}")
        result, returncode, stderr = execute(sid, block, order, cond, n)
        new_dirs = [d for d in runs_dir.glob(f"{sid}-a{n}-*") if d.is_dir() and d.name not in state["attempts"]]
        if len(new_dirs) > 1:
            raise slots.SlotError(f"{sid}: execution created {len(new_dirs)} directories for one attempt")
        if new_dirs:
            (new_dirs[0] / "process_exit.json").write_text(json.dumps({"returncode": returncode,
                "reported_primary_comparative": (result or {}).get("primary_comparative")}, sort_keys=True) + "\n")
        if returncode != 0:
            record_failed_attempt(runs_dir, stage, sid, state,
                                  {"attempts": state["attempts"] + [d.name for d in new_dirs]},
                                  result or {}, returncode, stderr or "")
            log(f"[{time.strftime('%H:%M:%S')}] FAIL {sid}: subprocess exit {returncode}")
            return 3
        after = slots.inspect_slot(runs_dir, matrix_id, stage, block, order, cond, validate, raise_on_budget=False)
        ok = after["state"] == "accepted" and (result or {}).get("primary_comparative") is True
        if not ok:
            record_failed_attempt(runs_dir, stage, sid, state, after, result or {}, returncode, stderr or "")
        log(f"[{time.strftime('%H:%M:%S')}] {'PASS' if ok else 'FAIL'} {sid} attempt {n}")
        if not ok:
            return 3
    log(f"ALL SLOTS FILLED for {stage} (fixed {fixed} blocks)")
    return 0


def subprocess_executor(stage, runs_dir, matrix_id=MATRIX_ID):
    fixed = registry.matrix(matrix_id)["stages"][stage]["fixed_blocks"]
    role = registry.matrix(matrix_id)["stages"][stage]["role"]

    def execute(sid, block, order, cond, n):
        out = Path(runs_dir) / f"{sid}-a{n}-{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}"
        cmd = [sys.executable, str(REPO / "common_pil/membw_run.py"), "--out-dir", str(out), "--matrix-id", matrix_id, "--stage", stage,
               "--condition", cond, "--role", role, "--block", str(block), "--run-order", str(order), "--planned-blocks", str(fixed),
               "--duration-s", "300"]
        done = subprocess.run(cmd, capture_output=True, text=True)
        Path(str(out) + ".log").write_text(done.stdout + "\n--- stderr ---\n" + done.stderr)
        rr = out / "run_result.json"
        return (json.loads(rr.read_text()) if rr.is_file() else {}), done.returncode, done.stderr
    return execute


def require_verified_pilot(runs_dir, report_path, calibration_path, teardown_path, validate, matrix_id=MATRIX_ID):
    """The immutable PASS report must match fresh raw-log replay of this exact complete pilot."""
    pilot_stage = registry.stage_by_role(matrix_id, "pilot")
    primary_stage = registry.stage_by_role(matrix_id, "primary")
    pilot = slots.inspect_stage(runs_dir, matrix_id, pilot_stage, validate)
    report_path = Path(report_path)
    if not (pilot["complete"] and report_path.is_file()):
        raise slots.SlotError(f"{primary_stage} requires a complete {pilot_stage} and an immutable gate report")
    current = pilot_report.verified_report(runs_dir, calibration_path, teardown_path, matrix_id)
    if json.loads(report_path.read_text()) != pilot_report.canonical(current) or current["overall"]["pilot_passes"] is not True:
        raise slots.SlotError(f"{primary_stage} refused: pilot gate report is stale, unbound, or does not PASS")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--stage", choices=registry.stage_names(MATRIX_ID), required=True)
    ap.add_argument("--runs-dir", default=str(RUNS))
    a = ap.parse_args()
    from common_pil.manifest_rules import validate_manifest
    Path(a.runs_dir).mkdir(parents=True, exist_ok=True)
    if registry.matrix(MATRIX_ID)["stages"][a.stage]["role"] == "primary":
        sub = REPO / "evidence/task034" / f"pilot_v{MATRIX_ID.split('-')[1]}"
        require_verified_pilot(a.runs_dir, sub / "gate_report.json", REPO / "evidence/task034/calibration_summary.json",
                               sub / "teardown_check.json", validate_manifest, MATRIX_ID)
    return drive(a.stage, a.runs_dir, subprocess_executor(a.stage, a.runs_dir), validate_manifest)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except slots.SlotError as exc:
        print(f"STOP (fail-closed): {exc}", file=sys.stderr)
        sys.exit(4)
