"""Fail-closed slot accounting for the TASK-034 campaign (resume and analysis share this code).

A slot is (stage, block, condition) with a scheduled position fixed by the design's seed. Every directory named for a slot
is an attempt. The rules below refuse, instead of guessing, whenever the evidence on disk is ambiguous:
- an "accepted" run must have a successful process-exit record, a readable manifest whose hash equals the one its result
  recorded, must validate, and must be bound to exactly this slot (design hash, stage, seed, block, condition, scheduled order);
- more than one accepted run for a slot, an accepted run bound to another design or schedule, an attempt directory without a
  readable result, an attempt directory that matches no scheduled slot, an attempts log naming a directory that does not
  exist, and an exhausted attempt budget all raise SlotError;
- an incomplete block is reported as such and the analysis refuses to run on it.

The one narrow exception to "an attempt directory without a readable result raises" is a named, hash-pinned entry in
PREFLIGHT_ABORT_EXCEPTIONS_PATH (`evidence/task034/pilot4_preflight_abort_exceptions.json`, committed and reviewed). It
recognises specific, already-diagnosed directories where the interruption is independently evidenced (by the SHA-256 of the
canonicalized, sort_keys=True content of that directory's own process_exit.json and its single matching attempts-log entry,
not raw file bytes) to have happened before any measurement
and before pi_primary_runtime.py ever wrote a run_result.json for that attempt. This is not a general rule: a directory not
named there, or named there but whose evidence does not hash-match the pinned record, still raises exactly as before. See
`_preflight_abort_exception` and an internal handoff note.
"""
import hashlib
import json
import re
from pathlib import Path

from common_pil.membw import registry, schedule

MEASURED_ATTEMPT_BUDGET = 2
_DIR = re.compile(r"^(?P<slot>[a-z0-9]+-b\d{2}-[A-Za-z0-9]+)-a(?P<n>\d+)-\d{8}T\d{6}Z$")
REPO = Path(__file__).resolve().parents[2]
PREFLIGHT_ABORT_EXCEPTIONS_PATH = REPO / "evidence/task034/pilot4_preflight_abort_exceptions.json"


class SlotError(RuntimeError):
    """The on-disk evidence is stale, duplicated, mismatched or incomplete: stop and diagnose."""


def slot_id(stage, block, cond):
    return f"{stage}-b{block:02d}-{cond}"


def expected_slots(matrix_id, stage):
    """[(block, run_order, condition, slot_id)] in scheduled order for the whole fixed stage."""
    st = registry.matrix(matrix_id)["stages"][stage]
    method = registry.matrix(matrix_id).get("schedule_method", "shuffle")
    return [(b, o, c, slot_id(stage, b, c))
            for b, o, c in schedule.schedule(st["seed"], st["fixed_blocks"], st["conditions"], method)]


def _read_json(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def check_binding(manifest, matrix_id, stage, block, order, cond):
    """Errors (empty = bound) if a manifest is not exactly this slot of this design."""
    exp = manifest.get("experiment") or {}
    st = registry.matrix(matrix_id)["stages"][stage]
    want = {"kind": "mb1", "matrix_id": matrix_id, "matrix_sha256": registry.matrix_sha256(matrix_id), "stage": stage,
            "schedule_seed": st["seed"], "block": block, "run_order": order, "condition": cond, "role": st["role"]}
    return [f"{k}: manifest has {exp.get(k)!r}, slot requires {v!r}" for k, v in want.items() if exp.get(k) != v]


def _sha256_json(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True).encode()).hexdigest()


def _load_preflight_abort_exceptions(path):
    if not path or not Path(path).is_file():
        return {}
    data = _read_json(path)
    return data.get("exceptions", {}) if isinstance(data, dict) else {}


def _preflight_abort_exception(d, runs_dir, stage, exceptions):
    """True only for a directory whose own evidence hash-matches a named, committed, pre-diagnosed exception.

    `run_one()` writes this marker in two statements (mkdir(), then the write); a SIGKILL landing in that exact gap would
    still leave a directory with no run_result.json and no name in this allowlist, which correctly raises SlotError below
    and needs its own reviewed exception if it ever happens -- this function narrows what is forgiven, it does not widen it.

    Every condition below must hold; anything else (unknown name, any hash mismatch, a run_result.json or manifest.json now
    present, an ambiguous or missing attempts-log entry, a returncode that is not a signal death, a claimed
    primary_comparative) is refused and the caller raises SlotError exactly as it would with no exceptions file at all.
    """
    entry = exceptions.get(d.name)
    if entry is None:
        return False
    if (d / "run_result.json").is_file() or (d / "manifest.json").is_file():
        return False
    pe = _read_json(d / "process_exit.json")
    if pe is None or _sha256_json(pe) != entry.get("process_exit_sha256"):
        return False
    if not isinstance(pe.get("returncode"), int) or pe["returncode"] >= 0 or pe.get("reported_primary_comparative") is not None:
        return False
    attempts_log = _read_json(Path(runs_dir) / f"attempts_{stage}.json")
    if not isinstance(attempts_log, list):
        return False
    matches = [e for e in attempts_log if e.get("run_dir") == d.name]
    if len(matches) != 1:
        return False
    att = matches[0]
    if _sha256_json(att) != entry.get("attempts_entry_sha256"):
        return False
    return att.get("reached_measurement") is False and att.get("measurement_error") is None


def inspect_slot(runs_dir, matrix_id, stage, block, order, cond, validate, raise_on_budget=True,
                  preflight_abort_exceptions_path=PREFLIGHT_ABORT_EXCEPTIONS_PATH):
    """State of one slot. validate(manifest) -> list of errors. Raises SlotError on any ambiguity.

    An exhausted attempt budget raises when the slot is inspected for (re)running; the driver passes raise_on_budget=False
    right after an attempt so the attempt that exhausted it is recorded before the campaign stops.
    """
    runs_dir = Path(runs_dir)
    sid = slot_id(stage, block, cond)
    attempts, accepted, measured, aborted = [], [], 0, 0
    aborted_dirs = []  # plan 41.72: run-result aborts (not preflight exceptions), checked for mb-11i-a2 records
    exceptions = None
    for d in sorted(runs_dir.glob(f"{sid}-a*")):
        m = _DIR.match(d.name)
        if not d.is_dir() or not m or m["slot"] != sid:
            continue
        res = _read_json(d / "run_result.json")
        if res is None:
            if exceptions is None:
                exceptions = _load_preflight_abort_exceptions(preflight_abort_exceptions_path)
            if _preflight_abort_exception(d, runs_dir, stage, exceptions):
                attempts.append(d.name)
                aborted += 1
                continue
            raise SlotError(f"{d.name}: attempt directory has no readable run_result.json; diagnose before continuing")
        attempts.append(d.name)
        if res.get("primary_comparative") is True:
            accepted.append(d)
        elif res.get("measurement_persisted_before_teardown") is True:
            measured += 1
        else:
            aborted += 1
            aborted_dirs.append(d.name)
    if len(accepted) > 1:
        raise SlotError(f"{sid}: {len(accepted)} accepted runs ({[d.name for d in accepted]}); exactly one is allowed")
    if accepted:
        d = accepted[0]
        res = _read_json(d / "run_result.json")
        process_exit = _read_json(d / "process_exit.json")
        if process_exit is None or process_exit.get("returncode") != 0 or process_exit.get("reported_primary_comparative") is not True:
            raise SlotError(f"{d.name}: accepted result lacks a successful, matching process-exit record")
        mf = d / "manifest.json"
        if not mf.is_file():
            raise SlotError(f"{d.name}: accepted run has no manifest.json")
        if hashlib.sha256(mf.read_bytes()).hexdigest() != res.get("manifest_sha256"):
            raise SlotError(f"{d.name}: manifest hash differs from the one recorded in run_result.json (edited or stale)")
        manifest = json.loads(mf.read_text())
        errs = validate(manifest)
        if errs:
            raise SlotError(f"{d.name}: accepted manifest no longer validates: {errs[:2]}")
        if not manifest["comparison_eligibility"]["primary_comparative"]:
            raise SlotError(f"{d.name}: run_result says accepted but the manifest is not primary-eligible")
        bad = check_binding(manifest, matrix_id, stage, block, order, cond)
        if bad:
            raise SlotError(f"{d.name}: accepted run is bound to a different design or schedule: {bad[:2]}")
        return {"slot": sid, "state": "accepted", "dir": d, "manifest": manifest, "attempts": attempts, "measured_failed": measured,
                "aborted": aborted, "aborted_dirs": aborted_dirs}
    if measured >= MEASURED_ATTEMPT_BUDGET and not raise_on_budget:
        return {"slot": sid, "state": "exhausted", "dir": None, "manifest": None, "attempts": attempts, "measured_failed": measured,
                "aborted": aborted, "aborted_dirs": aborted_dirs}
    if measured >= MEASURED_ATTEMPT_BUDGET:
        raise SlotError(f"{sid}: {measured} measured attempts and none accepted; the budget of {MEASURED_ATTEMPT_BUDGET} is exhausted")
    return {"slot": sid, "state": "open", "dir": None, "manifest": None, "attempts": attempts, "measured_failed": measured, "aborted": aborted,
            "aborted_dirs": aborted_dirs}


def check_no_foreign_dirs(runs_dir, matrix_id, stage):
    """Every directory of this stage must belong to a scheduled slot (catches leftovers from another seed or block count)."""
    valid = {sid for _, _, _, sid in expected_slots(matrix_id, stage)}
    for d in Path(runs_dir).glob(f"{stage}-b*"):
        m = _DIR.match(d.name)
        if d.is_dir() and (not m or m["slot"] not in valid):
            raise SlotError(f"{d.name}: does not match any scheduled slot of {matrix_id}/{stage} (stale or foreign directory)")


def check_attempts_file(path, runs_dir):
    """An attempts log may only name directories that exist (a stale log would hide or invent attempts)."""
    entries = _read_json(path) if Path(path).is_file() else []
    if entries is None:
        raise SlotError(f"{path}: attempts log is unreadable")
    for e in entries:
        if e.get("run_dir") is not None and not (Path(runs_dir) / e["run_dir"]).is_dir():
            raise SlotError(f"{path}: names {e['run_dir']}, which does not exist (stale attempts log)")
    return entries


def inspect_stage(runs_dir, matrix_id, stage, validate, attempts_path=None,
                  preflight_abort_exceptions_path=PREFLIGHT_ABORT_EXCEPTIONS_PATH):
    """All slots of a stage in scheduled order plus block completeness. Raises SlotError on any ambiguity."""
    check_no_foreign_dirs(runs_dir, matrix_id, stage)
    if attempts_path:
        check_attempts_file(attempts_path, runs_dir)
    slots = [inspect_slot(runs_dir, matrix_id, stage, b, o, c, validate,
                          preflight_abort_exceptions_path=preflight_abort_exceptions_path) | {"block": b, "run_order": o, "condition": c}
             for b, o, c, _ in expected_slots(matrix_id, stage)]
    blocks = {}
    for s in slots:
        blocks.setdefault(s["block"], []).append(s)
    incomplete = sorted(b for b, ss in blocks.items() if any(x["state"] != "accepted" for x in ss))
    if matrix_id == "mb-11i":  # plan 41.72 (review r1): every aborted attempt must be a classified mb-11i-a2 startup failure
        from common_pil.membw import startup_a2
        bad = startup_a2.unbound_aborts(runs_dir, stage, [(s["slot"], n) for s in slots for n in s.get("aborted_dirs", [])])
        if bad:
            raise SlotError(f"aborted mb-11i attempt(s) without a valid mb-11i-a2 classification record: {bad[:3]}")
    return {"slots": slots, "incomplete_blocks": incomplete, "complete": not incomplete,
            "fixed_blocks": registry.matrix(matrix_id)["stages"][stage]["fixed_blocks"]}


def inspect_manifests(manifests, matrix_id, stage, validate):
    """The same checks for a directory of manifests without raw run directories (no replay possible)."""
    exp_slots = {(b, c): o for b, o, c, _ in expected_slots(matrix_id, stage)}
    seen = {}
    for m in manifests:
        errs = validate(m)
        if errs:
            raise SlotError(f"{m.get('run_id')}: manifest does not validate: {errs[:2]}")
        if not m["comparison_eligibility"]["primary_comparative"]:
            raise SlotError(f"{m['run_id']}: manifest is not primary-eligible")
        e = m["experiment"]
        key = (e["block"], e["condition"])
        if key not in exp_slots:
            raise SlotError(f"{m['run_id']}: bound to no scheduled slot of {matrix_id}/{stage}")
        bad = check_binding(m, matrix_id, stage, e["block"], exp_slots[key], e["condition"])
        if bad:
            raise SlotError(f"{m['run_id']}: bound to a different design or schedule: {bad[:2]}")
        if key in seen:
            raise SlotError(f"slot {key}: two manifests ({seen[key]}, {m['run_id']})")
        seen[key] = m["run_id"]
    blocks = sorted({b for b, _ in exp_slots})
    conds = sorted({c for _, c in exp_slots})
    incomplete = [b for b in blocks if any((b, c) not in seen for c in conds)]
    return {"present": len(seen), "expected": len(exp_slots), "incomplete_blocks": incomplete, "complete": not incomplete}
