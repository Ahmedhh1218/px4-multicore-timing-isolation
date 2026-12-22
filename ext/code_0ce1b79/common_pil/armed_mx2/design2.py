"""TASK-042 design binding, schedule and fail-closed attempt accounting (plan §8). Pure host code.

Slots: `<stage>-bNN-<COND>` in seeded Williams order (14 MX blocks balance first-order carry-over for 7 conditions).
Attempts: `<slot>-aN/` with an attempt_result.json written by evidence2. Rules: a STOPPED attempt stops the campaign;
an ACCEPTED attempt fills the slot; at most 2 measured attempts (ACCEPTED or INVALID) per slot and at most 3 ABORTED
(pre-measurement) attempts; a slot that exhausts either budget stops the campaign (its block can no longer be complete).
"""
import hashlib
import json
import re
from pathlib import Path

from common_pil.armed_mx2 import analysis2, evidence2, live2
from common_pil.membw import schedule as msched

DESIGN_PATH = analysis2.DESIGN_PATH
CONDITIONS = analysis2.CONDITIONS
NON_ATTEMPT_DIRS = frozenset({"bench_co_runner"})  # plan 45.12: known non-attempt directories in an M0 root
ATTEMPT_RE = re.compile(r"^(?P<slot>(?:m0|m1|mx|f|is)-b\d\d-[A-Z0-9]+)-a(?P<n>\d+)$")  # is: plan 48 (Exp 9 IS)


class Stop(RuntimeError):
    """An accounting or verification inconsistency, or a STOPPED attempt: the campaign does not proceed."""


def load(allow_draft=False, version="mx2-2"):
    """(design, design_sha256, A2 spec): the design validated by analysis2.load_design and the hash-locked A2.
    version: 'mx2-2' (Experiment 4, unchanged) or 'mx2i-1' (TASK-043 plan 41.70, its i.MX 8M Plus replica)."""
    path, sha = analysis2.VERSIONS[version]
    d, sha = analysis2.load_design(path, sha, allow_draft)
    return d, sha, live2.load_a2()


def load_mx3(allow_draft=False):
    """TASK-043 Experiment 6: (design mx3-1, sha256, A2 spec), validated by analysis3.load_design."""
    from common_pil.armed_mx2 import analysis3
    d, sha = analysis3.load_design(analysis3.DESIGN_PATH, analysis3.DESIGN_SHA256, allow_draft)
    return d, sha, live2.load_a2()


def load_mx4(allow_draft=False):
    """TASK-043 Experiment 8: (design mx4-1, sha256, A2 spec), validated by analysis4.load_design."""
    from common_pil.armed_mx2 import analysis4
    d, sha = analysis4.load_design(analysis4.DESIGN_PATH, analysis4.DESIGN_SHA256, allow_draft)
    return d, sha, live2.load_a2()


def load_mx5(allow_draft=False):
    """TASK-043 Experiment 9: (design mx5-1, sha256, A2 spec), validated by analysis5.load_design."""
    from common_pil.armed_mx2 import analysis5
    d, sha = analysis5.load_design(analysis5.DESIGN_PATH, analysis5.DESIGN_SHA256, allow_draft)
    return d, sha, live2.load_a2()


def load_version(version, allow_draft=False):
    """Dispatch by design version (plan section 14 item 8): 'mx2-2' (Experiment 4) or 'mx3-1' (Experiment 6)."""
    if version in ("mx2-2", "mx2i-1"):  # plan 41.70: mx2i-1 = Experiment 4's path on the board
        return load(allow_draft, version)
    if version == "mx3-1":
        return load_mx3(allow_draft)
    if version == "mx4-1":
        return load_mx4(allow_draft)
    if version == "mx5-1":
        return load_mx5(allow_draft)
    raise Stop(f"unknown armed design version {version!r}")


STATUSES = ("ACCEPTED", "INVALID", "ABORTED", "STOPPED")


def stage_cfg(d, stage):
    if stage not in ("F", "M0", "M1", "MX", "IS") or stage not in d["stages"]:
        raise Stop(f"unknown stage {stage!r}")
    return d["stages"][stage]


def schedule(d, stage, conditions=None):
    """Slots of one stage. The condition set is the design's own (for mx2-2 identical to CONDITIONS, which
    analysis2.load_design enforces, so Experiment 4's schedule is unchanged)."""
    cfg = stage_cfg(d, stage)
    if conditions is None:  # plan 48: a stage may name its own condition subset (mx5-1 IS: C0, BW); others: the design's
        conditions = tuple(cfg.get("conditions") or d["conditions"])
    conditions = tuple(conditions)
    if stage == "F":  # feasibility: armed C0 runs only (plan §4)
        return [{"slot": f"f-b{b:02d}-C0", "block": b, "position": 1, "condition": "C0"} for b in range(1, cfg["runs"] + 1)]
    rows = []
    for b in range(1, cfg["fixed_blocks"] + 1):
        order = msched.block_order(cfg["seed"], b, list(conditions), "williams")
        for pos, c in enumerate(order, 1):
            rows.append({"slot": f"{stage.lower()}-b{b:02d}-{c}", "block": b, "position": pos, "condition": c})
    return rows


def schedule_sha256(rows):
    return hashlib.sha256(json.dumps(rows, sort_keys=True).encode()).hexdigest()


def read_attempts(root, rows, verify):
    """{slot: [(n, result), ...]} from attempt directories. Every result is REPLAYED from its raw files by `verify(dir,
    row, n)` (evidence2.verify_attempt in production; implementation review r1, B4): an edited or unverifiable result,
    an unknown status, or an unknown or malformed directory stops the campaign."""
    by_slot_row = {r["slot"]: r for r in rows}
    slots = set(by_slot_row)
    out = {s: [] for s in slots}
    for p in sorted(Path(root).iterdir()) if Path(root).is_dir() else []:
        if not p.is_dir():
            continue
        if p.name in NON_ATTEMPT_DIRS:  # plan 45.12: the c5 bench's retained co-runner logs (read by pilot4)
            continue
        m = ATTEMPT_RE.match(p.name)
        if not m or m["slot"] not in slots:
            raise Stop(f"foreign directory in the campaign root: {p.name}")
        try:
            res = verify(p, by_slot_row[m["slot"]], int(m["n"]))
        except Exception as e:  # noqa: BLE001
            raise Stop(f"{p.name}: attempt result not verified against its raw files: {e}") from None
        if not isinstance(res, dict) or res.get("slot") != m["slot"] or res.get("attempt") != int(m["n"]) \
                or res.get("status") not in STATUSES:
            raise Stop(f"{p.name}: missing, mismatched or unknown-status attempt result")
        out[m["slot"]].append((int(m["n"]), res))
    for s, lst in out.items():
        ns = sorted(n for n, _ in lst)
        if ns != list(range(1, len(ns) + 1)):
            raise Stop(f"{s}: attempt numbers {ns} are not 1..n")
    return out


def next_action(rows, by_slot, design_sha):
    """('done', None) | ('run', (row, attempt_n)) | raises Stop."""
    for row in rows:
        lst = sorted(by_slot.get(row["slot"], []), key=lambda x: x[0])
        for n, r in lst:
            if r.get("design_sha256") != design_sha:
                raise Stop(f"{row['slot']}-a{n} is bound to another design")
            if r["status"] == "STOPPED":
                raise Stop(f"{row['slot']}-a{n} STOPPED: {r.get('stop_reasons')}")
        accepted = [n for n, r in lst if r["status"] == "ACCEPTED"]
        if len(accepted) > 1:
            raise Stop(f"{row['slot']} has more than one accepted attempt")
        if accepted:
            continue
        measured = sum(1 for _, r in lst if r["status"] in ("ACCEPTED", "INVALID"))
        aborted = sum(1 for _, r in lst if r["status"] == "ABORTED")
        if measured >= 2:
            raise Stop(f"{row['slot']}: 2 measured attempts without an accepted run; block {row['block']} cannot complete")
        if aborted >= 3:
            raise Stop(f"{row['slot']}: 3 pre-measurement aborts")
        return "run", (row, len(lst) + 1)
    return "done", None


def accepted_records(rows, by_slot):
    """analysis2 input records from the ACCEPTED attempt of every slot."""
    recs = []
    for row in rows:
        acc = [r for _, r in by_slot[row["slot"]] if r["status"] == "ACCEPTED"]
        if len(acc) != 1:
            raise Stop(f"{row['slot']}: not exactly one accepted attempt")
        o = acc[0]["detail"]["outcome"]
        recs.append({"block": row["block"], "condition": row["condition"], "tracking": o["tracking"],
                     "rmse_m": o.get("rmse_m"), "actuator_p99_9_ms": o.get("actuator_p99_9_ms"),
                     "missed_period_rate": o.get("missed_period_rate")})
    return recs
