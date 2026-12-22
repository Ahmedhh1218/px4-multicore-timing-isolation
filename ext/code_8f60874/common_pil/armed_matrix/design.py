"""Declared design of the `rq4-mx-1` experiment: spec loading and pins, the seeded balanced block schedule, and the
fail-closed campaign accounting (slot budgets, STOP handling, written diagnoses).

Pure host code. Nothing here touches a target."""
import datetime
import hashlib
import itertools
import json
import random
import re
from collections import Counter
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
SPEC_PATH = HERE / "armed_matrix_v1.json"
CONDITIONS = ("C0", "BW")
STAGES = ("M0", "M1", "MX")
SLOT_RE = re.compile(r"^((?:m0|m1|mx)-b\d\d-(?:C0|BW))-a(\d+)$")
RESULT_NAME, CAMPAIGN_NAME, DIAGNOSES_NAME = "attempt_result.json", "campaign.json", "diagnoses.json"


class Stop(RuntimeError):
    """A verification or accounting inconsistency: stop, do not proceed or approximate."""


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def load_spec(path=SPEC_PATH):
    raw = Path(path).read_bytes()
    return json.loads(raw), hashlib.sha256(raw).hexdigest()


def verify_pins(spec, root=REPO, *, require_frozen=False):
    """Vendored TASK-034 files and every code pin must hash as declared. A FROZEN spec must carry code pins."""
    problems = []
    if require_frozen and spec.get("status") != "FROZEN":
        problems.append(f"spec status is {spec.get('status')!r}, not FROZEN")
    if spec.get("status") == "FROZEN" and not spec.get("code_sha256"):
        problems.append("a FROZEN spec must carry code_sha256 pins")
    if spec.get("status") == "FROZEN" and any(a.get("id") == "A2" for a in spec.get("amendments") or []):
        ev = spec.get("identity_evidence_sha256")
        if not isinstance(ev, dict) or len(ev) != 1:
            problems.append("a FROZEN A2 spec must pin exactly one identity evidence record (identity_evidence_sha256)")
        else:
            try:
                want = pi_identity(root)["cam_record"]
            except Stop as e:
                want = None
                problems.append(str(e))
            if want is not None and list(ev) != [want]:
                problems.append(f"the pinned identity evidence {list(ev)} is not the camera_trigger ELF check record "
                                f"{want!r}")
    for group in (spec["vendored_from"]["files"], spec.get("code_sha256") or {}, spec.get("identity_evidence_sha256") or {}):
        for rel, want in group.items():
            p = Path(root) / rel
            if not p.is_file() or sha256_file(p) != want:
                problems.append(f"hash mismatch or missing file: {rel}")
    if problems:
        raise Stop("; ".join(problems))


def verify_scenario(spec):
    """The armed scenario file and armed implementation must be the frozen ones this design names."""
    from common_pil import armed_spec
    sc = armed_spec.load_armed_scenario()
    if sc["status"] != spec["scenario"]["status_required"] or \
            armed_spec.armed_scenario_sha256(sc) != spec["scenario"]["spec_sha256"]:
        raise Stop("the armed scenario file is not the frozen one this design names")
    if armed_spec.armed_implementation_sha256() != spec["scenario"]["armed_implementation_sha256"]:
        raise Stop("the armed implementation differs from the one this design names")


WINDOW_RE = re.compile(r"^W-\d{4}-\d{2}-\d{2}-[A-Za-z0-9][A-Za-z0-9-]*$")


def stage_cfg(spec, stage):
    try:
        return spec["stages"][stage]
    except KeyError:
        raise Stop(f"unknown stage {stage!r}") from None


def block_orders(seed, blocks, conditions=CONDITIONS):
    """[order of block 1, ...]: every permutation of the conditions used equally often when `blocks` is a multiple of
    the number of permutations, in a seeded shuffle; a remainder (pilots) is drawn from a seeded shuffle of the
    permutations. A pure function of (seed, blocks, conditions)."""
    perms = list(itertools.permutations(conditions))
    pool = perms * (blocks // len(perms))
    rest = perms[:]
    random.Random(f"{seed}/rest").shuffle(rest)
    pool += rest[: blocks % len(perms)]
    random.Random(f"{seed}/orders/{blocks}/{','.join(conditions)}").shuffle(pool)
    return [tuple(p) for p in pool]


def schedule(spec, stage):
    cfg = stage_cfg(spec, stage)
    rows = []
    for b, order in enumerate(block_orders(cfg["seed"], cfg["fixed_blocks"], tuple(cfg["conditions"])), start=1):
        for pos, c in enumerate(order, start=1):
            rows.append({"stage": stage, "block": b, "position": pos, "condition": c,
                         "slot": f"{stage.lower()}-b{b:02d}-{c}"})
    return rows


def schedule_sha256(sched):
    return hashlib.sha256(json.dumps(sched, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


def balance_report(sched, conditions=CONDITIONS):
    by_block = {}
    for r in sched:
        by_block.setdefault(r["block"], []).append(r)
    orders = [tuple(r["condition"] for r in sorted(rows, key=lambda r: r["position"]))
              for _, rows in sorted(by_block.items())]
    pos = Counter((r["condition"], r["position"]) for r in sched)
    return {"blocks": len(orders), "order_counts": {"-".join(k): v for k, v in sorted(Counter(orders).items())},
            "position_counts": {f"{c}@{p}": pos[(c, p)] for c in conditions for p in range(1, len(conditions) + 1)},
            "first_counts": {c: sum(1 for o in orders if o[0] == c) for c in conditions}}


def verify_balance(sched, conditions=CONDITIONS):
    """Raise unless every block is a permutation and positions/orders are exactly balanced (needs blocks divisible by
    the number of orders)."""
    rep = balance_report(sched, conditions)
    n_perm = len(list(itertools.permutations(conditions)))
    for b in {r["block"] for r in sched}:
        if sorted(r["condition"] for r in sched if r["block"] == b) != sorted(conditions):
            raise Stop(f"block {b} is not a permutation of the conditions")
    if rep["blocks"] % n_perm:
        raise Stop("balance is only defined when the block count is a multiple of the number of orders")
    if len(rep["order_counts"]) != n_perm or len(set(rep["order_counts"].values())) != 1:
        raise Stop("orders are not used equally often")
    if len(set(rep["position_counts"].values())) != 1:
        raise Stop("positions are not balanced")
    return rep


def campaign_schedule(spec, stage):
    sched = schedule(spec, stage)
    if stage == "MX":
        verify_balance(sched)
    return sched


def bind_campaign(root, spec_digest, stage, sched):
    """The campaign root is bound to one spec, one stage and one schedule; a mismatch stops."""
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    want = {"spec_sha256": spec_digest, "stage": stage, "schedule_sha256": schedule_sha256(sched)}
    path = root / CAMPAIGN_NAME
    if path.is_file():
        have = json.loads(path.read_text())
        if have != want:
            raise Stop(f"campaign root is bound to {have}, not {want}")
    else:
        if any(p.is_dir() for p in root.iterdir()):
            raise Stop("campaign root has attempts but no campaign binding")
        path.write_text(json.dumps(want, indent=1, sort_keys=True) + "\n")
    return want


def _diagnosis_names(by_slot, text):
    blocking = [d.name for items in by_slot.values() for _, d, r in items
                if r.get("status") in ("STOPPED", "INVALID", "ABORTED")]
    return sorted(n for n in blocking if re.search(rf"(?<![\w-]){re.escape(n)}(?![\w-])", text))


def approval_token(diagnosis, names):
    """The token a human must type to record a diagnosis: bound to the exact text and the attempts it names, so it
    cannot be produced by the run loop and cannot be reused for another diagnosis. Printed by `diagnose`."""
    h = hashlib.sha256(Path(diagnosis).read_bytes() + b"\n" + ",".join(names).encode()).hexdigest()
    return "APPROVE-" + h[:12]


def p6_token(pilot_report_path):
    """Ahmed's P6 confirmation (the hardware safety gates) for one exact pilot report: typed by a human, not computed."""
    return "P6-" + sha256_file(pilot_report_path)[:12]


def _outside_root(root, diagnosis):
    if root is not None and Path(root).resolve() in Path(diagnosis).resolve().parents:
        raise Stop("the diagnosis file must live outside the campaign root (a file inside an attempt directory would "
                   "change its hashes)")


def diagnosis_preview(by_slot, diagnosis, root=None):
    _outside_root(root, diagnosis)
    names = _diagnosis_names(by_slot, Path(diagnosis).read_text())
    if not names:
        raise Stop("the diagnosis names no STOPPED or INVALID attempt directory")
    return names, approval_token(diagnosis, names)


def record_diagnosis(root, by_slot, diagnosis, approval):
    """A written diagnosis clears exactly the STOPPED/INVALID attempts it names (never a relabel), and only with the
    human-typed approval token. A cleared STOPPED slot is closed permanently (see `next_action`)."""
    names, token = diagnosis_preview(by_slot, diagnosis, root)
    if approval != token:
        raise Stop("the approval token does not match this diagnosis and the attempts it names")
    path = Path(root) / DIAGNOSES_NAME
    records = json.loads(path.read_text()) if path.is_file() else []
    records.append({"attempts": names, "diagnosis": str(Path(diagnosis).resolve()),
                    "diagnosis_sha256": sha256_file(diagnosis), "approval": approval,
                    "recorded_utc": datetime.datetime.now(datetime.timezone.utc).isoformat()})
    path.write_text(json.dumps(records, indent=1) + "\n")
    return names


def cleared_attempts(root):
    path = Path(root) / DIAGNOSES_NAME
    if not path.is_file():
        return set()
    out = set()
    for rec in json.loads(path.read_text()):
        try:
            same = sha256_file(rec["diagnosis"]) == rec["diagnosis_sha256"]
        except OSError:
            same = False
        if not same:
            raise Stop(f"diagnosis {rec['diagnosis']} is missing or changed after it was recorded")
        out |= set(rec["attempts"])
    return out


def read_attempts(root, sched, spec_digest):
    """Fail-closed view of every attempt directory: one entry per scheduled slot, no stray directory, one spec, at most
    one ACCEPTED attempt per slot."""
    root = Path(root)
    slots = {s["slot"] for s in sched}
    by_slot = {s: [] for s in slots}
    for d in sorted(p for p in root.iterdir() if p.is_dir()) if root.is_dir() else []:
        m = SLOT_RE.match(d.name)
        if not m or m.group(1) not in slots:
            raise Stop(f"attempt directory {d.name} matches no scheduled slot")
        try:
            res = json.loads((d / RESULT_NAME).read_text())
        except (OSError, ValueError) as e:
            raise Stop(f"attempt {d.name} has no readable {RESULT_NAME} ({e}); if the orchestrator died mid-attempt, "
                       f"run `stage recover` to classify it from its files")
        if res.get("spec_sha256") != spec_digest:
            raise Stop(f"attempt {d.name} was made under another spec")
        by_slot[m.group(1)].append((int(m.group(2)), d, res))
    for s, items in by_slot.items():
        items.sort(key=lambda x: x[0])
        if [n for n, _, _ in items] != list(range(1, len(items) + 1)):
            raise Stop(f"slot {s} attempt numbers are not 1..n")
        if sum(1 for _, _, r in items if r.get("status") == "ACCEPTED") > 1:
            raise Stop(f"slot {s} has more than one ACCEPTED attempt")
    return by_slot


def _measured(r):
    return r.get("status") in ("ACCEPTED", "INVALID") or (r.get("status") == "STOPPED" and r.get("measured"))


def next_action(spec, sched, by_slot, cleared=frozenset()):
    """(slot row, attempt number) to run next, or None when every slot is closed. Raises Stop per the stop rules."""
    att = spec["attempts"]
    history = sorted(((r.get("created_unix", 0), d.name, r) for items in by_slot.values() for _, d, r in items),
                     key=lambda x: x[0])
    if any(r.get("status") not in ("ACCEPTED", "INVALID", "ABORTED", "STOPPED") for _, _, r in history):
        raise Stop("an attempt has no terminal status (interrupted); diagnose before resuming")
    uncleared = [n for _, n, r in history if r.get("status") == "STOPPED" and n not in cleared]
    if uncleared:
        raise Stop(f"STOPPED attempt(s) {uncleared} need a recorded written diagnosis naming them")
    for s in sched:
        items = by_slot[s["slot"]]
        if any(r.get("status") == "ACCEPTED" for _, _, r in items):
            continue
        if any(r.get("status") == "STOPPED" for _, _, r in items):
            continue  # a STOPPED slot is closed permanently once diagnosed: its block stays incomplete, never re-run
        measured = [(d.name, r) for _, d, r in items if _measured(r)]
        if len(measured) >= att["max_measured_per_slot"]:
            unc = [n for n, r in measured if r.get("status") == "INVALID" and n not in cleared]
            if unc:
                raise Stop(f"slot {s['slot']} is exhausted by INVALID attempts {unc}: diagnose before continuing")
            continue  # exhausted and diagnosed: its block stays permanently incomplete
        aborted = [d.name for _, d, r in items if r.get("status") == "ABORTED"]
        if len(aborted) >= att["max_preflight_aborts_per_slot"]:
            if any(n not in cleared for n in aborted):
                raise Stop(f"slot {s['slot']} has used its {att['max_preflight_aborts_per_slot']} pre-measurement "
                           f"aborts: diagnose before continuing")
            continue  # exhausted and diagnosed: its block stays permanently incomplete
        return s, (max((n for n, _, _ in items), default=0) + 1)
    return None


# ------------------------------------------------------------------------------------------------------ freezing
PINNED_CODE = (
    "common_pil/armed_matrix/__init__.py", "common_pil/armed_matrix/design.py", "common_pil/armed_matrix/evidence.py",
    "common_pil/armed_matrix/analysis.py", "common_pil/armed_matrix/stage.py", "common_pil/armed_matrix/pi_session.py",
    "common_pil/armed_scenario_r1.json", "common_pil/armed_live.py", "common_pil/armed_pi_stage.py",
    "common_pil/pi_armed_runtime.py", "common_pil/armed_stage0.py", "common_pil/armed_preflight.py",
    "common_pil/armed_metrics.py", "common_pil/armed_manifest.py", "common_pil/armed_events.py",
    "common_pil/armed_session.py", "common_pil/armed_spec.py", "common_pil/armed_replay.py", "common_pil/pi_runtime.py",
    "common_pil/pi_build_profiles.json", "common_pil/__init__.py", "common_pil/transport.py", "common_pil/spec.py",
    "common_pil/telemetry.py", "common_pil/events.py", "common_pil/metrics.py", "common_pil/manifest_rules.py",
    "stm32_pil_harness/mavlink_profile.py", "common_pil/experiment.py", "common_pil/co_runner/__init__.py",
    "common_pil/co_runner/metrics.py", "common_pil/co_runner/reference.py",
    # amendment A2: the W1H build recipe and its proof tools are part of what the campaign runs on
    "common_pil/px4_patches/0012-posix-hrt-recursive-lock-across-callout.patch", "common_pil/pi_build_w1h.py",
    "common_pil/pi_prepare.py", "common_pil/pi_arm64_hitl.px4board", "common_pil/pi_elf_check.py",
    "stm32_qspi_board_port/weact/mini-h750/patches/0008-task027-battery-status-throttle.patch",
    "stm32_qspi_board_port/weact/mini-h750/patches/0010-task027-ekf2-selector-single-instance-fastpath.patch",
    "stm32_qspi_board_port/weact/mini-h750/patches/0011-vehicle-imu-first-sample-bootstrap.patch")


def assert_clean_tree(root=REPO):
    import subprocess
    dirty = subprocess.run(["git", "status", "--porcelain", "--", "common_pil", "stm32_pil_harness", "docs"], cwd=root,
                           capture_output=True, text=True, check=True).stdout.strip()
    if dirty:
        raise Stop("uncommitted changes; commit before freezing:\n" + dirty)


PLACEHOLDER_RES = (re.compile(r"(?i)fill[-_ ]?at[-_ ]?freeze"), re.compile(r"YYYY-MM-DD"), re.compile(r"\bTBD\b"),
                   re.compile(r"(?i)\bto-?do\b"))
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")
A2_DRAFT = "common_pil/armed_matrix/amendment_A2_DRAFT.json"
PROFILES = "common_pil/pi_build_profiles.json"


def _strings(obj):
    if isinstance(obj, dict):
        for v in obj.values():
            yield from _strings(v)
    elif isinstance(obj, (list, tuple)):
        for v in obj:
            yield from _strings(v)
    elif isinstance(obj, str):
        yield obj


def _real_sha(value):
    """A 64-hex SHA-256 that is not a placeholder (all one digit, e.g. the all-zero fail-closed value)."""
    return isinstance(value, str) and bool(SHA256_RE.match(value)) and len(set(value)) > 1


def pi_identity(root=REPO):
    """The Pi identity pins exactly as the campaign code of the checkout at `root` sees them, read in a FRESH
    interpreter (never from modules already imported into this process)."""
    import subprocess
    import sys
    code = ("import json, sys; sys.path.insert(0, '.'); from common_pil import armed_preflight as a; "
            "c = a.INERT_ALLOWANCES['camera_trigger']; print(json.dumps({'profile': a.PI_PROFILE, "
            "'binary': a.PI_BINARY_SHA256, 'registry': a.pi_profile()['binary_sha256'], 'cam_sha': c['binary_sha256'], "
            "'cam_record': c['binary_check_record'], 'cam_const': a.PI_CAMERA_TRIGGER_INERT_ELF_SHA256, "
            "'cam_check_const': a.PI_CAMERA_TRIGGER_INERT_ELF_CHECK}))")
    out = subprocess.run([sys.executable, "-c", code], cwd=root, capture_output=True, text=True, timeout=120)
    if out.returncode != 0:
        raise Stop(f"cannot read the Pi identity of {root}: {out.stderr.strip()[-300:]}")
    return json.loads(out.stdout.strip().splitlines()[-1])


def _record_path_problems(rel, root):
    """A committed, unmodified, repo-relative, symlink-free file inside `root`."""
    import os
    import subprocess
    if not isinstance(rel, str) or not rel or os.path.isabs(rel) or os.path.normpath(rel) != rel \
            or rel.split("/")[0] == ".." or "\\" in rel:
        return [f"the ELF check record path {rel!r} is not a normalized repo-relative path"]
    cur = Path(root)
    for part in rel.split("/"):
        cur = cur / part
        if cur.is_symlink():
            return [f"the ELF check record path {rel!r} goes through a symlink"]
    if not cur.is_file():
        return [f"the ELF check record {rel!r} does not exist"]
    git = ["git", "-C", str(root)]
    if subprocess.run([*git, "ls-files", "--error-unmatch", "--", rel], capture_output=True).returncode != 0:
        return [f"the ELF check record {rel!r} is not committed"]
    if subprocess.run([*git, "diff", "--quiet", "HEAD", "--", rel], capture_output=True).returncode != 0:
        return [f"the ELF check record {rel!r} differs from its committed version"]
    return []


def freeze_problems(spec, root=REPO, today=None):
    """See `_freeze_problems`; the Pi identity is always read afresh from the checkout (no override)."""
    try:
        ident = pi_identity(root)
    except Stop as e:
        return [str(e)]
    return _freeze_problems(spec, root, ident, today)


def _freeze_problems(spec, root, ident, today=None):
    """Every reason the spec and the Pi identity pins are not ready to freeze (amendment A2, ladder L4). A freeze with
    a placeholder anywhere would pin code that still refuses (or, worse, accepts) the wrong binary.

    - no placeholder text (FILL-AT-FREEZE in any spelling, YYYY-MM-DD, TBD, TODO) anywhere in the spec;
    - amendment ids unique, each with a real ISO date not in the future; exactly one A2, identical to the applied
      draft record (`A2_DRAFT`), naming a real binary;
    - the Pi identity of the checkout at `root`, read in a fresh interpreter (`pi_identity`): profile W1H, and the
      registry file, `PI_BINARY_SHA256`, the camera_trigger allowance and its constant all that same binary;
    - the allowance's ELF check record: a committed, unmodified, symlink-free repo-relative file that is a passed
      read-only check of that binary (HRT fix present, old code absent, base CameraInterface only)."""
    problems = []
    for s in _strings(spec):
        if any(r.search(s) for r in PLACEHOLDER_RES):
            problems.append(f"placeholder text left in the spec: {s[:80]!r}")
    today = today or datetime.date.today()   # the lab's local date (amendment dates are written in it)
    amendments = spec.get("amendments") or []
    ids = [a.get("id") for a in amendments]
    if len(ids) != len(set(ids)) or not all(ids):
        problems.append(f"amendment ids are missing or not unique: {ids}")
    for a in amendments:
        try:
            if datetime.date.fromisoformat(str(a.get("date"))) > today:
                problems.append(f"amendment {a.get('id')!r} is dated in the future")
        except ValueError:
            problems.append(f"amendment {a.get('id')!r} has no real date: {a.get('date')!r}")
    a2 = [a for a in amendments if a.get("id") == "A2"]
    try:
        draft = json.loads((Path(root) / A2_DRAFT).read_text())["record"]
    except (OSError, ValueError, KeyError):
        draft = None
    if len(a2) != 1:
        problems.append(f"the spec must carry exactly one amendment A2, not {len(a2)}")
    elif draft is None or a2[0] != draft:
        problems.append("amendment A2 in the spec is not the applied draft record")
    a2_bin = ((a2[0].get("code_change") or {}) if len(a2) == 1 and isinstance(a2[0].get("code_change"), dict)
              else {}).get("binary_sha256")
    try:
        reg_file = json.loads((Path(root) / PROFILES).read_text())["profiles"][ident.get("profile")]["binary_sha256"]
    except (OSError, ValueError, KeyError, TypeError):
        reg_file = None
    if ident.get("profile") != "W1H":
        problems.append(f"the armed stages' Pi profile is {ident.get('profile')!r}, not W1H")
    values = {"registry file": reg_file, "registry (runtime)": ident.get("registry"),
              "PI_BINARY_SHA256": ident.get("binary"), "camera_trigger allowance": ident.get("cam_sha"),
              "PI_CAMERA_TRIGGER_INERT_ELF_SHA256": ident.get("cam_const"), "amendment A2 binary": a2_bin}
    bad = {k: v for k, v in values.items() if not _real_sha(v)}
    if bad:
        problems.append(f"placeholder or malformed Pi identity pins: {sorted(bad)}")
    if len({v for v in values.values()}) != 1:
        problems.append(f"the Pi identity pins disagree: {values}")
    rel = ident.get("cam_record")
    if rel != ident.get("cam_check_const"):
        problems.append("the allowance's record differs from PI_CAMERA_TRIGGER_INERT_ELF_CHECK")
    path_problems = _record_path_problems(rel, root)
    problems += path_problems
    if not path_problems:
        rec = json.loads((Path(root) / rel).read_text())
        if rec.get("kind") != "task035_pi_elf_readonly_check" or rec.get("passed") is not True \
                or rec.get("binary_sha256") != reg_file or not rec.get("hrt_fix_marker_present") \
                or not rec.get("hrt_old_marker_absent") or rec.get("camera_interface_classes") != ["CameraInterface"]:
            problems.append("the ELF check record is not a passed read-only check of the registry ELF")
    return problems


def freeze(path=SPEC_PATH, root=REPO, *, check_clean=True):
    """Pin the code the campaign runs on (its SHA-256 goes into the spec) and mark the spec FROZEN. Run once, after the
    independent review and with a clean committed tree; any later code edit makes `verify_pins` fail until a dated
    amendment re-freezes. Refused (nothing written) while any `freeze_problems` remains. The ELF check record the
    camera_trigger allowance rests on is pinned too (`identity_evidence_sha256`)."""
    if check_clean:
        assert_clean_tree(root)
    spec = json.loads(Path(path).read_text())
    ident = pi_identity(root)          # read ONCE: the identity validated is the identity pinned
    problems = _freeze_problems(spec, root, ident)
    if problems:
        raise Stop("not ready to freeze: " + "; ".join(problems))
    spec["code_sha256"] = {rel: sha256_file(Path(root) / rel) for rel in PINNED_CODE}
    spec["identity_evidence_sha256"] = {ident["cam_record"]: sha256_file(Path(root) / ident["cam_record"])}
    spec["status"] = "FROZEN"
    Path(path).write_text(json.dumps(spec, indent=2) + "\n")
    return spec


if __name__ == "__main__":
    import sys
    if sys.argv[1:] == ["--freeze"]:
        print(json.dumps({k: v for k, v in freeze().items() if k in ("status", "code_sha256")}, indent=1))
    else:
        raise SystemExit("usage: python3 -m common_pil.armed_matrix.design --freeze")
