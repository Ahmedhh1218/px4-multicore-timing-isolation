"""TASK-043 plans 41.72-41.73 (amendments mb-11i-a2 and mb-11i-a3): the retryable pre-READY PX4 failure rule of design
mb-11i, kept in separate hash-pinned files so the design hash binding the accepted runs is unchanged. a3 is the current
rule (it supersedes a2: two errors, a MemGuard-not-touched check, 3 per stage, a free-space precondition); a record made
under a2 stays valid under a2's own pinned file. Shared by the runner (classification) and slots (the analysis side:
every aborted mb-11i attempt must be bound to a valid record, else the stage is refused)."""
import hashlib
import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
RULES = {"mb-11i-a2": (REPO / "common_pil/membw/mb_matrix_imx_v11_a2.json",
                       "2ae8db24e88862efe5d67681d588e885a6876e258b2762514491f2578dae6d7b"),
         "mb-11i-a3": (REPO / "common_pil/membw/mb_matrix_imx_v11_a3.json",
                       "8591d0d0c20da1aa590b03bf1e3742d1186f40741974c44d363414f160105fc4")}
CURRENT = "mb-11i-a3"
A2_PATH, A2_SHA256 = RULES["mb-11i-a2"]  # kept for the a2 records and tests
DESIGN = "mb-11i"
GAP_S = 600  # the >= 10 min gap before the slot's retry (enforced by the runner)
# review r2: the owned processes teardown_check.py counts on the board; an inventory must report every one of them
EXPECTED_PROCESSES = {"px4", "mb1", "cr1", "memreg", "ffmpeg", "pmuprobe", "task043_rtwd", "mb1b", "mgcount",
                      "img_workload", "mg_telemetry", "sig_latency", "owned_python3"}


def _sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_rule(design_sha256, name=CURRENT):
    """Amendment `name` (default: the current one), or None if its file is missing, altered, or for another design hash."""
    if name not in RULES:
        return None
    path, pin = RULES[name]
    try:
        raw = path.read_bytes()
        rule = json.loads(raw)
    except (OSError, ValueError):
        return None
    if hashlib.sha256(raw).hexdigest() != pin or not isinstance(rule, dict) or rule.get("amendment") != name \
            or rule.get("applies_to_design_sha256") != design_sha256:
        return None
    return rule


def _design_sha():
    from common_pil.membw import registry
    return registry.matrix_sha256(DESIGN)


def errors_of(rule):
    """The retryable target errors of a rule (a2 names one, `error`; a3 a list, `errors`)."""
    return list(rule["errors"]) if "errors" in rule else [rule["error"]]


def record_path(runs_dir, stage, sid, n):
    return Path(runs_dir) / f"startup_failure_{stage}_{sid}-a{n}.json"


def inventory_clean(inv):
    """A board inventory (memreg/teardown_check.py output) with no query error, every expected owned process reported
    and 0, MemGuard not loaded, no quota cgroup and throttled 0x0."""
    return (isinstance(inv, dict) and inv.get("error") is None and isinstance(inv.get("pi_processes"), dict)
            and EXPECTED_PROCESSES <= set(inv["pi_processes"])
            and all(v == 0 for v in inv["pi_processes"].values()) and inv.get("memguard_loaded") is False
            and inv.get("quota_cgroup_present") is False and inv.get("vcgencmd_get_throttled") == "0x0")


def raw_problems(run_dir, errors, memguard_check=False):
    """The failed attempt's own raw files must show the class: target ready false with one of `errors`, no persisted
    measurement, and (a3) any co-runner MemGuard record untouched (load_attempted false, loaded false)."""
    d = Path(run_dir)
    try:
        tr = [json.loads(x) for x in (d / "target_control.log").read_text().splitlines() if x.startswith("{")][-1]
        rr = json.loads((d / "run_result.json").read_text())
    except (OSError, ValueError, IndexError):
        return ["raw target or run record unreadable"]
    if not (isinstance(tr, dict) and isinstance(rr, dict)):
        return ["raw target or run record malformed"]
    if tr.get("ready") is not False or tr.get("error") not in errors:
        return [f"target record is not a retryable pre-READY failure ({tr.get('ready')!r}, {tr.get('error')!r})"]
    if rr.get("measurement_persisted_before_teardown") is not False:
        return ["the run record does not state that no measurement was persisted"]
    if memguard_check:
        co = tr.get("co_runner")
        mg = co.get("memguard") if isinstance(co, dict) else None
        if co is not None and not isinstance(co, dict):
            return ["co-runner record malformed"]
        if mg is not None and not (isinstance(mg, dict) and mg.get("load_attempted") is False and mg.get("loaded") is False):
            return ["the co-runner record does not show MemGuard untouched"]
    return []


def raw_hashes(run_dir):
    d = Path(run_dir)
    return {"target_control.log": _sha(d / "target_control.log"), "run_result.json": _sha(d / "run_result.json")}


def record_problems(rec, sid, n, run_dir_name, runs_dir=None):
    """Every reason `rec` does not classify exactly this attempt under its own amendment (a2 or a3) with a clean,
    hash-bound inventory. With runs_dir: also the attempt's raw files (class re-derived, hashes equal to the record's)."""
    if not isinstance(rec, dict):
        return ["record unreadable"]
    p = []
    name = rec.get("amendment")
    if name not in RULES or rec.get("amendment_sha256") != RULES[name][1]:
        return ["record names an unknown amendment or another amendment hash"]
    rule = load_rule(_design_sha(), name)  # review a3 r1: only the pinned, design-bound rule file
    if rule is None:
        return ["the record's amendment file is missing, altered or for another design"]
    if runs_dir is not None:
        d = Path(runs_dir) / run_dir_name
        p += raw_problems(d, errors_of(rule), memguard_check=(name != "mb-11i-a2"))
        try:
            if rec.get("raw_sha256") != raw_hashes(d):
                p.append("the attempt's raw files differ from the ones the record classified")
        except OSError:
            p.append("the attempt's raw files are missing")
    if (rec.get("slot"), rec.get("attempt"), rec.get("run_dir")) != (sid, n, run_dir_name):
        p.append("record is bound to another slot, attempt or run directory")
    if not inventory_clean(rec.get("inventory")):
        p.append("record's inventory is not clean")
    if runs_dir is not None:  # review r3: the inventory is the hash-bound file next to the attempts, unedited
        src = rec.get("inventory_source")
        f = Path(runs_dir) / str(src or "")
        try:
            ok = bool(src) and "/" not in str(src) and f.is_file() and _sha(f) == rec.get("inventory_sha256") \
                and json.loads(f.read_text()) == rec.get("inventory")
        except (OSError, ValueError):
            ok = False
        if not ok:
            p.append("the record's inventory is not its hash-bound source file")
    return p


def unbound_aborts(runs_dir, stage, aborted, max_per_slot=None, max_per_stage=None):
    """aborted: [(slot id, attempt directory name)]. Problems for every aborted attempt without a valid record bound to
    its raw files; and the current amendment's limits re-applied over the stage."""
    import re
    cur = load_rule(_design_sha())  # review a3 r1: the pinned current rule; none -> every abort is unbound
    if cur is None:
        return [f"{CURRENT} rule file is missing, altered or for another design: no abort can be validated"]
    max_per_slot = cur["max_per_slot"] if max_per_slot is None else max_per_slot
    max_per_stage = cur["max_per_stage"] if max_per_stage is None else max_per_stage
    out = []
    if len(aborted) > max_per_stage:
        out.append(f"{len(aborted)} aborted attempts in {stage} exceed {CURRENT}'s {max_per_stage} per stage")
    per = {}
    for sid, _ in aborted:
        per[sid] = per.get(sid, 0) + 1
    out += [f"{sid}: {k} aborted attempts exceed {CURRENT}'s {max_per_slot} per slot" for sid, k in per.items()
            if k > max_per_slot]
    for sid, name in aborted:
        m = re.fullmatch(re.escape(sid) + r"-a(\d+)-\d{8}T\d{6}Z", name)
        if not m:
            out.append(f"{name}: not an attempt directory of {sid}")
            continue
        f = record_path(runs_dir, stage, sid, int(m.group(1)))
        try:
            rec = json.loads(f.read_text())
        except (OSError, ValueError):
            rec = None
        probs = record_problems(rec, sid, int(m.group(1)), name, runs_dir) if rec is not None else ["no classification record"]
        out += [f"{name}: {x}" for x in probs]
    return out
