"""Versioned design registries for TASK-034 (matrix and placement files).

v1 (`mb-1`) is the design under which pilot v1 was run; its files are frozen and are never rewritten, so v1 manifests stay
independently verifiable: a manifest names its `matrix_id`, and every rule that validates it reads that version's files.
v2 (`mb-2`) is the amended design (new positive control PC2, block-aware analysis, fixed 15-block matrix). Its first pilot
slot was rejected by the frozen MAVLink sequence-anomaly gate, and the v2 files stay frozen with that record.
v3 (`mb-3`) adds only the sequence-integrity validity contract (cw-1.5.0) and fresh stages; it shares v2's placements.
v4 (`mb-4`) retains that contract and the C0/CPU/BW comparison, replacing the pilot-only PC2 with a directly verified
owned-process timing positive control PC3; previous pilots remain frozen.
A manifest is
also bound to the exact bytes of its version's files through recorded hashes, so a later edit of a registry cannot
silently re-legitimise or invalidate evidence.
"""
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
CURRENT = "mb-4"
VERSIONS = {
    "mb-1": {"matrix": "mb_matrix.json", "placements": "mb_placements.json"},
    "mb-2": {"matrix": "mb_matrix_v2.json", "placements": "mb_placements_v2.json"},
    "mb-3": {"matrix": "mb_matrix_v3.json", "placements": "mb_placements_v2.json"},
    "mb-4": {"matrix": "mb_matrix_v4.json", "placements": "mb_placements_v2.json"},
    "mb-5": {"matrix": "mb_matrix_v5.json", "placements": "mb_placements_v2.json"},  # TASK-041, Experiment 3
    "mb-6": {"matrix": "mb_matrix_v6.json", "placements": "mb_placements_v2.json"},  # TASK-041, Experiment 3b
    "mb-7": {"matrix": "mb_matrix_v7.json", "placements": "mb_placements_v2.json"},  # Experiment 3b, amendment 1
    "mb-8": {"matrix": "mb_matrix_v8.json", "placements": "mb_placements_v2.json"},  # TASK-041, Experiment 3c
    "mb-9": {"matrix": "mb_matrix_v9.json", "placements": "mb_placements_v2.json"},  # TASK-043, Experiment 5
    "mb-9b": {"matrix": "mb_matrix_v9b.json", "placements": "mb_placements_v2.json"},  # Exp 5 after P7b re-bracketing (plan 44)
    "mb-10": {"matrix": "mb_matrix_v10.json", "placements": "mb_placements_v2.json"},  # TASK-043, Experiment 7
    "mb-11": {"matrix": "mb_matrix_v11.json", "placements": "mb_placements_v2.json"},  # TASK-043, Experiment 10 (draft)
    # TASK-043 cross-platform replication on the NXP i.MX 8M Plus (design rx-imx-1, plan section 41): the Pi designs with
    # board-calibrated parameters, bound to their target by the matrix file's "target" field. DRAFT until frozen.
    "mb-8i": {"matrix": "mb_matrix_imx_v8.json", "placements": "mb_placements_v2.json"},
    "mb-10i": {"matrix": "mb_matrix_imx_v10.json", "placements": "mb_placements_v2.json"},
    "mb-11i": {"matrix": "mb_matrix_imx_v11.json", "placements": "mb_placements_v2.json"},  # Exp 10 on the board (41.50)
}
# TASK-041 Experiment 3b designs (CPU quota vs bandwidth cap); mb-7 = mb-6 + BWQH pilot re-calibration + host-timing gate.
# mb-9 (TASK-043 Experiment 5) reuses mb-8's quota, regulator and frontier machinery with the burst co-runner mb1b.
QUOTA_DESIGNS = ("mb-6", "mb-7", "mb-8", "mb-9", "mb-9b", "mb-8i")
# TASK-043 Experiment 5: designs whose co-runner conditions (mode "burst") run mb1b (common_pil/membw/burst_metrics.py).
BURST_DESIGNS = ("mb-9", "mb-9b", "mb-11")
# TASK-043 Experiment 10: designs with MemGuard conditions (memguard_budget) and the per-run L2-refill observer.
MEMGUARD_DESIGNS = ("mb-11", "mb-11i")
# Designs whose runs carry, and are gated on, the host plant's own sensor-send timing (platform.host_timing).
HOST_TIMING_DESIGNS = ("mb-7", "mb-8", "mb-9", "mb-9b", "mb-10", "mb-11", "mb-8i", "mb-10i", "mb-11i")
# TASK-043 Experiment 7: designs with a PX4 scheduling arm (other / rt), the safety watchdog and the network-validity gates.
RT_DESIGNS = ("mb-10", "mb-10i")
# Plan 41.64: non-RT designs whose every run records pi_rt.env_snapshot before/after and is gated on the design's env_frozen.
ENV_IDENTITY_DESIGNS = ("mb-11i",)
# The manifest contract each design version's runs are validated under (mb-1 and mb-2 keep the frozen cw-1.4.0 anomaly gate).
CONTRACTS = {"mb-1": "cw-1.4.0", "mb-2": "cw-1.4.0", "mb-3": "cw-1.5.0", "mb-4": "cw-1.5.0", "mb-5": "cw-1.5.0", "mb-6": "cw-1.5.0", "mb-7": "cw-1.5.0", "mb-8": "cw-1.5.0", "mb-9": "cw-1.5.0", "mb-9b": "cw-1.5.0", "mb-10": "cw-1.5.0", "mb-11": "cw-1.5.0",
             "mb-8i": "cw-1.5.0", "mb-10i": "cw-1.5.0", "mb-11i": "cw-1.5.0"}
# mb-1 predates structured condition definitions in its matrix file; its table is frozen here.
LEGACY_V1_CONDITIONS = {
    "C0": (None, 0, "alone_iso"), "CPU": ("cpu", 2, "iso"), "BW": ("bw", 2, "iso"),
    "CPU1": ("cpu", 1, "iso"), "BW1": ("bw", 1, "iso"), "PC": ("cpu", 3, "shared"),
}


class UnknownDesign(KeyError):
    pass


def _files(matrix_id):
    try:
        return VERSIONS[matrix_id]
    except KeyError:
        raise UnknownDesign(f"unknown design version {matrix_id!r}") from None


def _path(matrix_id, kind):
    return HERE / _files(matrix_id)[kind]


def matrix(matrix_id=CURRENT):
    return json.loads(_path(matrix_id, "matrix").read_text(encoding="utf-8"))


def matrix_sha256(matrix_id=CURRENT):
    return hashlib.sha256(_path(matrix_id, "matrix").read_bytes()).hexdigest()


def placements(matrix_id=CURRENT):
    return json.loads(_path(matrix_id, "placements").read_text(encoding="utf-8"))["placements"]


def placements_sha256(matrix_id=CURRENT):
    return hashlib.sha256(_path(matrix_id, "placements").read_bytes()).hexdigest()


def placements_filename(matrix_id=CURRENT):
    return _files(matrix_id)["placements"]


def condition_table(matrix_id=CURRENT):
    """{condition: (co-runner mode or None, threads, placement id)} for a design version."""
    if matrix_id == "mb-1":
        return dict(LEGACY_V1_CONDITIONS)
    conds = matrix(matrix_id)["conditions"]
    return {c: (d["mode"], d["threads"], d["placement"]) for c, d in conds.items()}


def regulator_budget(matrix_id, condition):
    """memreg budget of a regulated condition (design mb-5), or None for every unregulated condition and older design."""
    if matrix_id == "mb-1":
        return None
    return matrix(matrix_id)["conditions"][condition].get("regulator_budget")


def memguard_budget(matrix_id, condition):
    """MemGuard budget (raw L2D refills per 1 ms on CPUs 2-3) of a MemGuard condition (design mb-11), else None."""
    if matrix_id not in MEMGUARD_DESIGNS:
        return None
    return matrix(matrix_id)["conditions"][condition].get("memguard_budget")


def cpu_quota(matrix_id, condition):
    """{"quota_us", "period_us"} of a CPU-quota condition (design mb-6), or None for every other condition and design."""
    if matrix_id == "mb-1":
        return None
    return matrix(matrix_id)["conditions"][condition].get("cpu_quota")


def px4_sched(matrix_id, condition):
    """'other' or 'rt' for an mb-10 condition; None for every condition of every earlier design."""
    if matrix_id not in RT_DESIGNS:
        return None
    return matrix(matrix_id)["conditions"][condition]["px4_sched"]


def contract_for(matrix_id):
    _files(matrix_id)
    return CONTRACTS[matrix_id]


def stage_names(matrix_id=CURRENT, role=None):
    """Stage names of a design version, optionally only those with a role (`pilot` / `primary`)."""
    stages = matrix(matrix_id)["stages"]
    return tuple(n for n, st in stages.items() if role is None or st["role"] == role)


def stage_by_role(matrix_id, role):
    """The single stage of a design version with this role (v1 has only `pilot`, v2/v3 have `pilot` and `primary`)."""
    names = stage_names(matrix_id, role)
    if len(names) != 1:
        raise UnknownDesign(f"design {matrix_id} has {len(names)} stages with role {role!r}, expected exactly one")
    return names[0]


def all_conditions():
    out = []
    for mid in VERSIONS:
        for c in condition_table(mid):
            if c not in out:
                out.append(c)
    return tuple(out)


def target(matrix_id=CURRENT):
    """The platform a design runs on (TASK-043): its matrix file's "target" field; every design before the i.MX
    replication is a Raspberry Pi 4 design (pi4)."""
    return matrix(matrix_id).get("target", "pi4")
