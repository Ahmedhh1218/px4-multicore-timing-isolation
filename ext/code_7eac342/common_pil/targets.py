"""TASK-043 target registry (i.MX 8M Plus port, port plan steps 2-3).

The campaign was written for one target, the Raspberry Pi 4, with its address and pins as literals. This module names
the target once. Host side: ``TASK043_TARGET`` selects the entry (default ``pi4``, whose values are exactly the former
literals, so selecting nothing changes nothing). Target side (code run over SSH, where the variable is not passed):
``platform_id()`` reads the device tree's compatible string. Stdlib only: it is staged onto targets.
"""
import json
import os
from pathlib import Path

REGISTRY_PATH = Path(__file__).with_name("targets.json")
ENV = "TASK043_TARGET"
DT_COMPATIBLE = Path("/proc/device-tree/compatible")


def _registry(path=REGISTRY_PATH):
    reg = json.loads(Path(path).read_text())
    if reg.get("targets_version") != "task043-targets-1":
        raise ValueError("unsupported target registry")
    return reg


def names(path=REGISTRY_PATH):
    return sorted(_registry(path)["targets"])


def load(name=None, path=REGISTRY_PATH):
    """The entry for ``name``, else $TASK043_TARGET, else the registry default (pi4). Unknown names fail closed."""
    reg = _registry(path)
    name = name or os.environ.get(ENV) or reg["default"]
    try:
        entry = dict(reg["targets"][name])
    except KeyError:
        raise ValueError(f"unknown target {name!r} (known: {sorted(reg['targets'])})") from None
    entry["name"] = name
    return entry


def detect(compatible_path=DT_COMPATIBLE, path=REGISTRY_PATH):
    """Target name from the running device tree; None only where there is no device tree (the host). A device tree that
    matches no registered target, or more than one, is an error (never a silent fall-back to the Pi)."""
    try:
        compat = Path(compatible_path).read_bytes().split(b"\0")
    except FileNotFoundError:  # no device tree at all: the host (WSL); any other read error is not "host"
        return None
    compat = {c.decode(errors="replace") for c in compat if c}
    if not compat:
        raise ValueError(f"{compatible_path} exists but is empty")
    hits = [n for n, t in _registry(path)["targets"].items() if compat & set(t["device_tree_compatible"])]
    if len(hits) != 1:
        raise ValueError(f"device tree {sorted(compat)} matches {hits or 'no'} registered target")
    return hits[0]


def platform_id(compatible_path=DT_COMPATIBLE, path=REGISTRY_PATH):
    """The target this code runs for: $TASK043_TARGET if set, else the device tree, else the default (pi4).
    If both are present they must agree (a host-selected target never runs on the wrong board)."""
    env = os.environ.get(ENV)
    if env and env not in _registry(path)["targets"]:
        raise ValueError(f"{ENV}={env!r} is not a registered target")
    dt = detect(compatible_path, path)
    if env and dt and env != dt:
        raise ValueError(f"{ENV}={env} but this board is {dt}")
    return env or dt or _registry(path)["default"]


def profile_name(base, target=None):
    """Build-profile name for this target: the Pi keeps 'W1'/'W1H'; the i.MX uses 'W1-imx8mp'/'W1H-imx8mp'."""
    t = load(target) if target else load(platform_id())
    return base + t["profile_suffix"]


def source(rel, target=None):
    """Repository path of ``rel`` for the target (plan 41.11): the board's source_overrides map the Pi-frozen regulator
    and PMU-probe sources and the regulator spec to the board's variants; every other path, and every path on the Pi,
    is ``rel`` itself. A target is staged under the original file name, so target-side code is unchanged."""
    entry = load(target) if target else CURRENT
    return entry.get("source_overrides", {}).get(rel, rel)


CURRENT = load(platform_id())
