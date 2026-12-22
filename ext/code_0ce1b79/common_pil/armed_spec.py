"""Loading, validation, hashing and reference evaluation for the TASK-035
armed virtual-plant scenario (``armed_scenario_r1.json``, ``rq4-scenario-1``).

This module is new and opt-in: it imports the frozen S1 helpers but never
changes them. The scenario file is hash-pinned exactly like
``scenario_s1_v3.json``: ``scenario_sha256()`` is the canonical SHA-256 of the
whole JSON document and is recorded in every armed log header and manifest.
"""
import dataclasses
import hashlib
import json
import math
from pathlib import Path

from stm32_pil_harness.hil_plant_dynamics import PlantConfig

from common_pil.spec import canonical_sha256, plant_config_sha256

HERE = Path(__file__).resolve().parent
ARMED_SCENARIO_PATH = HERE / "armed_scenario_r1.json"
SPEC_VERSION = "rq4-scenario-1"
LOG_SCHEMA = "cw-armed-events-1"

# Files whose bytes define the armed pipeline. The frozen S1 files are included
# so that a change to any of them changes the recorded implementation identity.
IMPLEMENTATION_FILES = (
    "stm32_pil_harness/hil_plant_dynamics.py", "stm32_pil_harness/hil_plant_mavlink.py",
    "common_pil/session.py", "common_pil/armed_spec.py", "common_pil/armed_events.py",
    "common_pil/armed_session.py", "common_pil/armed_metrics.py",
)

SEGMENT_KINDS = ("hold", "step", "line")


class ScenarioError(ValueError):
    pass


def load_armed_scenario(path=ARMED_SCENARIO_PATH):
    with open(path, encoding="utf-8") as f:
        spec = json.load(f)
    validate_armed_scenario(spec)
    return spec


def armed_scenario_sha256(spec=None):
    return canonical_sha256(spec if spec is not None else load_armed_scenario())


def armed_implementation_sha256():
    root = HERE.parent
    return canonical_sha256({p: hashlib.sha256((root / p).read_bytes()).hexdigest()
                             for p in IMPLEMENTATION_FILES})


def plant_config_from_spec(spec):
    """PlantConfig with the scenario's documented overrides applied (frozen defaults otherwise)."""
    overrides = spec["plant"]["config_overrides"]
    known = {f.name for f in dataclasses.fields(PlantConfig)}
    unknown = set(overrides) - known
    if unknown:
        raise ScenarioError(f"unknown PlantConfig overrides: {sorted(unknown)}")
    return PlantConfig(**overrides)


def armed_plant_config_sha256(spec):
    return plant_config_sha256(plant_config_from_spec(spec))


def _finite_vec(v, n, what):
    if (not isinstance(v, list) or len(v) != n
            or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in v)):
        raise ScenarioError(f"{what} must be a list of {n} finite numbers")


def reference_segments(spec):
    """Expand the reference events to explicit segments.

    Returns a list of dicts {t0, t1, kind, p0, p1, v} where the position is
    linear from p0 (at t0) to p1 (at t1) and v is the constant velocity
    feedforward. ``hold`` and ``step`` segments have p0 == p1 == the event
    position (a step is an instantaneous jump of the setpoint).
    """
    ref = spec["reference"]
    events, end_s = ref["events"], ref["end_s"]
    segs, prev_pos = [], None
    for i, ev in enumerate(events):
        t0 = ev["t_s"]
        t1 = events[i + 1]["t_s"] if i + 1 < len(events) else end_s
        pos = ev["pos"]
        if ev["kind"] == "line":
            if prev_pos is None:
                raise ScenarioError("a line segment cannot be the first reference event")
            dist = math.dist(prev_pos, pos)
            duration = dist / ev["speed_m_s"]
            if abs((t1 - t0) - duration) > 1e-9:
                raise ScenarioError(
                    f"line event {i} lasts {t1 - t0} s but {dist:.3f} m at {ev['speed_m_s']} m/s needs {duration} s")
            vel = [(pos[k] - prev_pos[k]) / duration for k in range(3)]
            segs.append({"t0": t0, "t1": t1, "kind": "line", "p0": list(prev_pos), "p1": list(pos), "v": vel})
        else:
            segs.append({"t0": t0, "t1": t1, "kind": ev["kind"], "p0": list(pos), "p1": list(pos),
                         "v": [0.0, 0.0, 0.0]})
        prev_pos = pos
    return segs


def reference_at(spec, t_s):
    """Commanded reference at tracking time ``t_s`` (seconds after the first setpoint of the track phase).

    Returns (pos, vel, segment_index, kind). Times past the end hold the last
    position; negative times return the first waypoint.
    """
    segs = reference_segments(spec)
    if t_s <= segs[0]["t0"]:
        s = segs[0]
        return list(s["p0"]), [0.0, 0.0, 0.0], 0, s["kind"]
    for i, s in enumerate(segs):
        if t_s < s["t1"] or i == len(segs) - 1:
            if t_s >= s["t1"]:
                return list(s["p1"]), [0.0, 0.0, 0.0], i, s["kind"]
            f = (t_s - s["t0"]) / (s["t1"] - s["t0"]) if s["kind"] == "line" else 0.0
            pos = [s["p0"][k] + f * (s["p1"][k] - s["p0"][k]) for k in range(3)]
            return pos, list(s["v"]), i, s["kind"]
    raise AssertionError("unreachable")


def step_event(spec):
    """(t_step_s, from_pos, to_pos) of the step used for overshoot/settling metrics."""
    segs = reference_segments(spec)
    idx = spec["step_metrics"]["step_event_index"]
    if spec["reference"]["events"][idx]["kind"] != "step":
        raise ScenarioError("step_metrics.step_event_index does not point at a step event")
    return segs[idx]["t0"], list(segs[idx - 1]["p1"]), list(segs[idx]["p1"])


def decode_custom_mode(custom_mode):
    """(main_mode, sub_mode) from HEARTBEAT.custom_mode (px4_custom_mode.h)."""
    return (int(custom_mode) >> 16) & 0xFF, (int(custom_mode) >> 24) & 0xFF


def validate_armed_scenario(spec):
    """Raise ScenarioError on any structural problem. Deliberately strict: the file is the frozen contract."""
    if spec.get("spec_version") != SPEC_VERSION:
        raise ScenarioError(f"spec_version must be {SPEC_VERSION!r}")
    sc = spec["scenario"]
    if sc.get("armed") is not True or sc.get("virtual_actuators_only") is not True or sc.get("free_flight") is not False:
        raise ScenarioError("scenario must be armed, virtual-actuators-only and not free flight")
    for k in ("hil_sensor_hz", "hil_gps_hz", "heartbeat_hz", "setpoint_hz", "rx_poll_period_s", "control_period_s"):
        if not isinstance(sc[k], (int, float)) or not math.isfinite(sc[k]) or sc[k] <= 0:
            raise ScenarioError(f"scenario.{k} must be positive")
    b = spec["bounds"]
    if not (0 < b["armed_max_s"] <= 120 and b["armed_max_s"] < b["run_max_s"]
            and b["settle_max_s"] + b["armed_max_s"] <= b["run_max_s"] + 1e-9):
        raise ScenarioError("bounds: need 0 < armed_max_s <= 120 and settle_max_s + armed_max_s <= run_max_s")
    ref = spec["reference"]
    events = ref["events"]
    if not events or events[0]["kind"] != "hold" or events[0]["t_s"] != 0:
        raise ScenarioError("reference must start with a hold event at t_s == 0")
    times = [e["t_s"] for e in events]
    if any(b_ <= a for a, b_ in zip(times, times[1:])) or ref["end_s"] <= times[-1]:
        raise ScenarioError("reference event times must strictly increase and end_s must follow the last event")
    for e in events:
        if e["kind"] not in SEGMENT_KINDS:
            raise ScenarioError(f"unknown reference kind {e['kind']!r}")
        _finite_vec(e["pos"], 3, "reference pos")
        if e["kind"] == "line" and not (e["speed_m_s"] > 0 and math.isfinite(e["speed_m_s"])):
            raise ScenarioError("line speed must be positive")
    reference_segments(spec)  # checks line durations
    step_event(spec)
    if ref["end_s"] + b["phase_timeouts_s"]["land"] > b["armed_max_s"]:
        raise ScenarioError("tracking plus landing bound exceeds armed_max_s")
    ids = [c["id"] for c in spec["abort"]["conditions"]]
    if len(ids) != len(set(ids)):
        raise ScenarioError("duplicate abort condition id")
    for c in spec["abort"]["conditions"]:
        if c["severity"] not in ("graceful", "critical"):
            raise ScenarioError(f"abort condition {c['id']}: bad severity")
        if c["metric"] != "event" and not c["max"] > 0:
            raise ScenarioError(f"abort condition {c['id']}: max must be positive")
    required = {"attitude_tilt", "body_rate", "speed", "altitude_high", "horizontal_radius", "tracking_error",
                "estimator_unhealthy", "heartbeat_lost", "failsafe_active", "unexpected_nav_state",
                "armed_deadline", "run_deadline", "operator_abort", "command_rejected", "command_ack_timeout"}
    if required - set(ids):
        raise ScenarioError(f"missing mandatory abort conditions: {sorted(required - set(ids))}")
    cmds = {c["name"]: c for c in spec["commands"]["sequence"]}
    if {"takeoff", "arm", "offboard", "land", "disarm", "force_disarm"} - set(cmds):
        raise ScenarioError("command sequence incomplete")
    if cmds["arm"]["params"][1] != 0 or cmds["takeoff"]["command"] != 22 or cmds["arm"]["command"] != 400:
        raise ScenarioError("arm must be the checked path (param2 == 0)")
    if spec["commands"]["source_system"] == spec["commands"]["target_system"] and \
            spec["commands"]["source_component"] == spec["commands"]["target_component"]:
        raise ScenarioError("command source id must differ from the vehicle's own id (mavlink_receiver.cpp:727)")
    plant_config_from_spec(spec)
    return True
