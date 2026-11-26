"""Raw event log for armed virtual-plant runs ("cw-armed-events-1").

JSON Lines, header first. Every ``t_monotonic`` is seconds on the HOST monotonic
clock (ADR-010). Target-clock values are carried in separate fields
(``target_time_usec`` for HIL_ACTUATOR_CONTROLS, ``time_boot_ms`` for the
telemetry messages) and are never mixed with host time.

The schema is a strict superset of the S1 kinds emitted by ``PlantSession`` and
deliberately has its own header schema string: the S1 loader
(``common_pil.events.load_event_log``) rejects it, so an armed log can never be
mistaken for a Disarmed S1 log or fed to the S1 metric/gate code.
"""
import gzip
import json
import math
import re

from common_pil.events import KINDS as S1_KINDS, sha256_file

SCHEMA = "cw-armed-events-1"

ARMED_KINDS = {
    "log_header": {"schema", "clock", "rx_poll_period_s", "hil_sensor_hz", "hil_gps_hz", "heartbeat_hz",
                   "scenario_sha256", "scenario_id", "plant_config_sha256", "plant_implementation_sha256",
                   "armed_implementation_sha256", "platform", "setpoint_hz"},
    "truth": {"sim_time_s", "pos", "vel", "q", "rate", "rotor_u"},
    "setpoint_sent": {"phase", "track_t_s", "pos", "vel", "yaw", "type_mask", "seg"},
    "command_sent": {"name", "command", "params", "seq"},
    "command_ack": {"command", "result", "progress"},
    "vehicle_state": {"armed", "hil", "main_mode", "sub_mode", "system_status", "base_mode", "custom_mode"},
    "attitude_est": {"time_boot_ms", "roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed"},
    "local_position_est": {"time_boot_ms", "pos", "vel"},
    "position_target": {"time_boot_ms", "pos", "vel"},
    "ext_sys_state": {"landed_state", "vtol_state"},
    "statustext": {"severity", "text"},
    "phase": {"name", "detail"},
    "abort": {"code", "severity", "detail"},
    "scenario_end": {"outcome", "reason", "armed_at_end"},
    "operator_note": {"text"},
}

# kind -> keys required in a modern armed log (S1 kinds keep the S1 requirements).
ALL_KINDS = {**{k: set(v) for k, v in S1_KINDS.items() if k != "log_header"}, **ARMED_KINDS}

_TIME_KEYS_OK = ("t_monotonic",)


def _open_text(path, mode):
    if str(path).endswith(".gz"):
        return gzip.open(path, mode + "t", encoding="utf-8")
    return open(path, mode, encoding="utf-8")


class ArmedLog:
    def __init__(self, header, events, source_sha256, source_name):
        self.header, self.events = header, events
        self.source_sha256, self.source_name = source_sha256, source_name
        self.schema = SCHEMA


def _finite(x):
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def validate_armed_event(e):
    problems = []
    if not isinstance(e, dict):
        return ["event is not an object"]
    kind = e.get("kind")
    if kind not in ALL_KINDS:
        return [f"unknown kind {kind!r}"]
    if kind != "log_header" and not _finite(e.get("t_monotonic")):
        problems.append("t_monotonic missing or not finite")
    missing = ALL_KINDS[kind] - set(e)
    # S1 kinds document optional extras; only the armed kinds and the S1 fields the metrics read are mandatory.
    if kind in ARMED_KINDS:
        problems += [f"missing {k}" for k in sorted(missing)]
    elif kind == "actuator_received":
        problems += [f"missing {k}" for k in ("controls", "armed", "target_time_usec", "mavlink_seq") if k not in e]
    if kind == "log_header":
        for k in ("scenario_sha256", "plant_config_sha256", "plant_implementation_sha256",
                  "armed_implementation_sha256"):
            if not isinstance(e.get(k), str) or not re.fullmatch(r"[0-9a-f]{64}", e[k]):
                problems.append(f"{k} must be a SHA-256")
    for key in ("pos", "vel", "q", "rate", "rotor_u"):
        if key not in e:
            continue
        if kind == "position_target" and key in ("pos", "vel"):
            # PX4 sends NaN for setpoint components it does not control and sets the matching *_IGNORE type_mask
            # bits (src/modules/mavlink/streams/POSITION_TARGET_LOCAL_NED.hpp at d6f12ad1). NaN is therefore a
            # valid "not set" value here: numbers (finite or NaN) are required, infinities are not. Every other
            # kind (truth, estimates, our own setpoints) stays strictly finite.
            ok = (isinstance(e[key], list) and len(e[key]) == 3
                  and all(isinstance(x, (int, float)) and not isinstance(x, bool) and (_finite(x) or math.isnan(x))
                          for x in e[key]))
            if not ok:
                problems.append(f"{key} must be 3 numbers, each finite or NaN (PX4 'ignored')")
        elif not isinstance(e[key], list) or not all(_finite(x) for x in e[key]):
            problems.append(f"{key} must be a list of finite numbers")
    return problems


def load_armed_log(path):
    events, header = [], None
    with _open_text(path, "r") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            e = json.loads(line)
            bad = validate_armed_event(e)
            if bad:
                raise ValueError(f"{path}:{lineno}: {'; '.join(bad)}")
            if e["kind"] == "log_header":
                if header is not None or events:
                    raise ValueError(f"{path}:{lineno}: log_header must be the first and only header")
                if e.get("schema") != SCHEMA:
                    raise ValueError(f"{path}:{lineno}: unsupported header schema {e.get('schema')!r}")
                header = e
                continue
            if header is None:
                raise ValueError(f"{path}:{lineno}: event before log_header")
            events.append(e)
    if header is None or not events:
        raise ValueError(f"{path}: needs a header and at least one event")
    ts = [e["t_monotonic"] for e in events]
    if any(b < a for a, b in zip(ts, ts[1:])):
        raise ValueError(f"{path}: t_monotonic is not non-decreasing")
    return ArmedLog(header, events, sha256_file(path), str(path).rsplit("/", 1)[-1])


def write_armed_log(path, header, events):
    """Write header + events (sorted by host time; stable so same-instant order is preserved)."""
    ordered = sorted(events, key=lambda e: e["t_monotonic"])
    with _open_text(path, "w") as f:
        f.write(json.dumps(header, sort_keys=True) + "\n")
        for e in ordered:
            f.write(json.dumps(e, sort_keys=True) + "\n")
