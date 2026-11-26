"""Common raw host event log ("cw-events-2") and legacy-log loading.

The log is JSON Lines. Every timestamp is `t_monotonic`: seconds on the
HOST's monotonic clock, the single clock every host-observed metric is
computed from (ADR-010). Target-clock values, where the target supplies
them, are carried as separate `target_time_usec` fields and are never
mixed with host time.

A log written by `PlantSession` starts with a `log_header` event. The
TASK-027 SS72 STM32 logs (`hil_plant_events.jsonl`) predate the header;
they are read as schema `legacy-stm32-hil-plant-events`, which lacks
MAVLink sequence numbers, target timestamps and lockstep flags. The
metric extractor reports those metrics as unavailable for legacy logs
instead of guessing.
"""
import gzip
import hashlib
import json
import math
import re

SCHEMA = "cw-events-2"
SCHEMA3 = "cw-events-3"   # TASK-034: adds reorder-tolerant, digest-aware sequence evidence (session sequence_mode="diagnostic")
SUPPORTED_SCHEMAS = (SCHEMA, SCHEMA3)
SEQ_CLASSES = ("forward_gap", "late_arrival", "same_seq_distinct_message", "byte_identical_duplicate", "unresolved_backward",
               "loss_expired")
LEGACY_SCHEMA = "legacy-stm32-hil-plant-events"

# kind -> optional/required extra fields (documentation + validation).
KINDS = {
    "log_header": {"schema", "clock", "rx_poll_period_s", "hil_sensor_hz", "hil_gps_hz"},
    "hil_sensor_sent": set(),
    "hil_gps_sent": set(),
    "heartbeat_sent": set(),
    "physics_tick": {"sim_time_s", "position_ned", "attitude_q_wxyz", "rotor_speed_u"},
    "actuator_received": {"controls", "armed", "hil_enabled", "mavlink_seq", "target_time_usec", "flags"},
    "heartbeat_received": {"mavlink_seq", "flags"},
    "sys_status": {"cpu_percent"},
    "estimator_status": {"healthy", "flags", "flags_ok", "ratios_ok"},
    "write_timeout": set(),
    "write_error": {"message"},
    "read_error": {"message"},
    "parse_error": {"streak"},
    "unsupported_message": {"message_type", "mavlink_seq", "src_system", "src_component"},
    "inbound_seq_gap": {"missing"},
    "inbound_seq_anomaly": {"sequence", "previous"},
    "inbound_message": {"message_type", "mavlink_seq", "src_system", "src_component"},   # cw-events-3
    "seq_event": {"seq_class", "sequence", "message_type", "src_system", "src_component"},   # cw-events-3
    "seq_close": {"per_source"},   # cw-events-3: written once when the session ends; a log without it is not closed
}


class EventLog:
    def __init__(self, header, events, schema, source_sha256, source_name):
        self.header = header
        self.events = events
        self.schema = schema
        self.source_sha256 = source_sha256
        self.source_name = source_name


def _open_text(path, mode):
    if str(path).endswith(".gz"):
        return gzip.open(path, mode + "t", encoding="utf-8")
    return open(path, mode, encoding="utf-8")


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def validate_event(e):
    """Return a list of problems with one event dict (empty if fine)."""
    problems = []
    if not isinstance(e, dict):
        return ["event is not an object"]
    kind = e.get("kind")
    if kind not in KINDS:
        problems.append(f"unknown kind {kind!r}")
    t = e.get("t_monotonic")
    if kind != "log_header" and (not isinstance(t, (int, float)) or isinstance(t, bool)
                                 or not math.isfinite(t)):
        problems.append("t_monotonic missing or not a number")
    return problems


def _validate_modern_event(e):
    """The header distinguishes strict new evidence from preserved legacy logs."""
    required = {
        "log_header": ("schema", "clock", "rx_poll_period_s", "hil_sensor_hz", "hil_gps_hz",
                       "heartbeat_hz", "plant_config_sha256", "plant_implementation_sha256"),
        "actuator_received": ("controls", "armed", "hil_enabled", "mavlink_seq", "target_time_usec", "flags"),
        "heartbeat_received": ("mavlink_seq",), "sys_status": ("cpu_percent",),
        "estimator_status": ("healthy", "flags", "flags_ok", "ratios_ok"),
        "inbound_seq_gap": ("missing",), "inbound_seq_anomaly": ("sequence", "previous"),
        "write_error": ("message",), "read_error": ("message",), "parse_error": ("streak",),
        "unsupported_message": ("message_type", "mavlink_seq", "src_system", "src_component"),
        "inbound_message": ("message_type", "mavlink_seq", "src_system", "src_component"),
        "seq_event": ("seq_class", "sequence", "message_type", "src_system", "src_component"),
        "seq_close": ("per_source",),
    }
    errors = [f"missing {k}" for k in required.get(e["kind"], ()) if k not in e]
    for k in ("rx_poll_period_s", "hil_sensor_hz", "hil_gps_hz", "heartbeat_hz"):
        if k in e and (isinstance(e[k], bool) or not isinstance(e[k], (int, float))
                       or not math.isfinite(e[k]) or e[k] <= 0):
            errors.append(f"{k} must be finite and positive")
    for k in ("plant_config_sha256", "plant_implementation_sha256"):
        if k in e and (not isinstance(e[k], str) or not re.fullmatch(r"[0-9a-f]{64}", e[k])):
            errors.append(f"{k} must be a SHA-256")
    for k in ("armed", "hil_enabled", "healthy", "flags_ok", "ratios_ok"):
        if k in e and not isinstance(e[k], bool):
            errors.append(f"{k} must be boolean")
    if "cpu_percent" in e and (not isinstance(e["cpu_percent"], (int, float))
                                or not math.isfinite(e["cpu_percent"]) or not 0 <= e["cpu_percent"] <= 100):
        errors.append("cpu_percent must be finite and within 0..100")
    if "mavlink_seq" in e and (type(e["mavlink_seq"]) is not int or not 0 <= e["mavlink_seq"] <= 255):
        errors.append("mavlink_seq must be an integer within 0..255")
    if e["kind"] == "seq_event":
        if e["seq_class"] not in SEQ_CLASSES:
            errors.append(f"seq_class must be one of {SEQ_CLASSES}")
        if type(e["sequence"]) is not int or not 0 <= e["sequence"] <= 255:
            errors.append("seq_event sequence must be an integer within 0..255")
        for k in ("digest", "partner_digest"):
            if e.get(k) is not None and not (isinstance(e[k], str) and re.fullmatch(r"[0-9a-f]{16}", e[k])):
                errors.append(f"{k} must be 16 hex characters")
    if e["kind"] == "seq_close" and not isinstance(e["per_source"], list):
        errors.append("seq_close per_source must be a list")
    return errors


def load_event_log(path):
    events = []
    header = None
    with _open_text(path, "r") as f:
        for lineno, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            e = json.loads(line)
            bad = validate_event(e)
            if not bad and (header is not None or e.get("kind") == "log_header"):
                bad.extend(_validate_modern_event(e))
            if bad:
                raise ValueError(f"{path}:{lineno}: {'; '.join(bad)}")
            if e["kind"] == "log_header":
                if header is not None or events:
                    raise ValueError(f"{path}:{lineno}: log_header must be the first and only header")
                if e.get("schema") not in SUPPORTED_SCHEMAS:
                    raise ValueError(f"{path}:{lineno}: unsupported header schema {e.get('schema')!r}")
                header = e
                continue
            events.append(e)
    if not events:
        raise ValueError(f"{path}: no events")
    ts = [e["t_monotonic"] for e in events]
    if any(b < a for a, b in zip(ts, ts[1:])):
        raise ValueError(f"{path}: t_monotonic is not non-decreasing")
    schema = header["schema"] if header is not None else LEGACY_SCHEMA
    if schema == SCHEMA:
        stray = {e["kind"] for e in events} & {"inbound_message", "seq_event", "seq_close"}
        if stray:
            raise ValueError(f"{path}: cw-events-2 log contains cw-events-3 kinds {sorted(stray)}")
    return EventLog(header, events, schema, sha256_file(path), str(path).rsplit("/", 1)[-1])


def write_event_log(path, header, events):
    with _open_text(path, "w") as f:
        f.write(json.dumps(header, sort_keys=True) + "\n")
        for e in events:
            f.write(json.dumps(e, sort_keys=True) + "\n")
