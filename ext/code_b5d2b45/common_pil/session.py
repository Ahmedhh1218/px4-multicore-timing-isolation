"""Transport-agnostic plant session (host side of the common workload).

Reuses, unchanged, the TASK-027 plant (`QuadrotorPlant`) and MAVLink
encoders/decoders so the STM32 and the Raspberry Pi are driven by the *same*
sensor stream definition. Differences from `stm32_pil_harness/run_hil_plant.py`
(which stays the hardware-qualified STM32 backend and is not modified):

- I/O goes through a `Transport`, so serial, UDP, TCP and an in-memory pair
  are interchangeable.
- Inbound frames are polled on a `rx_poll_period_s` cadence (default 1 ms)
  *between* plant ticks. Arrival timestamps therefore have ~1 ms resolution
  instead of being quantised to the plant tick (10 ms at 100 Hz). The
  resolution is recorded in the log header and must be quoted with every
  host-observed percentile.
- Decoded inbound messages are checked for MAVLink sequence gaps/anomalies;
  these are continuity evidence, not an exact transport-loss measurement.
- `clock`/`sleep` are injectable for deterministic virtual-time tests.

No arming, parameter, NSH or lifecycle logic lives here. Session start/stop
of the *target's* MAVLink instance (NSH) stays a separate, hardware-phase
concern.
"""
import time

from pymavlink.dialects.v20 import common as mavlink2

from stm32_pil_harness.hil_plant_dynamics import PlantConfig, QuadrotorPlant
from stm32_pil_harness.hil_plant_mavlink import (
    HilGpsEncoder, HilSensorEncoder, decode_hil_actuator_controls, encode_heartbeat)

from common_pil.events import SCHEMA, SCHEMA3
from common_pil import seqtrack
from common_pil.telemetry import decode_estimator_status
from common_pil.transport import TransportError, TransportWriteTimeout

MAX_LATE_TICK_PERIODS = 1.0  # beyond this lateness, resync instead of bursting catch-up ticks

# Present in the exact PX4 v1.17 common dialect used by both DUTs, but absent
# from the host's packaged pymavlink dialect. Values come from that generated
# dialect's mavlink_msg_*.h and let us validate the full frame before trusting
# its raw header for continuity accounting.
KNOWN_UNSUPPORTED_CRC_EXTRA = {410: 160, 411: 106}  # EVENT, CURRENT_EVENT_SEQUENCE


class PlantSession:
    def __init__(self, transport, hil_hz=100.0, gps_hz=5.0, heartbeat_hz=1.0,
                 plant_config=None, clock=time.monotonic, sleep=time.sleep,
                 rx_poll_period_s=0.001, log_physics=False, increment_outbound_seq=False,
                 sequence_mode="frozen", tracker_horizon_s=0.5):
        import math
        if sequence_mode not in ("frozen", "diagnostic"):
            raise ValueError("sequence_mode must be 'frozen' or 'diagnostic'")
        if any(not math.isfinite(x) or x <= 0 for x in
               (hil_hz, gps_hz, heartbeat_hz, rx_poll_period_s)):
            raise ValueError("rates and poll period must be positive")
        self.transport = transport
        self.hil_hz, self.gps_hz, self.heartbeat_hz = hil_hz, gps_hz, heartbeat_hz
        self.plant_config = plant_config or PlantConfig()
        from common_pil.spec import plant_config_sha256, plant_implementation_sha256
        self._config_sha256 = plant_config_sha256(self.plant_config)
        self._implementation_sha256 = plant_implementation_sha256()
        self.plant = QuadrotorPlant(config=self.plant_config)
        self.clock, self.sleep = clock, sleep
        self.rx_poll_period_s = rx_poll_period_s
        self.log_physics = log_physics
        # Default False: the hardware-qualified STM32 backend (run_hil_plant.py) sends
        # every frame with seq 0 because it bypasses pymavlink's send(); keep the byte
        # stream identical to what was qualified. Enable for lossy links (UDP).
        self.increment_outbound_seq = increment_outbound_seq
        self.events = []
        self.late_ticks = 0
        self._mav_tx = mavlink2.MAVLink(None, srcSystem=1, srcComponent=1)
        self._new_parser()
        self._sensor_enc, self._gps_enc = HilSensorEncoder(), HilGpsEncoder()
        self._commands = (0.0, 0.0, 0.0, 0.0)
        self._last_seq = {}  # (sysid, compid) -> last seq
        self._parse_error_streak = 0
        # "frozen" is the cw-events-2 behaviour used by every accepted run. "diagnostic" (cw-events-3) keeps that tracker's
        # events for comparison, but no longer drops the anomalous message and adds the reorder-tolerant, digest-aware
        # classification of common_pil/seqtrack.py. It is opt-in and never the default.
        self.sequence_mode = sequence_mode
        self._tracker = seqtrack.ReorderTolerantTracker(tracker_horizon_s) if sequence_mode == "diagnostic" else None
        self._tracker_horizon_s = tracker_horizon_s
        self._closed = False

    def _new_parser(self):
        self._mav_rx = mavlink2.MAVLink(None, srcSystem=0, srcComponent=0)
        self._mav_rx.robust_parsing = True

    def header(self):
        h = {"kind": "log_header", "schema": SCHEMA3 if self.sequence_mode == "diagnostic" else SCHEMA, "clock": "host_monotonic_s",
             "rx_poll_period_s": self.rx_poll_period_s, "hil_sensor_hz": self.hil_hz,
             "hil_gps_hz": self.gps_hz, "heartbeat_hz": self.heartbeat_hz,
             "transport": self.transport.describe(),
             "plant_config_sha256": self._config_sha256,
             "plant_implementation_sha256": self._implementation_sha256}
        if self.sequence_mode == "diagnostic":
            h["sequence_tracking"] = {"tracker": "rt-1", "horizon_s": self._tracker_horizon_s}
        return h

    def _log(self, kind, **fields):
        self.events.append({"t_monotonic": self.clock(), "kind": kind, **fields})

    def _send(self, raw):
        if self.increment_outbound_seq:
            self._mav_tx.seq = (self._mav_tx.seq + 1) % 256
        try:
            self.transport.write(raw)
        except TransportWriteTimeout:
            self._log("write_timeout")
            return False
        except TransportError as e:
            self._log("write_error", message=str(e))
            return False
        return True

    @staticmethod
    def _message_identity(msg):
        """Return (sysid, compid, seq), including for unknown dialect frames.

        pymavlink's ``MAVLink_unknown`` deliberately does not decode the
        MAVLink header: its inherited accessors therefore all return zero.
        PX4 v1.17 emits EVENT/CURRENT_EVENT_SEQUENCE (IDs 410/411), while the
        host's packaged common dialect predates those definitions.  The raw
        frame is nevertheless complete, and the sequence/source fields have
        fixed positions in both MAVLink wire versions.  Decode only those
        header fields so an unsupported payload cannot fabricate duplicate
        sender-0/sequence-0 anomalies or apparent loss in the next known
        frame.
        """
        kind = msg.get_type()
        if not kind.startswith("UNKNOWN_"):
            return msg.get_srcSystem(), msg.get_srcComponent(), msg.get_seq()
        raw = bytes(msg.get_msgbuf())
        if len(raw) >= 12 and raw[0] == 0xFD:  # MAVLink 2
            payload_len = raw[1]
            signature_len = 13 if raw[2] & 1 else 0
            unsigned_end = 10 + payload_len
            if len(raw) != unsigned_end + 2 + signature_len:
                raise ValueError("unsupported MAVLink-2 frame has inconsistent length")
            msgid = int.from_bytes(raw[7:10], "little")
            crc_extra = KNOWN_UNSUPPORTED_CRC_EXTRA.get(msgid)
            if crc_extra is None:
                raise ValueError(f"unsupported MAVLink-2 message ID {msgid} has no trusted CRC extra")
            crcbuf = bytearray(raw[1:unsigned_end])
            crcbuf.append(crc_extra)
            expected = mavlink2.x25crc(crcbuf).crc
            actual = int.from_bytes(raw[unsigned_end:unsigned_end + 2], "little")
            if actual != expected:
                raise ValueError("unsupported MAVLink-2 frame failed checksum validation")
            return raw[5], raw[6], raw[4]
        raise ValueError("unsupported MAVLink frame has no trusted wire header")

    @staticmethod
    def _digest(msg):
        import hashlib
        return hashlib.blake2b(bytes(msg.get_msgbuf()), digest_size=8).hexdigest()

    def _track_diagnostic(self, msg, key, seq, t_rx):
        """cw-events-3 sequence handling. Returns False for a byte-identical duplicate (not processed twice), else True.

        The frozen tracker's events are still written exactly as it would write them (same anchor rule), so the frozen
        anomaly count stays available as a sensitivity number; the difference is that the message is no longer dropped.
        """
        prev = self._last_seq.get(key)
        legacy_anomaly = False
        if prev is not None:
            advance = (seq - prev) % 256
            if advance == 0 or advance >= 128:
                legacy_anomaly = True
                self.events.append({"t_monotonic": t_rx, "kind": "inbound_seq_anomaly", "sequence": seq, "previous": prev,
                                    "src_system": key[0], "src_component": key[1], "message_type": msg.get_type()})
            elif advance - 1:
                self.events.append({"t_monotonic": t_rx, "kind": "inbound_seq_gap", "missing": advance - 1,
                                    "src_system": key[0], "src_component": key[1], "message_type": msg.get_type(),
                                    "sequence": seq, "previous": prev})
        if not legacy_anomaly:
            self._last_seq[key] = seq
        mtype = msg.get_type()
        digest = self._digest(msg)
        obs = self._tracker.observe(key, seq, mtype, digest, t_rx)
        base = {"t_monotonic": t_rx, "kind": "seq_event", "src_system": key[0], "src_component": key[1], "message_type": mtype}
        for g in obs.expired:
            self.events.append({**base, "seq_class": "loss_expired", "sequence": g["value"], "gap_detected_t": g["gap_detected_t"],
                                "partner_type": g["opened_by"], "digest": None})
        if obs.kind not in (seqtrack.FIRST, seqtrack.IN_ORDER):
            ev = {**base, "seq_class": obs.kind, "sequence": seq, "expected": obs.expected, "digest": digest}
            if obs.kind == seqtrack.FORWARD_GAP:
                ev["missing_values"] = obs.missing_values
            if obs.partner:
                ev["partner_type"] = obs.partner.get("type")
                ev["partner_digest"] = obs.partner.get("digest")
                if "delay_s" in obs.partner:
                    ev["partner_delay_s"] = obs.partner["delay_s"]
                    ev["gap_detected_t"] = obs.partner["gap_detected_t"]
            self.events.append(ev)
        if mtype != "HIL_ACTUATOR_CONTROLS":
            self.events.append({"t_monotonic": t_rx, "kind": "inbound_message", "message_type": mtype, "mavlink_seq": seq,
                                "src_system": key[0], "src_component": key[1]})
        return obs.kind != seqtrack.BYTE_IDENTICAL_DUPLICATE

    def _close_sequence(self):
        """Write the single seq_close record (diagnostic mode). A log without it is not closed and cannot be primary."""
        if self._tracker is None or self._closed:
            return
        self._closed = True
        per = [{"src_system": k[0], "src_component": k[1], "pending": v["pending"],
                "pending_gap_detected_t": {str(a): b for a, b in v["pending_gap_detected_t"].items()}, "lost_total": v["lost_total"]}
               for k, v in sorted(self._tracker.close().items())]
        self.events.append({"t_monotonic": self.clock(), "kind": "seq_close", "per_source": per, "counts": dict(self._tracker.counts)})

    def _handle(self, msg, t_rx):
        src_system, src_component, seq = self._message_identity(msg)
        key = (src_system, src_component)
        if self.sequence_mode == "diagnostic":
            if not self._track_diagnostic(msg, key, seq, t_rx):
                return
        else:
            prev = self._last_seq.get(key)
            if prev is not None:
                advance = (seq - prev) % 256
                # Half-range rule: duplicates and backwards/reordered packets
                # cannot establish a forward loss count. Do not move the anchor.
                if advance == 0 or advance >= 128:
                    self.events.append({"t_monotonic": t_rx, "kind": "inbound_seq_anomaly",
                                        "sequence": seq, "previous": prev,
                                        "src_system": key[0], "src_component": key[1],
                                        "message_type": msg.get_type()})
                    return
                missing = advance - 1
                if missing:
                    self.events.append({"t_monotonic": t_rx, "kind": "inbound_seq_gap", "missing": missing,
                                        "src_system": key[0], "src_component": key[1],
                                        "message_type": msg.get_type(), "sequence": seq,
                                        "previous": prev})
            self._last_seq[key] = seq
        kind = msg.get_type()
        if kind.startswith("UNKNOWN_"):
            self.events.append({"t_monotonic": t_rx, "kind": "unsupported_message",
                                "message_type": kind, "mavlink_seq": seq,
                                "src_system": src_system, "src_component": src_component})
        elif kind == "HEARTBEAT":
            self.events.append({"t_monotonic": t_rx, "kind": "heartbeat_received", "mavlink_seq": seq})
        elif kind == "HIL_ACTUATOR_CONTROLS":
            controls, armed, hil_enabled = decode_hil_actuator_controls(msg)
            self._commands = controls
            self.events.append({"t_monotonic": t_rx, "kind": "actuator_received",
                                "controls": list(controls), "armed": armed, "hil_enabled": hil_enabled,
                                "mavlink_seq": seq, "target_time_usec": int(msg.time_usec),
                                "flags": int(msg.flags)})
        elif kind == "SYS_STATUS":
            self.events.append({"t_monotonic": t_rx, "kind": "sys_status", "cpu_percent": msg.load / 10.0})
        elif kind == "ESTIMATOR_STATUS":
            self.events.append({"t_monotonic": t_rx, "kind": "estimator_status",
                                **decode_estimator_status(msg)})

    def _poll(self):
        try:
            data = self.transport.read_available()
        except TransportError as e:
            self._log("read_error", message=str(e))
            return
        if not data:
            return
        t_rx = self.clock()  # taken right after the read returns
        try:
            msgs = self._mav_rx.parse_buffer(bytearray(data))
            corrupt = False
        except Exception:  # noqa: BLE001 -- malformed bytes must not stop the scheduler
            msgs, corrupt = None, True
        for m in msgs or []:
            if m.get_type() == "BAD_DATA":
                corrupt = True
                continue
            try:
                self._handle(m, t_rx)
            except ValueError:
                # Unknown dialect frames are only accepted when their exact
                # PX4 message ID and checksum can be verified above.
                corrupt = True
        if corrupt:
            self._parse_error_streak += 1
            self.events.append({"t_monotonic": t_rx, "kind": "parse_error", "streak": self._parse_error_streak})
            self._new_parser()  # same recovery rule as run_hil_plant.poll_serial()
        else:
            self._parse_error_streak = 0

    def _tick(self, k):
        self.plant.step(1.0 / self.hil_hz, self._commands)
        if self._send(self._sensor_enc.encode(self.plant, self._mav_tx)):
            self._log("hil_sensor_sent")
        if k % max(1, round(self.hil_hz / self.gps_hz)) == 0:
            if self._send(self._gps_enc.encode(self.plant, self._mav_tx)):
                self._log("hil_gps_sent")
        if k % max(1, round(self.hil_hz / self.heartbeat_hz)) == 0:
            if self._send(encode_heartbeat(self._mav_tx)):
                self._log("heartbeat_sent")
        if self.log_physics:
            s = self.plant.state
            self._log("physics_tick", sim_time_s=s.sim_time_s, position_ned=list(s.position_ned),
                      attitude_q_wxyz=list(s.attitude_q_wxyz), rotor_speed_u=list(s.rotor_speed_u))

    def run(self, duration_s):
        import math
        if not math.isfinite(duration_s) or duration_s <= 0:
            raise ValueError("duration_s must be finite and positive")
        period = 1.0 / self.hil_hz
        t0 = self.clock()
        end = t0 + duration_s
        k = 0
        next_tick = t0
        while True:
            now = self.clock()
            if now >= end:
                break
            self._poll()
            now = self.clock()
            if now >= next_tick:
                if now - next_tick > MAX_LATE_TICK_PERIODS * period:
                    self.late_ticks += 1
                    next_tick = now  # resync: never burst-replay a stall
                    k_resync = True
                else:
                    k_resync = False
                self._tick(k)
                k += 1
                next_tick = (now if k_resync else next_tick) + period
            else:
                self.sleep(max(0.0, min(self.rx_poll_period_s, next_tick - now)))
        self._close_sequence()
        return self.events
