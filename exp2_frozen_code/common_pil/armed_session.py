"""Armed virtual-plant session (TASK-035): opt-in extension of ``PlantSession``.

``common_pil/session.py`` stays untouched: ``ArmedPlantSession`` subclasses it,
adds a second MAVLink source identity for commands/offboard setpoints, decodes
the extra PX4 telemetry (attitude, local position, PX4's own position setpoint,
vehicle state, landed state, command acks, status text), logs the plant ground
truth every tick, and runs a bounded scenario state machine with explicit
abort conditions (``ScenarioDriver``).

Nothing here talks to hardware. The transport, clock and sleep are injected
exactly as for ``PlantSession`` so the whole armed flow runs against
``common_pil.fake_px4_armed`` in virtual time.
"""
import math

from pymavlink.dialects.v20 import common as mavlink2

from common_pil import armed_spec
from common_pil.armed_events import SCHEMA
from common_pil.session import MAX_LATE_TICK_PERIODS, PlantSession
from common_pil.transport import TransportError, TransportWriteTimeout

MAV_STATE_CRITICAL = 5
MAV_LANDED_STATE_ON_GROUND = 1
CMD_NAV_LAND, CMD_NAV_TAKEOFF, CMD_DO_SET_MODE, CMD_ARM_DISARM = 21, 22, 176, 400
ACK_ACCEPTED, ACK_IN_PROGRESS = 0, 5
GRAVITY = 9.80665
DURATION_METRICS = frozenset({"estimator_unhealthy_s", "estimator_silent_s", "heartbeat_silent_s",
                              "actuator_silent_s", "failsafe_s", "unexpected_nav_s"})

PHASES = ("SETTLE", "TAKEOFF_CMD", "ARM_CMD", "CLIMB", "HOLD1", "PRESTREAM", "ENGAGE", "TRACK", "LAND",
          "DISARM", "ABORTING", "DONE")
# Which expected-navigation key applies to which driver phase (armed-only check).
EXPECTED_NAV_KEYS = {
    "SETTLE": ("SETTLE",), "TAKEOFF_CMD": ("SETTLE", "CLIMB"), "ARM_CMD": ("SETTLE", "CLIMB"),
    "CLIMB": ("CLIMB",), "HOLD1": ("HOLD1",), "PRESTREAM": ("PRESTREAM",),
    "ENGAGE": ("PRESTREAM", "TRACK"), "TRACK": ("TRACK",), "LAND": ("LAND",), "DISARM": ("LAND", "SETTLE"),
}


def _r6(seq):
    return [round(float(x), 6) for x in seq]


def truth_metrics(state):
    """Scalar safety metrics of the plant ground truth (independent of the DUT)."""
    qw, qx, qy, qz = state.attitude_q_wxyz
    r33 = max(-1.0, min(1.0, 1.0 - 2.0 * (qx * qx + qy * qy)))
    return {"tilt_deg": math.degrees(math.acos(r33)),
            "rate": math.sqrt(sum(w * w for w in state.angular_velocity_body)),
            "speed": math.sqrt(sum(v * v for v in state.velocity_ned)),
            "altitude": -state.position_ned[2],
            "radius": math.hypot(state.position_ned[0], state.position_ned[1])}


class Telemetry:
    """Latest PX4-reported state, updated on every decoded inbound frame."""

    def __init__(self):
        self.t_heartbeat = self.t_est_status = self.t_lpe = self.t_actuator = self.t_cpu = None
        self.armed = False
        self.hil = False
        self.main = self.sub = None
        self.system_status = None
        self.est_healthy = None
        self.est_healthy_streak = 0
        self.est_unhealthy_since = None
        self.lpe_pos = self.lpe_vel = None
        self.cpu_percent = None
        self.landed_state = None
        self.actuator_armed = False
        self.acks = []  # (t, command, result)
        self.failsafe_since = None


class _Dwell:
    """Continuous duration a boolean condition has held."""

    def __init__(self):
        self.since = None

    def update(self, active, now):
        if not active:
            self.since = None
            return 0.0
        if self.since is None:
            self.since = now
        return now - self.since


class ScenarioDriver:
    """Bounded state machine: settle, takeoff+arm, climb, hold, offboard track, land, disarm; aborts."""

    def __init__(self, session, spec, platform="unknown", operator_abort=None):
        self.s, self.spec, self.platform = session, spec, platform
        self.operator_abort = operator_abort or (lambda: None)
        self.phase = "SETTLE"
        self.finished = False
        self.outcome = None
        self.reason = None
        self.aborted = None  # (code, severity)
        self.t_start = None  # set on the first tick so time spent before run() does not consume the bounds
        self.t_phase = None
        self.t_armed = None
        self.t_track0 = None
        self.abort_cfg = {c["id"]: c for c in spec["abort"]["conditions"]}
        self.dwell = {}
        self._cmd = None  # pending command dict
        self._last_setpoint_t = None
        self._setpoint_period = 1.0 / spec["scenario"]["setpoint_hz"]
        self._ended_at = None
        self._force_sends = 0
        self._t_landed = None
        self._t_land_seen = None
        self._climb_ok_since = None
        self._settle_cfg = spec["settle_gate"]
        self._to = spec["bounds"]["phase_timeouts_s"]
        self._t_arm_ack = self._t_disarm_ack = None
        self._abort_land_sends = 0
        self._next_land = self._next_force = 0.0
        self._abort_hold_until = None
        self._force_started = False

    # ---- helpers
    def _log(self, kind, **f):
        self.s._log(kind, **f)

    def _enter(self, name, detail=""):
        self.phase, self.t_phase = name, self.s.clock()
        self._log("phase", name=name, detail=detail)

    def _spec_cmd(self, name):
        return next(c for c in self.spec["commands"]["sequence"] if c["name"] == name)

    def _start_cmd(self, name, now):
        self._cmd = {"name": name, "t0": now, "sent": 0, "next_send": now, "spec": self._spec_cmd(name)}

    def _service_cmd(self, now):
        """Send/retry the pending command; return True once accepted, None while pending; abort on failure."""
        c = self._cmd
        if c is None:
            return None
        cmd_no = c["spec"]["command"]
        for t, command, result in self.s.tel.acks:
            if command == cmd_no and t >= c["t0"]:
                if result == ACK_ACCEPTED:
                    self._cmd = None
                    return True
                if result != ACK_IN_PROGRESS:
                    self._cmd = None
                    self._abort("command_rejected", f"{c['name']} acknowledged with result {result}")
                    return None
        if now - c["t0"] > self._to["command_ack"]:
            self._cmd = None
            self._abort("command_ack_timeout", f"no accepted acknowledgement for {c['name']}")
            return None
        if now >= c["next_send"] and c["sent"] < 4:
            self.s.send_command(c["spec"], attempt=c["sent"])
            c["sent"] += 1
            c["next_send"] = now + 1.0
        return None

    def _send_setpoint(self, now, track_t):
        if self._last_setpoint_t is not None and now - self._last_setpoint_t < self._setpoint_period - 1e-9:
            return
        self._last_setpoint_t = now
        self.s.send_setpoint(self.phase, track_t)

    # ---- abort machinery
    def _abort(self, code, detail=""):
        if self.aborted is not None:
            return
        cfg = self.abort_cfg.get(code)
        severity = cfg["severity"] if cfg else "critical"
        self.aborted = (code, severity)
        self._cmd = None
        self._log("abort", code=code, severity=severity, detail=detail, phase=self.phase)
        self._enter("ABORTING", f"{code}: {detail}")
        self._force_sends = 0

    def _abort_metrics(self, now):
        s, tel = self.s, self.s.tel
        tm = truth_metrics(s.plant.state)
        armed = tel.armed or tel.actuator_armed
        m = {"truth_tilt_deg": tm["tilt_deg"], "truth_rate_rad_s": tm["rate"], "truth_speed_m_s": tm["speed"],
             "truth_altitude_m": tm["altitude"], "truth_horizontal_radius_m": tm["radius"],
             "host_late_ticks": s.late_ticks}
        pos = s.plant.state.position_ned
        if self.phase in ("PRESTREAM", "ENGAGE", "TRACK"):
            tt = 0.0 if self.t_track0 is None else now - self.t_track0
            ref, _, _, _ = armed_spec.reference_at(self.spec, tt)
            m["truth_tracking_error_3d_m"] = math.dist(pos, ref)
        if tel.lpe_pos is not None and tel.t_lpe is not None and now - tel.t_lpe < 1.0 and armed:
            m["estimate_truth_error_3d_m"] = math.dist(tel.lpe_pos, pos)
        base = self.t_armed if self.t_armed is not None else now
        m["estimator_unhealthy_s"] = (now - tel.est_unhealthy_since) if (armed and tel.est_unhealthy_since is not None) else 0.0
        m["estimator_silent_s"] = (now - (tel.t_est_status if tel.t_est_status is not None else base)) if armed else 0.0
        m["heartbeat_silent_s"] = now - (tel.t_heartbeat if tel.t_heartbeat is not None else self.t_start)
        m["actuator_silent_s"] = (now - (tel.t_actuator if tel.t_actuator is not None else base)) if armed else 0.0
        m["failsafe_s"] = (now - tel.failsafe_since) if (armed and tel.failsafe_since is not None) else 0.0
        key_sets = EXPECTED_NAV_KEYS.get(self.phase)
        if armed and key_sets and tel.main is not None:
            allowed = {(e["main"], e["sub"]) for k in key_sets for e in self.spec["phases_expected_nav"][k]}
            unexpected = (tel.main, tel.sub) not in allowed
            m["unexpected_nav_s"] = self.dwell.setdefault("unexpected_nav", _Dwell()).update(unexpected, now)
        return m, armed

    def _check_aborts(self, now):
        if self.aborted is not None or self.phase == "DONE":
            return
        why = self.operator_abort() or getattr(self.s, "_operator_reason", None)
        if why:
            return self._abort("operator_abort", str(why))
        if now - self.t_start > self.spec["bounds"]["run_max_s"]:
            return self._abort("run_deadline", "host run deadline")
        if self.t_armed is not None and now - self.t_armed > self.spec["bounds"]["armed_max_s"]:
            return self._abort("armed_deadline", "armed-time bound exceeded")
        metrics, armed = self._abort_metrics(now)
        dwell_s = self.spec["abort"]["dwell_s"]
        for cid, cfg in self.abort_cfg.items():
            name = cfg["metric"]
            if name == "event" or name not in metrics:
                continue
            if cfg.get("armed_only") and not armed:
                continue
            if cfg.get("phases") and self.phase not in cfg["phases"]:
                continue
            value = metrics[name]
            if name in DURATION_METRICS or name == "host_late_ticks":  # already durations/counters: no extra dwell
                if value > cfg["max"]:
                    return self._abort(cid, f"{name}={value:.3f} > {cfg['max']}")
            elif value > cfg["max"]:
                if self.dwell.setdefault(cid, _Dwell()).update(True, now) >= dwell_s:
                    return self._abort(cid, f"{name}={value:.3f} > {cfg['max']} for {dwell_s} s")
            else:
                self.dwell.setdefault(cid, _Dwell()).update(False, now)

    # ---- phases
    def on_tick(self, now):
        if self.finished:
            return
        if self.t_start is None:
            self.t_start = self.t_phase = now
            self._log("phase", name="SETTLE", detail="start")
        if self._ended_at is not None:
            if now >= self._ended_at:
                self.finished = True
            return
        self._check_aborts(now)
        getattr(self, "_p_" + self.phase.lower())(now)

    def _end(self, outcome, reason):
        self.outcome, self.reason = outcome, reason
        self._enter("DONE", reason)
        self._ended_at = self.s.clock() + 1.0  # one more second of frames after the last state change

    def _p_settle(self, now):
        g, tel = self._settle_cfg, self.s.tel
        if now - self.t_start > self.spec["bounds"]["settle_max_s"]:
            return self._end("invalid", "settle gate not satisfied within bound; vehicle never armed")
        fresh = lambda t, lim: t is not None and now - t <= lim  # noqa: E731
        cpu_ok = True
        if self.platform in g["cpu_gate_platforms"]:
            cpu_ok = tel.cpu_percent is not None and fresh(tel.t_cpu, 3.0) and tel.cpu_percent < g["cpu_percent_max"]
        if (tel.est_healthy_streak >= g["consecutive_healthy_estimator_samples"]
                and fresh(tel.t_est_status, g["estimator_status_max_age_s"])
                and fresh(tel.t_lpe, g["local_position_max_age_s"])
                and fresh(tel.t_heartbeat, g["heartbeat_max_age_s"])
                and tel.hil and not tel.armed and not tel.actuator_armed and cpu_ok):
            self._enter("TAKEOFF_CMD", "settle gate satisfied")
            self._start_cmd("takeoff", now)

    def _p_takeoff_cmd(self, now):
        if self._service_cmd(now) is True:
            self._enter("ARM_CMD", "takeoff mode accepted")
            self._start_cmd("arm", now)

    def _p_arm_cmd(self, now):
        if self._cmd is not None:
            if self._service_cmd(now) is True:
                self._t_arm_ack = now
        elif self.aborted is None:
            if self.s.tel.armed or self.s.tel.actuator_armed:
                self.t_armed = now
                self._enter("CLIMB", "armed")
            elif now - self._t_arm_ack > self._to["armed_confirm"]:
                self._abort("command_rejected", "arm acknowledged but the vehicle never reported armed")

    def _p_climb(self, now):
        tel, ref = self.s.tel, self.spec["reference"]
        if now - self.t_phase > self._to["climb"]:
            return self._abort("phase_timeout", "climb did not reach the hold point")
        z = tel.lpe_pos[2] if tel.lpe_pos is not None else None
        ok = z is not None and z <= ref["hold_altitude_ned_m"] + 0.3 and (tel.main, tel.sub) == (4, 3)
        since = self._climb_ok_since = (self._climb_ok_since or now) if ok else None
        if since is not None and now - since >= 1.0:
            self._enter("HOLD1", "hold point reached")

    def _p_hold1(self, now):
        if now - self.t_phase >= 8.0:
            self._enter("PRESTREAM", "streaming setpoints at the hold point")
        return

    def _p_prestream(self, now):
        self._send_setpoint(now, None)
        if now - self.t_phase >= 2.0:
            self._enter("ENGAGE", "requesting Offboard")
            self._start_cmd("offboard", now)

    def _p_engage(self, now):
        self._send_setpoint(now, None)
        if self._cmd is not None:
            self._service_cmd(now)
            return
        if self.aborted is not None:
            return
        if (self.s.tel.main, self.s.tel.sub) == (6, 0):
            self.t_track0 = now
            self._enter("TRACK", "offboard confirmed; reference clock starts")
        elif now - self.t_phase > self._to["offboard_engage"]:
            self._abort("phase_timeout", "vehicle did not report Offboard")

    def _p_track(self, now):
        tt = now - self.t_track0
        if tt >= self.spec["reference"]["end_s"]:
            self._enter("LAND", "reference finished; landing")
            self._start_cmd("land", now)
            return
        self._send_setpoint(now, tt)

    def _p_land(self, now):
        if self._cmd is not None:
            self._service_cmd(now)
            return
        if self.aborted is not None:
            return
        tel = self.s.tel
        if now - self.t_phase > self._to["land"]:
            return self._abort("phase_timeout", "landing did not complete in time")
        if not (tel.armed or tel.actuator_armed) and tel.landed_state == MAV_LANDED_STATE_ON_GROUND:
            return self._end("completed", "landed and disarmed by PX4")
        if tel.landed_state == MAV_LANDED_STATE_ON_GROUND:
            self._t_landed = self._t_landed or now
            if now - self._t_landed > 5.0:  # COM_DISARM_LAND is 2 s; ask explicitly if PX4 has not
                self._enter("DISARM", "landed but still armed: normal disarm")
                self._start_cmd("disarm", now)
        else:
            self._t_landed = None

    def _p_disarm(self, now):
        if self._cmd is not None:
            if self._service_cmd(now) is True:
                self._t_disarm_ack = now
            return
        if self.aborted is not None:
            return
        tel = self.s.tel
        if not (tel.armed or tel.actuator_armed):
            self._end("completed", "landed and disarmed on host request")
        elif now - self._t_disarm_ack > self._to["disarm_confirm"]:
            self._abort("phase_timeout", "disarm not reflected in the heartbeat")

    def _p_aborting(self, now):
        tel = self.s.tel
        code, severity = self.aborted
        armed = tel.armed or tel.actuator_armed
        if not armed:
            if self.t_armed is None and self.s.commands_sent_armed():
                # An arm command may still be in flight: ask for a normal disarm and require two quiet seconds.
                if self._abort_hold_until is None:
                    self._abort_hold_until = now + 2.0
                    self.s.send_command(self._spec_cmd("disarm"), attempt=0, note="abort-precaution")
                if now < self._abort_hold_until:
                    return
                return self._end("aborted", f"{code} before the vehicle reported armed")
            return self._end("aborted", f"{code}: vehicle not armed" if self.t_armed is None
                             else f"{code}: vehicle disarmed")
        t_ph = now - self.t_phase
        if severity == "graceful" and not self._force_started:
            if t_ph >= self._to["land"]:
                self._force_started = True
            elif self._abort_land_sends < 4 and now >= self._next_land:
                self.s.send_command(self._spec_cmd("land"), attempt=self._abort_land_sends, note="abort")
                self._abort_land_sends += 1
                self._next_land = now + 1.0
                return
            else:
                return  # PX4 lands and disarms itself (COM_DISARM_LAND); wait for the bound
        # critical, or the graceful landing did not finish: force disarm, at most 3 sends one second apart
        if self._force_sends < 3:
            if now >= self._next_force:
                self.s.send_command(self._spec_cmd("force_disarm"), attempt=self._force_sends, note="abort")
                self._force_sends += 1
                self._next_force = now + 1.0
        elif now >= self._next_force:
            self._end("aborted", f"{code}: force disarm sent 3 times, vehicle still reports armed")

    def _p_done(self, now):
        return


class ArmedPlantSession(PlantSession):
    """PlantSession + command identity + extra telemetry + truth log + scenario driver."""

    def __init__(self, transport, spec, platform="unknown", clock=None, sleep=None, operator_abort=None):
        import time as _time
        sc = spec["scenario"]
        kw = {}
        if clock is not None:
            kw["clock"] = clock
        if sleep is not None:
            kw["sleep"] = sleep
        super().__init__(transport, hil_hz=sc["hil_sensor_hz"], gps_hz=sc["hil_gps_hz"],
                         heartbeat_hz=sc["heartbeat_hz"], plant_config=armed_spec.plant_config_from_spec(spec),
                         rx_poll_period_s=sc["rx_poll_period_s"], log_physics=False,
                         increment_outbound_seq=True, **kw)
        self.clock = kw.get("clock", _time.monotonic)
        self.spec, self.platform = spec, platform
        cmd = spec["commands"]
        self._mav_cmd = mavlink2.MAVLink(None, srcSystem=cmd["source_system"], srcComponent=cmd["source_component"])
        self._cmd_target = (cmd["target_system"], cmd["target_component"])
        self.tel = Telemetry()
        self._truth_decimation = spec["scenario"]["truth_log_decimation"]
        self._armed_command_seen = False
        self.driver = ScenarioDriver(self, spec, platform, operator_abort)
        self._end_logged = False

    # ---- log header
    def header(self):
        h = super().header()
        h.update({"schema": SCHEMA, "scenario_sha256": armed_spec.armed_scenario_sha256(self.spec),
                  "scenario_id": self.spec["scenario"]["id"], "platform": self.platform,
                  "setpoint_hz": self.spec["scenario"]["setpoint_hz"],
                  "armed_implementation_sha256": armed_spec.armed_implementation_sha256(),
                  "plant_config_sha256": armed_spec.armed_plant_config_sha256(self.spec)})
        return h

    def commands_sent_armed(self):
        return self._armed_command_seen

    # ---- outbound (second source identity; the (1,1) plant stream's sequence counter is untouched)
    def _send_cmd_raw(self, msg):
        raw = msg.pack(self._mav_cmd)
        self._mav_cmd.seq = (self._mav_cmd.seq + 1) % 256
        try:
            self.transport.write(raw)
        except TransportWriteTimeout:
            self._log("write_timeout")
            return False
        except TransportError as e:
            self._log("write_error", message=str(e))
            return False
        return True

    def send_command(self, cmd_spec, attempt=0, note=""):
        params = [float("nan") if p == "NaN" else float(p) for p in cmd_spec["params"]]
        if cmd_spec["name"] in ("arm", "takeoff"):
            self._armed_command_seen = True
        msg = self._mav_cmd.command_long_encode(self._cmd_target[0], self._cmd_target[1], cmd_spec["command"],
                                                attempt, *params)
        ok = self._send_cmd_raw(msg)
        self._log("command_sent", name=cmd_spec["name"], command=cmd_spec["command"],
                  params=["NaN" if math.isnan(p) else p for p in params], seq=(self._mav_cmd.seq - 1) % 256,
                  attempt=attempt, note=note, written=ok)

    def send_setpoint(self, phase, track_t):
        ref = self.spec["reference"]
        pos, vel, seg, kind = armed_spec.reference_at(self.spec, 0.0 if track_t is None else track_t)
        mask = ref["type_mask_position_velocity"] if kind == "line" else ref["type_mask_position_hold"]
        msg = self._mav_cmd.set_position_target_local_ned_encode(
            int(self.clock() * 1000) & 0xFFFFFFFF, self._cmd_target[0], self._cmd_target[1],
            mavlink2.MAV_FRAME_LOCAL_NED, mask, pos[0], pos[1], pos[2], vel[0], vel[1], vel[2],
            0.0, 0.0, 0.0, ref["yaw_rad"], 0.0)
        ok = self._send_cmd_raw(msg)
        self._log("setpoint_sent", phase=phase, track_t_s=track_t, pos=_r6(pos), vel=_r6(vel),
                  yaw=ref["yaw_rad"], type_mask=mask, seg=seg, written=ok)

    def request_abort(self, reason="operator"):
        self._operator_reason = reason

    # ---- inbound: base handling first, then armed extras
    def _handle(self, msg, t_rx):
        n0 = len(self.events)
        super()._handle(msg, t_rx)
        new = self.events[n0:]
        if any(e["kind"] == "inbound_seq_anomaly" for e in new):
            return  # a duplicate/backwards frame is not evidence of state
        self._extras(msg, t_rx, new)

    def _extras(self, msg, t_rx, new):
        tel, kind = self.tel, msg.get_type()
        for e in new:
            if e["kind"] == "estimator_status":
                tel.t_est_status = t_rx
                tel.est_healthy = e["healthy"]
                tel.est_healthy_streak = tel.est_healthy_streak + 1 if e["healthy"] else 0
                tel.est_unhealthy_since = None if e["healthy"] else (tel.est_unhealthy_since or t_rx)
            elif e["kind"] == "sys_status":
                tel.cpu_percent, tel.t_cpu = e["cpu_percent"], t_rx
            elif e["kind"] == "actuator_received":
                tel.t_actuator, tel.actuator_armed = t_rx, bool(e["armed"])
        if kind == "HEARTBEAT" and msg.get_srcSystem() == 1 and msg.autopilot == mavlink2.MAV_AUTOPILOT_PX4:
            main, sub = armed_spec.decode_custom_mode(msg.custom_mode)
            tel.t_heartbeat = t_rx
            tel.armed = bool(msg.base_mode & 128)
            tel.hil = bool(msg.base_mode & 32)
            tel.main, tel.sub, tel.system_status = main, sub, int(msg.system_status)
            if tel.armed and tel.system_status == MAV_STATE_CRITICAL:
                tel.failsafe_since = tel.failsafe_since or t_rx
            else:
                tel.failsafe_since = None
            self.events.append({"t_monotonic": t_rx, "kind": "vehicle_state", "armed": tel.armed, "hil": tel.hil,
                                "main_mode": main, "sub_mode": sub, "system_status": tel.system_status,
                                "base_mode": int(msg.base_mode), "custom_mode": int(msg.custom_mode)})
        elif kind == "ATTITUDE":
            self.events.append({"t_monotonic": t_rx, "kind": "attitude_est", "time_boot_ms": int(msg.time_boot_ms),
                                "roll": float(msg.roll), "pitch": float(msg.pitch), "yaw": float(msg.yaw),
                                "rollspeed": float(msg.rollspeed), "pitchspeed": float(msg.pitchspeed),
                                "yawspeed": float(msg.yawspeed)})
        elif kind == "LOCAL_POSITION_NED":
            tel.t_lpe, tel.lpe_pos, tel.lpe_vel = t_rx, [msg.x, msg.y, msg.z], [msg.vx, msg.vy, msg.vz]
            self.events.append({"t_monotonic": t_rx, "kind": "local_position_est",
                                "time_boot_ms": int(msg.time_boot_ms), "pos": _r6([msg.x, msg.y, msg.z]),
                                "vel": _r6([msg.vx, msg.vy, msg.vz])})
        elif kind == "POSITION_TARGET_LOCAL_NED":
            self.events.append({"t_monotonic": t_rx, "kind": "position_target", "time_boot_ms": int(msg.time_boot_ms),
                                "pos": _r6([msg.x, msg.y, msg.z]), "vel": _r6([msg.vx, msg.vy, msg.vz])})
        elif kind == "EXTENDED_SYS_STATE":
            tel.landed_state = int(msg.landed_state)
            self.events.append({"t_monotonic": t_rx, "kind": "ext_sys_state", "landed_state": tel.landed_state,
                                "vtol_state": int(msg.vtol_state)})
        elif kind == "COMMAND_ACK":
            tel.acks.append((t_rx, int(msg.command), int(msg.result)))
            self.events.append({"t_monotonic": t_rx, "kind": "command_ack", "command": int(msg.command),
                                "result": int(msg.result), "progress": int(msg.progress)})
        elif kind == "STATUSTEXT":
            text = msg.text if isinstance(msg.text, str) else bytes(msg.text).decode(errors="replace")
            self.events.append({"t_monotonic": t_rx, "kind": "statustext", "severity": int(msg.severity),
                                "text": text.rstrip("\x00")})

    # ---- scheduling
    def _tick(self, k):
        super()._tick(k)
        if k % self._truth_decimation == 0:
            s = self.plant.state
            self._log("truth", sim_time_s=round(s.sim_time_s, 6), pos=_r6(s.position_ned), vel=_r6(s.velocity_ned),
                      q=_r6(s.attitude_q_wxyz), rate=_r6(s.angular_velocity_body), rotor_u=_r6(s.rotor_speed_u))
        if k % max(1, round(self.hil_hz / self.heartbeat_hz)) == 0:
            hb = self._mav_cmd.heartbeat_encode(mavlink2.MAV_TYPE_GCS, mavlink2.MAV_AUTOPILOT_INVALID, 0, 0,
                                                mavlink2.MAV_STATE_ACTIVE)
            self._send_cmd_raw(hb)
        self.driver.on_tick(self.clock())

    def run(self, duration_s=None):
        """Run until the driver finishes (or the scenario's own run deadline aborts it)."""
        period = 1.0 / self.hil_hz
        t0 = self.clock()
        hard_end = t0 + self.spec["bounds"]["run_max_s"] + 15.0  # driver aborts at run_max_s; this is only a backstop
        k, next_tick = 0, t0
        while not self.driver.finished:
            now = self.clock()
            if now >= hard_end:
                break
            self._poll()
            now = self.clock()
            if now >= next_tick:
                if now - next_tick > MAX_LATE_TICK_PERIODS * period:
                    self.late_ticks += 1
                    next_tick, resync = now, True
                else:
                    resync = False
                self._tick(k)
                k += 1
                next_tick = (now if resync else next_tick) + period
            else:
                self.sleep(max(0.0, min(self.rx_poll_period_s, next_tick - now)))
        if not self._end_logged:
            self._end_logged = True
            tel = self.tel
            self._log("scenario_end", outcome=self.driver.outcome or "invalid",
                      reason=self.driver.reason or "host backstop deadline reached",
                      armed_at_end=bool(tel.armed or tel.actuator_armed),
                      abort=list(self.driver.aborted) if self.driver.aborted else None,
                      late_ticks=self.late_ticks)
        return self.events
