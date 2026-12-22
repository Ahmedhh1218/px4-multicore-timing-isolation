#!/usr/bin/env python3
"""TASK-027 (post-Gazebo pivot): MAVLink <-> QuadrotorPlant field
mapping. Every field/unit/scale/bitmask here is traced against the
actual checked-out PX4-Autopilot source, cited inline -- see
hil_plant_dynamics.py's module docstring for the shared source list.
No Gazebo, jMAVSim, PTY, or hil_proxy.py involved -- this module only
knows about pymavlink message objects and QuadrotorPlant.

Message contract summary (all verified against
src/modules/mavlink/mavlink/message_definitions/v1.0/common.xml and
src/modules/mavlink/mavlink_receiver.cpp this session):

  HIL_SENSOR (id 107): xacc/yacc/zacc m/s^2, xgyro/ygyro/zgyro rad/s
    (body frame), xmag/ymag/zmag gauss, abs_pressure hPa, temperature
    degC, fields_updated bitmask. time_usec is NOT used by PX4 to pace
    anything in this project's non-lockstep (enable_lockstep=0) HIL
    configuration -- mavlink_receiver.cpp:2315 timestamps every
    incoming HIL_SENSOR with PX4's OWN hrt_absolute_time() at receipt,
    not the message's time_usec. It still must be non-decreasing (see
    HilSensorEncoder) for basic MAVLink hygiene and for this project's
    own health metrics.

  HIL_GPS (id 113): lat/lon int32 degE7, alt int32 mm MSL, eph/epv
    uint16 in centi-units (mavlink_receiver.cpp:2450-2451 multiplies
    by 1e-2 to get meters -- so this encoder sends meters*100), vel/vn/
    ve/vd in cm/s, cog in centidegrees (65535=unknown), fix_type
    (0-1=no fix, 2=2D, 3=3D), satellites_visible uint8.
    EKF2_REQ_NSATS defaults to 6, EKF2_REQ_EPH to 3.0m, EKF2_REQ_EPV to
    5.0m (src/modules/ekf2/params_gnss.yaml) -- this encoder's defaults
    are chosen to clear those thresholds with margin, not to test them.

  HIL_ACTUATOR_CONTROLS (id 93, PX4 -> plant): controls[0..3] are
    Motor1..Motor4 (HIL_ACT_FUNC1..4 = 101..104 on this project's
    frozen airframe), scaled to [0, 1] for non-reversible motor outputs
    (src/modules/simulation/pwm_out_sim/PWMSim.cpp:75-84 -- NOT the
    generic "-1..1" the bare message docstring states, which applies
    only to reversible/non-motor channels). mode bit
    MAV_MODE_FLAG_SAFETY_ARMED (0x80) directly reports the board's
    arming state -- src/modules/mavlink/streams/HIL_ACTUATOR_CONTROLS.hpp:96-98.

  HEARTBEAT: PX4 does not require receiving one from this plant for
  HIL to function (mavlink_receiver.cpp's handle_message_heartbeat only
  updates peripheral-type telemetry bookkeeping -- gimbal/camera/GCS/
  antenna-tracker/parachute/ODID -- none of which this plant claims to
  be). Sent anyway (MAV_TYPE_GCS) as ordinary MAVLink hygiene and so
  PX4's own `mavlink status` shows a live peer; the plant's OWN
  HEARTBEAT MONITORING (watching for PX4's outbound HEARTBEAT) is the
  real link-health signal this project needs, mirrored from this
  project's own already-established jMAVSim-watchdog design intent.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional, Tuple

from pymavlink.dialects.v20 import common as mavlink2

from stm32_pil_harness.hil_plant_dynamics import QuadrotorPlant

# fields_updated bitmask -- src/modules/mavlink/mavlink_receiver.h:367-372
# (SensorSource enum), verified bit-for-bit against
# HIL_SENSOR_UPDATED_FLAGS in common.xml.
_HIL_SENSOR_ACCEL = 0b111
_HIL_SENSOR_GYRO = 0b111000
_HIL_SENSOR_MAG = 0b111000000
_HIL_SENSOR_BARO = 0b1101000000000  # ABS_PRESSURE | PRESSURE_ALT | TEMPERATURE
HIL_SENSOR_FIELDS_UPDATED = _HIL_SENSOR_ACCEL | _HIL_SENSOR_GYRO | _HIL_SENSOR_MAG | _HIL_SENSOR_BARO

# MAV_MODE_FLAG_SAFETY_ARMED = 128 (common.xml MAV_MODE_FLAG enum, value
# 128) -- HIL_ACTUATOR_CONTROLS.mode bit PX4 sets when armed.
MAV_MODE_FLAG_SAFETY_ARMED = 128
MAV_MODE_FLAG_HIL_ENABLED = 32

NUM_HIL_ACTUATOR_CONTROLS = 16  # float[16], per common.xml


def now_time_usec() -> int:
    """Monotonic-ish microsecond timestamp for outbound HIL messages.
    PX4 does not use this to pace anything (see module docstring) --
    it only needs to be a plausible, non-decreasing uint64. Wall-clock
    (not a plant-relative counter) so independent tools inspecting a
    capture can correlate it with real time."""
    return int(time.time() * 1e6)


@dataclass
class LinkHealth:
    """Plant-side link-health bookkeeping -- mirrors this project's
    already-established jMAVSim-watchdog intent (see
    mavlink_profile.py's own module docstring), but for a link where
    THIS process both sends HIL_SENSOR/HIL_GPS and receives
    HEARTBEAT/HIL_ACTUATOR_CONTROLS directly over the real serial
    device -- no proxy, no PTY."""
    last_heartbeat_recv_monotonic: Optional[float] = None
    last_actuator_recv_monotonic: Optional[float] = None
    heartbeat_count: int = 0
    actuator_count: int = 0
    armed: bool = False
    hil_enabled: bool = False


class HilSensorEncoder:
    """Encodes QuadrotorPlant state into a HIL_SENSOR MAVLink message.
    Tracks its own last-sent time_usec to guarantee strict monotonicity
    even if the wall clock (rare, e.g. NTP step) ever moves backward --
    a "timestamp monotonicity" requirement this project's own tests
    check directly."""

    def __init__(self):
        self._last_time_usec = 0

    def encode(self, plant: QuadrotorPlant, mav: mavlink2.MAVLink) -> bytes:
        accel, gyro = plant.imu_reading()
        mag = plant.magnetometer_reading_gauss()
        pressure_hpa, temperature_c = plant.baro_reading_hpa()

        t = now_time_usec()
        if t <= self._last_time_usec:
            t = self._last_time_usec + 1
        self._last_time_usec = t

        msg = mav.hil_sensor_encode(
            time_usec=t,
            xacc=accel[0], yacc=accel[1], zacc=accel[2],
            xgyro=gyro[0], ygyro=gyro[1], zgyro=gyro[2],
            xmag=mag[0], ymag=mag[1], zmag=mag[2],
            abs_pressure=pressure_hpa,
            diff_pressure=0.0,
            pressure_alt=-plant.state.position_ned[2],
            temperature=temperature_c,
            fields_updated=HIL_SENSOR_FIELDS_UPDATED,
            id=0,
        )
        return msg.pack(mav)


class HilGpsEncoder:
    """Encodes QuadrotorPlant state into a HIL_GPS MAVLink message, with
    a healthy fixed GPS quality (fix_type=3, satellites well above
    EKF2_REQ_NSATS, eph/epv well under EKF2_REQ_EPH/EPV -- see module
    docstring) -- this plant is not testing GPS degradation."""

    def __init__(self):
        self._last_time_usec = 0

    def encode(self, plant: QuadrotorPlant, mav: mavlink2.MAVLink,
               fix_type: int = 3, satellites_visible: int = 12,
               eph_m: float = 0.8, epv_m: float = 1.2) -> bytes:
        lat_deg, lon_deg, alt_m, (vn, ve, vd) = plant.gps_reading_ned_origin()

        t = now_time_usec()
        if t <= self._last_time_usec:
            t = self._last_time_usec + 1
        self._last_time_usec = t

        vel_cm_s = int(min(65534, math.hypot(vn, ve) * 100.0))
        msg = mav.hil_gps_encode(
            time_usec=t,
            fix_type=fix_type,
            lat=int(lat_deg * 1e7),
            lon=int(lon_deg * 1e7),
            alt=int(alt_m * 1e3),
            eph=int(eph_m * 100.0),
            epv=int(epv_m * 100.0),
            vel=vel_cm_s,
            vn=int(max(-32767, min(32767, vn * 100.0))),
            ve=int(max(-32767, min(32767, ve * 100.0))),
            vd=int(max(-32767, min(32767, vd * 100.0))),
            cog=65535,  # unknown -- this plant does not model a compass-derived course
            satellites_visible=satellites_visible,
        )
        return msg.pack(mav)


def decode_hil_actuator_controls(msg) -> Tuple[Tuple[float, float, float, float], bool, bool]:
    """Returns (motor_commands[0..3], armed, hil_enabled) from a decoded
    HIL_ACTUATOR_CONTROLS message. motor_commands are already in [0, 1]
    per PWMSim.cpp's own scaling (see module docstring) -- no further
    conversion needed before passing to QuadrotorPlant.step()."""
    controls = msg.controls[:4]
    armed = bool(msg.mode & MAV_MODE_FLAG_SAFETY_ARMED)
    hil_enabled = bool(msg.mode & MAV_MODE_FLAG_HIL_ENABLED)
    return tuple(controls), armed, hil_enabled


def encode_heartbeat(mav: mavlink2.MAVLink) -> bytes:
    """Plant's own outbound HEARTBEAT -- not required by PX4 (see
    module docstring) but sent as ordinary MAVLink hygiene."""
    msg = mav.heartbeat_encode(
        type=mavlink2.MAV_TYPE_GCS,
        autopilot=mavlink2.MAV_AUTOPILOT_INVALID,
        base_mode=0,
        custom_mode=0,
        system_status=mavlink2.MAV_STATE_ACTIVE,
    )
    return msg.pack(mav)
