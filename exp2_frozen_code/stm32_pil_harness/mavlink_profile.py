#!/usr/bin/env python3
"""TASK-027: explicit minimal outbound MAVLink stream profile for the
`mavlink start -d /dev/ttyACM0` HIL instance, replacing the default
MAVLINK_MODE_NORMAL profile that produced the ~38% `mavlink_if0` CPU
load in the SS39 280s run (docs/TASK-027_STM32_CLOSED_LOOP_PIL_ARCHITECTURE.md
SS40).

Source basis (PX4-Autopilot checkout cf1d8fec2d7d0b3b2d5769b6c878532b60e0c6aa,
the exact git-hash confirmed running on the board this session):

- `mavlink start` with no `-m` defaults to `_mode{MAVLINK_MODE_NORMAL}`
  (src/modules/mavlink/mavlink_main.h:581) -- this is what the SS38/SS39
  runs actually used ("ran only `mavlink start -d /dev/ttyACM0` --
  unmodified"), which is why they got the full ~53-stream NORMAL
  profile (mavlink_main.cpp:1409-1470+), not a deliberately-chosen one.
- For every mode except IRIDIUM, three streams are added
  unconditionally BEFORE the per-mode switch
  (mavlink_main.cpp:2280-2292): HEARTBEAT@1Hz ("constant rate stream,
  rate never adjusted"), STATUSTEXT@20Hz, COMMAND_LONG@unlimited.
- `MAVLINK_MODE_CUSTOM` streams nothing from the per-mode switch itself
  (mavlink_main.cpp:1636 "stream nothing") -- starting in `-m custom`
  therefore yields exactly {HEARTBEAT, STATUSTEXT, COMMAND_LONG} before
  any of our own `mavlink stream` commands run, with none of the ~50
  NORMAL-mode telemetry streams ever configured. No firmware rebuild or
  reflash is required to get this: `custom` is a stock, already-flashed
  mode value.
- HIL_ACTUATOR_CONTROLS is NOT part of any per-mode switch case. It is
  added by `Mavlink::set_hil_enabled()` (mavlink_main.cpp:656-681),
  unconditionally for any mode once HITL is enabled and `_datarate >
  5000`: `configure_stream("HIL_ACTUATOR_CONTROLS", 200.0f)`. At this
  link's 2,000,000 baud this fires automatically; the 200Hz figure is
  PX4's own fixed HIL rate, not a value we choose.
- jMAVSim (Tools/simulation/jmavsim/jMAVSim submodule
  66b764ada522893c05224950aa6268c809f8e48a, pinned in this checkout)
  reads exactly five PX4-to-jMAVSim message names in
  `MAVLinkHILSystem.handleMessage()` (src/me/drton/jmavsim/
  MAVLinkHILSystem.java:50-144); its superclass `MAVLinkSystem
  .handleMessage()` reads none of PX4's message content, only the
  protocol version byte:
    * HEARTBEAT       -- MANDATORY. Resets the hardcoded 3000ms
      silence watchdog; also gates first-time `initMavLink()` on
      `gotHeartBeat`. This is the SS39 finding's own dependency.
    * HIL_ACTUATOR_CONTROLS -- MANDATORY. The only call site of
      `vehicle.setControl()` (armed path) AND of
      `simulator.advanceTime()` -- this message paces the simulator's
      own clock. Without it at PX4's full 200Hz rate the simulation
      does not advance.
    * HIL_CONTROLS    -- deprecated fallback, explicitly skipped once
      `gotHilActuatorControls` is true (line 78). Not used by this
      board (HIL_ACTUATOR_CONTROLS is always sent once armed-capable).
      NOT required.
    * COMMAND_LONG     -- only inspected for command==511
      (MAV_CMD_SET_MESSAGE_INTERVAL) targeting msg_id==115
      (HIL_STATE_QUATERNION), which only adjusts a rate variable
      jMAVSim would use for a ground-truth stream we do not need
      (SYS_HITL=1, not 2 -- `set_hil_enabled()` explicitly zeroes
      HIL_STATE_QUATERNION in that case). NOT required for this
      profile.
    * STATUSTEXT       -- printed to stdout only, no state effect.
      NOT required.
  No other PX4-originated message name appears anywhere in jMAVSim's
  HIL path.

Consequence: jMAVSim's OWN hard requirement is exactly {HEARTBEAT,
HIL_ACTUATOR_CONTROLS}. STATUSTEXT and COMMAND_LONG are added
automatically by PX4 for any non-custom, non-iridium mode but are not
needed by anything on the jMAVSim side of this specific closed loop, so
this profile explicitly zeroes them after `mavlink start -m custom` to
keep the active stream inventory exact and mechanically checkable
(task requirement: "prevent fallback to a broad default/onboard
profile").

The 240-250Hz simulator-to-PX4 HIL_SENSOR/HIL_GPS rate is jMAVSim's own
IMU step rate (Simulator.java), controlled by neither this profile nor
`jmavsim_run.sh`'s own arguments (only `-serial <pty> <baud>` is
passed, per stm32_pil_harness/test_jmavsim_reset_loop_regression.py).
This module makes no change on that side.
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

MAVLINK_INSTANCE_DEVICE = "/dev/ttyACM0"
MAVLINK_INSTANCE_BAUD = 2000000

# jMAVSim's hardcoded silence watchdog (MAVLinkHILSystem.java:112,
# "diffMs > 3000"). HEARTBEAT is a PX4 "constant rate stream, rate
# never adjusted" (mavlink_main.cpp:2285) fixed at 1Hz -- a 1000ms
# period against a 3000ms trip gives 2000ms (3x period) of NOMINAL
# scheduling margin.
#
# This is a schedule-level margin only, NOT a guaranteed end-to-end
# bound (independent review, this session): `_rate_mult` exempts
# HEARTBEAT from throttling, but a stream's `_last_sent` can still
# advance on a failed/partial write before `send_finish()` confirms
# success (mavlink_main.cpp:734-817, mavlink_stream.cpp:115-126) under
# TX buffer backpressure, and jMAVSim's own processing delay is a
# separate, already-observed failure mode (the SS38/39 "Reseting after
# silence" events were not explained by proxy-side timing alone). The
# prior run's 97-98.5% CPU load and up-to-325ms measured scheduling
# gap bound the scheduling side but say nothing about a TX-buffer stall
# or jMAVSim-side delay exceeding 2000ms. Qualification MUST measure
# the actual end-to-end heartbeat gap at jMAVSim's own receipt point
# (not just assume this nominal figure), and record any PX4 TX
# error/buffer-overrun counter alongside it.
JMAVSIM_SILENCE_WATCHDOG_MS = 3000
HEARTBEAT_PERIOD_MS = 1000  # PX4-fixed; not configurable via `mavlink stream`.
HEARTBEAT_NOMINAL_MARGIN_MS = JMAVSIM_SILENCE_WATCHDOG_MS - HEARTBEAT_PERIOD_MS  # 2000ms, nominal only


@dataclass(frozen=True)
class StreamSpec:
    name: str
    rate_hz: float  # None-equivalent "unlimited" is not used in this profile.
    category: str  # "watchdog" | "actuator" | "health" | "estimator" | "motion"
    justification: str


# Streams added automatically outside our control, listed here only so
# the verifier has a complete expected inventory -- none of these are
# issued as explicit `mavlink stream` commands by this module.
AUTOMATIC_STREAMS: Tuple[StreamSpec, ...] = (
    StreamSpec("HEARTBEAT", 1.0, "watchdog",
               "Unconditional for any non-IRIDIUM mode "
               "(mavlink_main.cpp:2285); jMAVSim's only silence-"
               "watchdog input (MAVLinkHILSystem.java:107-140). "
               f"{HEARTBEAT_NOMINAL_MARGIN_MS}ms NOMINAL scheduling "
               f"margin under the {JMAVSIM_SILENCE_WATCHDOG_MS}ms "
               "watchdog -- not a guaranteed end-to-end bound; "
               "qualification must measure the actual heartbeat gap "
               "at jMAVSim's receipt point."),
    StreamSpec("HIL_ACTUATOR_CONTROLS", 200.0, "actuator",
               "Added by set_hil_enabled() once HITL is active and "
               "_datarate > 5000 (mavlink_main.cpp:665), independent "
               "of mode. jMAVSim's only actuator input and its sole "
               "simulator.advanceTime() trigger "
               "(MAVLinkHILSystem.java:53-75)."),
)

# Streams this profile explicitly requests via `mavlink stream` after
# `mavlink start -m custom`, beyond jMAVSim's own bare minimum, to
# provide the qualification run's required health/estimator/motion
# evidence (task requirement: "Capture ... estimator response ...
# simulated vehicle response"). Each is the lowest NORMAL-mode default
# rate for that message (mavlink_main.cpp:1409-1456) -- rate is
# inherited from the existing profile design, not invented here.
EVIDENCE_STREAMS: Tuple[StreamSpec, ...] = (
    StreamSpec("ATTITUDE", 15.0, "estimator",
               "EKF2 attitude estimate -- direct evidence of estimator "
               "response to HIL sensor input. Rate matches NORMAL "
               "default (mavlink_main.cpp:1412)."),
    StreamSpec("LOCAL_POSITION_NED", 1.0, "motion",
               "Position/velocity evidence of simulated vehicle "
               "response (climb during the bounded takeoff). Rate "
               "matches NORMAL default (mavlink_main.cpp:1437)."),
    StreamSpec("EXTENDED_SYS_STATE", 1.0, "motion",
               "Landed-state transition (on-ground / in-air) -- "
               "required to evidence takeoff/landing, not inferable "
               "from LOCAL_POSITION_NED alone. Rate matches NORMAL "
               "default (mavlink_main.cpp:1424)."),
    StreamSpec("ESTIMATOR_STATUS", 0.5, "estimator",
               "EKF2 health/convergence flags -- required qualification "
               "evidence distinct from raw ATTITUDE output. Rate "
               "matches NORMAL default (mavlink_main.cpp:1423)."),
    StreamSpec("SYS_STATUS", 1.0, "health",
               "Sensor/system health and arming-relevant status bits. "
               "Rate matches NORMAL default (mavlink_main.cpp:1452)."),
)

# Streams PX4 adds that this profile explicitly zeroes because nothing
# on the jMAVSim/Gazebo side or in the evidence requirements needs them
# (see module docstring). Zeroing (not just "not requesting") keeps the
# mechanical inventory check exact even though PX4 turns some of these
# on by default.
#
# HIL_STATE_QUATERNION added 2026-09-10 (TASK-027 direct-serial phase,
# doc SS45): observed live, on the real board, active at an unlimited
# rate after a fresh `mavlink start -m custom` + this profile's own
# zero/rate commands -- despite `SYS_HITL` read back as `1` (confirmed
# via a read-only `param show SYS_HITL` in the same session) and
# `Mavlink::set_hil_enabled()` (mavlink_main.cpp:658-684) only
# configuring HIL_STATE_QUATERNION at a non-zero rate when
# `_param_sys_hitl.get() == 2` ("Simulation In Hardware", not this
# project's HITL=1) -- the exact live-firmware mechanism that puts it
# there was not conclusively identified this session (no unconditional
# `configure_stream("HIL_STATE_QUATERNION", ...)` call site was found
# outside that one SYS_HITL-gated branch). Zeroing it explicitly here,
# the same way STATUSTEXT/COMMAND_LONG already are, fixes the observed
# behavior regardless of the exact internal cause and keeps the
# mechanical inventory check exact. Nothing on the jMAVSim/Gazebo side
# of this closed loop reads HIL_STATE_QUATERNION (module docstring,
# "SYS_HITL=1, not 2" note) so zeroing it has no functional cost.
ZEROED_STREAMS: Tuple[str, ...] = ("STATUSTEXT", "COMMAND_LONG", "HIL_STATE_QUATERNION")

ALL_EXPECTED_STREAMS: Dict[str, StreamSpec] = {
    s.name: s for s in AUTOMATIC_STREAMS + EVIDENCE_STREAMS
}


def build_startup_commands() -> List[str]:
    """NSH commands to type at the USART1 console, in order, to bring
    up exactly this profile. No firmware change; `custom` is a stock
    mode value in the already-flashed build."""
    cmds = [
        f"mavlink start -d {MAVLINK_INSTANCE_DEVICE} -m custom -b {MAVLINK_INSTANCE_BAUD}",
    ]
    for name in ZEROED_STREAMS:
        cmds.append(f"mavlink stream -d {MAVLINK_INSTANCE_DEVICE} -s {name} -r 0")
    for spec in EVIDENCE_STREAMS:
        cmds.append(
            f"mavlink stream -d {MAVLINK_INSTANCE_DEVICE} -s {spec.name} -r {spec.rate_hz:g}")
    return cmds


def build_teardown_commands() -> List[str]:
    """Inverse of build_startup_commands(): zero every stream we
    explicitly added, then stop the instance. HEARTBEAT/
    HIL_ACTUATOR_CONTROLS are not zeroed by name (HEARTBEAT's rate is
    fixed and ignored by `mavlink stream`; HIL_ACTUATOR_CONTROLS is
    retracted by set_hil_enabled(false) when HITL/arming state
    changes, not by this profile) -- `mavlink stop` tears down the
    whole instance regardless."""
    cmds = [
        f"mavlink stream -d {MAVLINK_INSTANCE_DEVICE} -s {spec.name} -r 0"
        for spec in EVIDENCE_STREAMS
    ]
    cmds.append(f"mavlink stop -d {MAVLINK_INSTANCE_DEVICE}")
    return cmds


# --- Verification against live `mavlink status streams` output ---
#
# Exact source format (Mavlink::display_status_streams(),
# mavlink_main.cpp:3084-3114): one line per configured stream,
# `printf("\t%-30s%-16s", name, rate_str)` where `rate_str` is either
# "unlimited" or `snprintf(rate_str, ..., "%6.2f (%.3f)", rate,
# rate_current)` -- configured rate, then the uORB-topic-capped actual
# rate in parens. A trailing message-size column may follow. Streams
# configured to 0 Hz are removed from `_streams` entirely (confirmed
# via configure_stream()'s remove-on-zero-interval path) and so never
# appear in this output at all -- there is no "0.00 Hz" line to match.
_STREAM_LINE_RE = re.compile(
    r"^\s*(?P<name>[A-Z0-9_]+)\s+(?:unlimited|(?P<rate>[0-9]+\.[0-9]+)\s*\()",
    re.MULTILINE)


class ProfileVerificationError(Exception):
    """Raised when the live stream inventory does not exactly match
    the expected profile -- either an expected stream is missing/wrong
    rate, or an unexpected extra stream is active (the "prevent
    fallback to a broad default/onboard profile" mechanical check)."""


def parse_stream_status(status_text: str) -> Dict[str, float]:
    """Parse `mavlink status streams` output into a {name: rate_hz}
    dict, using the CONFIGURED rate (the number before the parens),
    since that is what this profile's `mavlink stream -r` commands
    directly set and is therefore the correct verification target. An
    "unlimited"-rate stream (only COMMAND_LONG in this codebase) is
    recorded as float('inf'). Unrecognized lines (banner/header text)
    are ignored."""
    result: Dict[str, float] = {}
    for m in _STREAM_LINE_RE.finditer(status_text):
        result[m.group("name")] = (
            float("inf") if m.group("rate") is None else float(m.group("rate")))
    return result


def verify_profile(status_text: str, rate_tolerance: float = 0.25) -> None:
    """Raise ProfileVerificationError unless the active stream set is
    EXACTLY {AUTOMATIC_STREAMS + EVIDENCE_STREAMS} (a stream present at
    0 Hz counts as absent -- ZEROED_STREAMS and any other stream must
    report 0 or not appear at all), each within rate_tolerance (Hz) of
    the expected rate for that stream where non-zero."""
    active = {name: rate for name, rate in parse_stream_status(status_text).items()
              if rate > 0.0}

    missing = [name for name in ALL_EXPECTED_STREAMS if name not in active]
    if missing:
        raise ProfileVerificationError(
            f"expected stream(s) not active: {sorted(missing)}")

    unexpected = sorted(set(active) - set(ALL_EXPECTED_STREAMS))
    if unexpected:
        raise ProfileVerificationError(
            f"unexpected active stream(s) beyond the explicit profile "
            f"(broad/default profile fallback?): {unexpected}")

    bad_rates = []
    for name, spec in ALL_EXPECTED_STREAMS.items():
        got = active[name]
        if abs(got - spec.rate_hz) > rate_tolerance:
            bad_rates.append((name, spec.rate_hz, got))
    if bad_rates:
        raise ProfileVerificationError(
            f"stream rate(s) out of tolerance (expected, got): {bad_rates}")


def verify_startup(status_text: Optional[str], instance_running: bool) -> None:
    """Raise ProfileVerificationError on any startup failure mode:
    the mavlink instance never came up, or came up but the stream
    inventory doesn't match. Distinguishing these two failure shapes
    matters operationally -- one means the `mavlink start` command
    itself failed, the other means our `mavlink stream` follow-up
    commands didn't take effect as expected."""
    if not instance_running:
        raise ProfileVerificationError(
            f"mavlink instance on {MAVLINK_INSTANCE_DEVICE} did not start")
    if status_text is None:
        raise ProfileVerificationError(
            "mavlink instance running but no stream status text captured")
    verify_profile(status_text)
