"""TASK-043 plan 46: navigation-state guard g2 for the commanded LAND transition (Experiment 8 attempt 3 onwards).

Why. PX4 reports its navigation state only in HEARTBEAT, at 1 Hz. The A2 guard (`armed_session.ScenarioDriver`,
rq4-live-1) measures `unexpected_nav_s` as the continuous time the latest *received* state is outside the phase's
expected set and aborts when it exceeds the scenario's 1.0 s. On entering LAND the latest heartbeat necessarily still
shows Offboard (it was sent before the land command), so the timer starts at LAND entry and the outcome depends only on
the 1 Hz heartbeat phase: across 144 armed runs the first Land heartbeat came 0.049-1.017 s after LAND entry, and in
exp8b mx-b06-BW-a1 it came at +1.017 s, 7 ms after the guard aborted at +1.010 s (the land command was ACKed at
+0.019 s and PX4 then landed and disarmed normally). That abort is a measurement of heartbeat phase, not of the vehicle.

Rule (g2). Only in phase LAND, whose entry commands the transition and whose expected set excludes the previous state:
- a heartbeat received before the land command's accepted ACK is not evidence about the commanded state, so it never
  counts as unexpected;
- after the accepted ACK, every newly received heartbeat is classified; the guard aborts with the same abort code
  (`unexpected_nav_state`, same severity) when TWO CONSECUTIVE post-ACK heartbeats show a state outside LAND's expected
  set (counting heartbeats, not a timer, so no race with the 1 Hz period remains); one expected heartbeat resets it.
Everything else is unchanged and strict: every other phase uses the rq4-live-1 timer exactly; failsafe, heartbeat loss,
armed/disarm, command rejection/ACK timeout, phase timeouts and all truth-metric aborts are untouched (a LAND that never
gets its ACK still ends in `command_ack_timeout`; silence still ends in `heartbeat_lost`). The worst-case detection
delay of a genuinely wrong state after the land ACK is two heartbeat periods (about 2 s) instead of 1 s.

Applied by `live2 run --nav-guard g2` before the session runs (`adopt`), so `armed_session.py` (pinned by the A2
implementation hash of Experiments 4 and 6) is not modified; runs without the flag behave exactly as rq4-live-1.
"""
from common_pil.armed_session import ACK_ACCEPTED, EXPECTED_NAV_KEYS, ScenarioDriver

VERSION = "g2"
COMMANDED_PHASES = {"LAND": "land"}  # phase -> the command its entry issues (the only such phase whose expected set
#                                     excludes the pre-command state: ENGAGE allows PRESTREAM and TRACK, DISARM allows
#                                     LAND and SETTLE, TRACK is entered only on an observed Offboard heartbeat)
CONSECUTIVE = 2
NOTE = "nav_guard g2 (plan 46): commanded LAND counts post-ACK heartbeats, 2 consecutive unexpected abort"


class NavGuard2Driver(ScenarioDriver):
    """ScenarioDriver with the g2 rule for commanded phases (see the module docstring). The rule reads the session's
    own ordered event stream (one `command_ack` / `vehicle_state` event per received frame), so every heartbeat is
    counted once even when several frames arrive in one read batch with the same receive time, and an ACK and a
    heartbeat received together are taken in their arrival order."""

    def _g2_init(self):
        self._g2_phase = None     # the commanded phase being watched
        self._g2_idx = None       # next index of self.s.events to read
        self._g2_acked = False    # the phase's entry command has an accepted ACK (seen in the event stream)
        self._g2_run = 0          # consecutive post-ACK unexpected heartbeats in this phase

    def _abort_metrics(self, now):
        m, armed = super()._abort_metrics(now)
        if self.phase in COMMANDED_PHASES:
            m.pop("unexpected_nav_s", None)  # g2 replaces the timer in commanded phases only
            self.dwell.pop("unexpected_nav", None)
        return m, armed

    def _g2_start(self):
        """Start reading at this phase's own entry event (the last `phase` event naming it)."""
        ev = self.s.events
        i = len(ev) - 1
        while i >= 0 and not (ev[i].get("kind") == "phase" and ev[i].get("name") == self.phase):
            i -= 1
        self._g2_phase, self._g2_idx, self._g2_acked, self._g2_run = self.phase, max(i, 0), False, 0

    def _check_aborts(self, now):
        super()._check_aborts(now)
        if self.aborted is not None or self.phase == "DONE" or self.phase not in COMMANDED_PHASES:
            return
        cfg = self.abort_cfg.get("unexpected_nav_state") or {}
        if cfg.get("phases") and self.phase not in cfg["phases"]:
            return
        if self._g2_phase != self.phase:
            self._g2_start()
        cmd_no = self._spec_cmd(COMMANDED_PHASES[self.phase])["command"]
        allowed = {(e["main"], e["sub"]) for k in EXPECTED_NAV_KEYS[self.phase]
                   for e in self.spec["phases_expected_nav"][k]}
        ev = self.s.events
        while self._g2_idx < len(ev):
            e = ev[self._g2_idx]
            self._g2_idx += 1
            kind = e.get("kind")
            if kind == "command_ack" and e.get("command") == cmd_no and e.get("result") == ACK_ACCEPTED:
                self._g2_acked = True
            elif kind == "vehicle_state" and self._g2_acked:
                # a heartbeat received before the accepted ACK is not evidence about the commanded state
                if not (e.get("armed") or self.s.tel.actuator_armed):
                    self._g2_run = 0
                    continue
                if (e.get("main_mode"), e.get("sub_mode")) in allowed:
                    self._g2_run = 0
                    continue
                self._g2_run += 1
                if self._g2_run >= CONSECUTIVE:
                    return self._abort("unexpected_nav_state", f"g2: {self._g2_run} consecutive heartbeats after the "
                                       f"{COMMANDED_PHASES[self.phase]} ACK show main {e.get('main_mode')} "
                                       f"sub {e.get('sub_mode')}")


def adopt(driver):
    """Turn a fresh ScenarioDriver (before its first tick) into a NavGuard2Driver in place."""
    if not isinstance(driver, ScenarioDriver) or driver.t_start is not None:
        raise RuntimeError("nav guard g2 must be adopted by a fresh ScenarioDriver before the run starts")
    driver.__class__ = NavGuard2Driver
    driver._g2_init()
    return driver
