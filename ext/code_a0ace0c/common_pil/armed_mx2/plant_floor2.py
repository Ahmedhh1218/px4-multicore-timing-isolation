"""TASK-043 plan 48.18: virtual-plant ground floor f2 (Experiment 9, design mx5-1, from try 4 on).

Why. The TASK-027 plant (`stm32_pil_harness.hil_plant_dynamics.QuadrotorPlant.step`) holds the vehicle on the ground
only when it is at or below altitude 0 AND the net vertical acceleration is downward. While the vehicle descends with
thrust slightly above weight (PX4 decelerating the landing), neither branch stops it: it is integrated through the
ground plane and keeps sinking until the net acceleration turns downward, when the plant snaps it back to altitude 0.
In exp9 try 3, mx-b04-BWREG-a1, the landing crossed altitude 0 at LAND+3.9 s and sank to 2.23 m below ground before the
snap (+6.8 s); PX4's estimate, which had followed the plant, was then 2.4 m from the truth and the A2 guard aborted with
estimate_divergence. Across 148 accepted armed runs (exp8d, exp9) the landing estimate-truth error stayed <= 0.85 m: the
event is rare, but it is a plant artefact, not a property of PX4 or of the mitigation under test.

Rule (f2). After the unchanged v1 step, if the new position is below the ground plane (NED z > 0), touchdown is
resolved with the plant's OWN contact model (the v1 docstring: a rigid, infinite-friction plane at z = 0 that holds the
vehicle static): the position is put on the plane (x, y kept, z = 0) and the linear and angular velocities are zeroed,
exactly the state v1's grounded branch produces; attitude, rotor states and sim time are those of the v1 step. From the
next step on, v1 applies unchanged: the vehicle stays held while net vertical acceleration is downward and lifts off
when thrust exceeds weight. The sensor models are v1's (a held, zero-velocity vehicle reads the stationary specific
force, as v1's own grounded state does). On a touchdown step whose net vertical acceleration was upward (thrust above
weight while still sinking), that means one tick reads the stationary specific force before v1 lifts the vehicle off
on the next step: an accepted, documented one-tick transient at touchdown, after TRACK (review r2; test
`test_upward_thrust_touchdown_is_held_one_tick_then_lifts_off`). PlantConfig (and so its SHA-256) is unchanged. A step whose v1 result is on or
above the ground plane is bit-identical under f2 (the correction is a no-op).

Applied by `live2 run --plant-floor f2` before the first tick (`adopt`), so the shared plant module and
`armed_session.py` are not modified and every run without the flag (Experiments 4, 6, 8) behaves exactly as before.
"""
from dataclasses import replace

from stm32_pil_harness.hil_plant_dynamics import QuadrotorPlant

VERSION = "f2"
NOTE = "plant_floor f2 (plan 48.18): a step ending below the ground plane is resolved as v1 ground contact (z=0, held)"


class QuadrotorPlantFloor2(QuadrotorPlant):
    """QuadrotorPlant whose state never ends a step below the ground plane (see the module docstring)."""

    def step(self, dt_s, motor_commands):
        super().step(dt_s, motor_commands)
        st = self.state
        x, y, z = st.position_ned
        if z > 0.0:
            self.state = replace(st, position_ned=(x, y, 0.0), velocity_ned=(0.0, 0.0, 0.0),
                                 angular_velocity_body=(0.0, 0.0, 0.0))


def adopt(session):
    """Switch the session's plant to f2 before the first tick. Refuses anything but a fresh v1 QuadrotorPlant at the
    origin, so it can never be applied twice or mid-run."""
    plant = session.plant
    if type(plant) is not QuadrotorPlant:
        raise RuntimeError(f"plant_floor f2: expected a v1 QuadrotorPlant, got {type(plant).__name__}")
    if plant.state.sim_time_s != 0.0 or tuple(plant.state.position_ned) != (0.0, 0.0, 0.0):
        raise RuntimeError("plant_floor f2: the plant has already been stepped")
    plant.__class__ = QuadrotorPlantFloor2
    return plant
