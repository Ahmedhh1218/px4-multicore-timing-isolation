#!/usr/bin/env python3
"""TASK-027 (post-Gazebo pivot): a minimal, deterministic, auditable
rigid-body quadrotor plant -- pure physics, no I/O, no MAVLink, no
clock. This module is intentionally bounded: it is NOT a
photorealistic or aerodynamically-validated flight simulator. It
exists to close a real physical-software loop against the real STM32
board with credible, reproducible evidence, not to make flight-quality
claims.

Explicit, honest simplifications (all deliberate, all stated here so
nobody mistakes this for more than it is):
  - Rigid body, 6 DOF, diagonal (principal-axis) inertia tensor.
  - Semi-implicit ("symplectic") Euler integration at a fixed step --
    a standard, simple, numerically stable, and fully deterministic
    choice for a bounded real-time step (a few ms); NOT a claim of
    high-order numerical accuracy.
  - Quaternion attitude kinematics (no gimbal-lock singularity), but
    NO wind, no ground effect, no blade-flapping, no motor spin-up
    lag beyond a single bounded first-order time constant, no battery
    voltage sag, no vibration.
  - Aerodynamic drag is a single linear-in-velocity term per axis
    (translational) and a single linear-in-rate term (rotational) --
    NOT a measured or literature-sourced drag polar, just enough to
    keep the plant numerically well-behaved and to give a controller
    something to damp against.
  - Per-rotor thrust/torque model is Thrust = CT * u^2, Torque_yaw =
    KM * Thrust, using this project's OWN real, already-flashed
    control-allocator geometry and coefficients (CA_ROTORx_PX/PY/KM/CT,
    src/modules/control_allocator/module.yaml defaults, this
    project's airframe file
    ROMFS/px4fmu_common/init.d/airframes/1001_rc_quad_x.hil) -- this
    keeps the plant physically CONSISTENT with what the board's own
    control allocator already assumes, rather than inventing an
    unrelated thrust curve.
  - Mass/inertia are NOT measured from a real vehicle (there is no
    real vehicle -- no motors, ESCs, servos, or propellers exist in
    this task at any point). They are representative, documented,
    order-of-magnitude values for a small (~250-450mm class)
    quadrotor, chosen only so PX4's own default multicopter rate/
    attitude-controller gains (tuned for that generic class of
    vehicle, unmodified by this project) see a plant in roughly the
    scale they expect -- not a claim of matching any specific real
    airframe.
  - Sensors are DETERMINISTIC functions of the true state -- no
    injected noise by default (see PlantConfig for the explicit,
    off-by-default, seeded-PRNG noise hook used only by specific
    fault-injection tests).

Source citations for the motor/torque model (verified against the
actual PX4-Autopilot checkout this project builds against, not
assumed):
  - src/modules/control_allocator/VehicleActuatorEffectiveness/
    ActuatorEffectivenessRotors.cpp:196-199:
        thrust = CT * u^2 * axis            (axis = (0,0,-1), FRD)
        moment = CT*u^2 * (position x axis) - CT*u^2 * KM * axis
    With axis=(0,0,-1): moment = CT*u^2 * (-PY, PX, 0) + (0, 0, CT*u^2*KM).
  - src/modules/control_allocator/module.yaml:211-223: CA_ROTOR{i}_KM
    docstring -- "positive value for a rotor with CCW rotation,
    negative value for a rotor with CW rotation", default 0.05.
    CA_ROTOR{i}_CT default 6.5 (dimensionless, this project's own
    control-allocator units, not real Newtons).
  - ROMFS/px4fmu_common/init.d/airframes/1001_rc_quad_x.hil (this
    project's own frozen, already-flashed airframe): CA_ROTOR_COUNT=4,
    ROTOR0 PX=1 PY=1 (front-right, KM default=+0.05, CCW), ROTOR1
    PX=-1 PY=-1 (rear-left, KM default=+0.05, CCW), ROTOR2 PX=1 PY=-1
    KM=-0.05 (front-left, CW), ROTOR3 PX=-1 PY=1 KM=-0.05 (rear-right,
    CW). HIL_ACT_FUNC1..4 = 101..104 (Motor1..Motor4).
  - src/lib/mixer_module/actuator_test.cpp:82:
    `motor_idx = function - OutputFunction::Motor1` -- confirms
    Motor1 (HIL_ACT_FUNC1=101) is output/controls[] index 0, so
    controls[0..3] = Rotor0..Rotor3 in the geometry above, in order.

Body frame: FRD (X forward, Y right, Z down). World frame: NED (X
north, Y east, Z down). Both the universal PX4/MAVLink convention,
not project-specific.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple

GRAVITY_MS2 = 9.80665  # standard gravity, CODATA/ISO 80000-3 -- not invented

# --- World Magnetic Model reference values for this plant's frozen
# HIL_GPS origin (gps_reading_ned_origin()'s own defaults below: lat=
# 47.3977508, lon=8.5455938, near Zurich Airport) -- TASK-027 SS56.
# NOT hand-tuned: computed by compiling and running PX4's OWN
# src/lib/world_magnetic_model/geo_mag_declination.cpp (the exact same
# lookup table EKF2's `updateWorldMagneticModel()` consults) against
# this origin, with only its one non-portable dependency
# (`math::constrain`, mathlib) stubbed to an equivalent inline clamp --
# no PX4 numerical logic was modified. These are PX4's own float32
# lookup outputs at full precision (rounded only by float32's own
# representable digits, not further truncated by hand) -- see docs/
# TASK-027_STM32_CLOSED_LOOP_PIL_ARCHITECTURE.md SS56 for the exact
# probe program and its output:
#   declination_deg=3.405605793  inclination_deg=63.157211304
#   strength_gauss=0.482387125
WMM_DECLINATION_RAD = math.radians(3.405605793)
WMM_INCLINATION_RAD = math.radians(63.157211304)
WMM_FIELD_STRENGTH_GAUSS = 0.482387125

# --- Real, source-verified control-allocator geometry for this project's
# frozen quad-X airframe (see module docstring for citations). ---
NUM_ROTORS = 4


@dataclass(frozen=True)
class RotorSpec:
    position_x: float  # body-frame, arbitrary units matching CA_ROTORx_PX/PY (arm-length-normalized)
    position_y: float
    km: float           # yaw moment coefficient: torque_z = CT * u^2 * km
    ct: float            # thrust coefficient: thrust = CT * u^2 (u in [0, 1])


# Index order matches HIL_ACTUATOR_CONTROLS.controls[0..3] exactly
# (Motor1..Motor4 -> Rotor0..Rotor3), per the module docstring's source trace.
QUAD_X_ROTORS: Tuple[RotorSpec, ...] = (
    RotorSpec(position_x=1.0, position_y=1.0, km=0.05, ct=6.5),    # Rotor0: front-right, CCW
    RotorSpec(position_x=-1.0, position_y=-1.0, km=0.05, ct=6.5),  # Rotor1: rear-left, CCW
    RotorSpec(position_x=1.0, position_y=-1.0, km=-0.05, ct=6.5),  # Rotor2: front-left, CW
    RotorSpec(position_x=-1.0, position_y=1.0, km=-0.05, ct=6.5),  # Rotor3: rear-right, CW
)

# The CA_ROTORx_PX/PY parameters are dimensionless (control-allocator's own
# internal units); ARM_LENGTH_M converts them to a physical moment arm for
# THIS plant's own torque computation (thrust force x arm length), a scale
# choice this plant makes (see PlantConfig docstring), not a control
# allocator parameter.


@dataclass(frozen=True)
class PlantConfig:
    """All physically-meaningful constants this plant uses, in one place,
    with every non-obvious value's justification given inline. Nothing
    here is read from the board -- these are HOST-side plant parameters
    only; the board never sees or controls them."""

    mass_kg: float = 1.0
    # Diagonal inertia (kg*m^2), representative of a symmetric small
    # quadrotor with most mass near the center -- NOT measured.
    inertia_xx: float = 0.02
    inertia_yy: float = 0.02
    inertia_zz: float = 0.035  # higher about yaw axis: motors/arms contribute more here
    arm_length_m: float = 0.15  # motor-to-CG distance; converts RotorSpec position (+-1) to meters
    # Thrust scale: converts the control allocator's own dimensionless
    # "Thrust = CT*u^2" into a physical force in Newtons, chosen so that
    # four motors at hover-equilibrium throttle produce ~mass*gravity of
    # total thrust for a 1.0kg vehicle -- i.e. picked to make the plant
    # hoverable, not measured from a real motor/prop.
    thrust_scale_n_per_ct_unit: float = 0.62
    # Linear drag coefficients (1/s, i.e. F_drag = -k*v*mass): a bounded
    # damping term, not a measured drag polar.
    linear_drag_per_s: float = 0.25
    angular_drag_per_s: float = 0.15
    # First-order actuator (motor+ESC) lag time constant, seconds --
    # bounded, deterministic, not a characterized real motor.
    actuator_tau_s: float = 0.03
    # Optional deterministic noise (accel/gyro OFF by default -- see
    # module docstring). `sensor_noise_seed` defaults to a FIXED,
    # documented integer (not None) so a plain `PlantConfig()` -- the
    # construction every caller in this project already uses,
    # including `run_hil_plant.py` -- gets a deterministic RNG stream
    # without requiring every call site to remember to pass one. This
    # does NOT, by itself, add accel/gyro noise: `_noise()` still
    # returns exactly 0.0 whenever the requested std is <= 0.0,
    # regardless of whether the RNG object exists (see
    # test_accel_gyro_output_unchanged_by_mag_noise_addition below) --
    # it only enables `mag_noise_std_gauss` (see TASK-027 SS59) to take
    # effect by default, since real hardware sessions need it to avoid
    # PX4's own DataValidator stale-data trip (see that field's own
    # docstring below).
    sensor_noise_seed: Optional[int] = 20260913  # arbitrary fixed constant (this task's own date), not tuned; pass None to disable the RNG entirely
    accel_noise_std_ms2: float = 0.0
    gyro_noise_std_rads: float = 0.0
    # TASK-027 SS59: standard deviation (gauss) of zero-mean Gaussian
    # noise added to EACH body-frame axis of magnetometer_reading_gauss
    # ()'s output. Nonzero by default (unlike accel/gyro above) -- see
    # that method's own docstring for the full derivation and why a
    # noiseless magnetometer reading is a genuine defect on real
    # hardware, not just a simplification. Set to 0.0 to reproduce the
    # historical (pre-fix) noiseless behavior for regression testing.
    mag_noise_std_gauss: float = 0.001


def _quat_normalize(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return (w / n, x / n, y / n, z / n)


def quat_to_dcm_body_to_world(q: Tuple[float, float, float, float]):
    """Rotation matrix R such that v_world = R @ v_body, for quaternion
    (w, x, y, z), standard Hamilton convention (matches PX4's own
    matrix::Quatf/Dcmf)."""
    w, x, y, z = q
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def _mat_vec(m, v):
    return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))


def _mat_transpose(m):
    return tuple(tuple(m[j][i] for j in range(3)) for i in range(3))


def _vec_add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def _vec_sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def _vec_scale(a, s):
    return tuple(a[i] * s for i in range(3))


def _vec_cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


@dataclass
class RigidBodyState:
    """World-frame position/velocity (NED, meters, m/s), body-frame
    angular velocity (rad/s), and body-to-world attitude quaternion
    (w, x, y, z). Starts level, at rest, at the NED origin."""
    position_ned: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    velocity_ned: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    angular_velocity_body: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    attitude_q_wxyz: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    # First-order-lagged actuator state, one per rotor, in [0, 1].
    rotor_speed_u: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    sim_time_s: float = 0.0


class QuadrotorPlant:
    """Deterministic, bounded rigid-body quadrotor. step() is the only
    state-mutating entry point; every sensor synthesis method is a pure
    function of the CURRENT state, callable any number of times without
    side effects -- deterministic replay only requires replaying the
    same (dt, motor_commands) sequence from the same initial state."""

    def __init__(self, config: Optional[PlantConfig] = None,
                 rotors: Sequence[RotorSpec] = QUAD_X_ROTORS,
                 initial_state: Optional[RigidBodyState] = None):
        self.config = config or PlantConfig()
        self.rotors = tuple(rotors)
        if len(self.rotors) != NUM_ROTORS:
            raise ValueError(f"expected {NUM_ROTORS} rotors, got {len(self.rotors)}")
        self.state = initial_state or RigidBodyState()
        self._rng = None
        self._mag_rng = None
        if self.config.sensor_noise_seed is not None:
            import random
            self._rng = random.Random(self.config.sensor_noise_seed)
            # TASK-027 SS59: a SEPARATE, independently-seeded stream for
            # magnetometer noise -- if this drew from the SAME self._rng
            # as accel/gyro, every extra draw consumed here would shift
            # which random numbers accel_reading()/gyro_reading() see on
            # their OWN next call, silently changing their replay
            # sequence the moment mag noise was added. The derived seed
            # (base+1) keeps this fully deterministic from the single
            # `sensor_noise_seed` config knob while guaranteeing the two
            # streams are never the same object.
            self._mag_rng = random.Random(self.config.sensor_noise_seed + 1)

    def step(self, dt_s: float, motor_commands: Sequence[float]) -> None:
        """Advance the plant by exactly dt_s (must be > 0), given four
        commanded rotor throttles in [0, 1] (values outside are clamped
        -- "bounded actuator behavior"). motor_commands[i] corresponds
        to self.rotors[i] (Rotor0..Rotor3, i.e. HIL_ACTUATOR_CONTROLS
        controls[0..3])."""
        if dt_s <= 0:
            raise ValueError(f"dt_s must be > 0, got {dt_s}")
        if len(motor_commands) != NUM_ROTORS:
            raise ValueError(f"expected {NUM_ROTORS} motor commands, got {len(motor_commands)}")

        cfg = self.config
        clamped = tuple(min(1.0, max(0.0, float(c))) for c in motor_commands)

        # Bounded first-order actuator lag (deliberately simple -- see
        # module docstring): u_next = u + (cmd - u) * (1 - exp(-dt/tau)),
        # exact solution of a first-order ODE over the fixed step, so
        # this stays numerically stable at any dt/tau ratio.
        tau = max(cfg.actuator_tau_s, 1e-6)
        alpha = 1.0 - math.exp(-dt_s / tau)
        new_u = tuple(u + (c - u) * alpha for u, c in zip(self.state.rotor_speed_u, clamped))

        # --- Forces and moments, body frame (FRD), from the REAL
        # control-allocator thrust/torque model (see module docstring). ---
        total_thrust_body = (0.0, 0.0, 0.0)
        total_moment_body = (0.0, 0.0, 0.0)
        for rotor, u in zip(self.rotors, new_u):
            thrust_mag = rotor.ct * u * u * cfg.thrust_scale_n_per_ct_unit
            thrust_body = (0.0, 0.0, -thrust_mag)  # axis = (0,0,-1): thrust is "up" (=-Z, FRD)
            position_m = (rotor.position_x * cfg.arm_length_m, rotor.position_y * cfg.arm_length_m, 0.0)
            # moment = position x thrust - ct*u^2*km*axis (axis=(0,0,-1))
            moment = _vec_sub(_vec_cross(position_m, thrust_body),
                              (0.0, 0.0, -rotor.ct * u * u * rotor.km * cfg.thrust_scale_n_per_ct_unit))
            total_thrust_body = _vec_add(total_thrust_body, thrust_body)
            total_moment_body = _vec_add(total_moment_body, moment)

        # Rotational drag (bounded, linear -- see module docstring).
        total_moment_body = _vec_sub(
            total_moment_body, _vec_scale(self.state.angular_velocity_body, cfg.angular_drag_per_s))

        dcm_b2w = quat_to_dcm_body_to_world(self.state.attitude_q_wxyz)
        thrust_world = _mat_vec(dcm_b2w, total_thrust_body)

        gravity_world = (0.0, 0.0, GRAVITY_MS2)  # NED: +Z is down, so gravity is +Z
        drag_world = _vec_scale(self.state.velocity_ned, -cfg.linear_drag_per_s)
        accel_world = _vec_add(_vec_add(_vec_scale(thrust_world, 1.0 / cfg.mass_kg), gravity_world), drag_world)

        # --- Ground contact (deliberately minimal -- see module
        # docstring): the ground is modeled as a perfectly rigid,
        # infinite-friction plane at NED Z=0 (altitude 0). While the
        # vehicle is at or below ground level AND commanded thrust does
        # not exceed what's needed to overcome gravity+drag (accel_world
        # Z-component would be >= 0, i.e. net downward/zero in NED), the
        # vehicle is fully static: position/velocity/attitude/angular
        # velocity all hold, exactly as a real board resting on a bench
        # would -- NOT a physically resolved contact/friction solve.
        # This matters concretely: without it, an UNARMED plant (zero
        # commanded thrust) would free-fall indefinitely, which is
        # nonsensical for a 300s unarmed qualification run and would
        # falsify the very "board sitting still" baseline that run is
        # supposed to represent. Motor spin-up (rotor_speed_u) and
        # sim_time still advance while grounded -- only translation/
        # rotation are held.
        altitude_m = -self.state.position_ned[2]
        grounded = altitude_m <= 1e-6 and accel_world[2] >= 0.0
        if grounded:
            self.state = RigidBodyState(
                position_ned=(self.state.position_ned[0], self.state.position_ned[1], 0.0),
                velocity_ned=(0.0, 0.0, 0.0),
                angular_velocity_body=(0.0, 0.0, 0.0),
                attitude_q_wxyz=self.state.attitude_q_wxyz,
                rotor_speed_u=new_u,
                sim_time_s=self.state.sim_time_s + dt_s,
            )
            return

        # Semi-implicit Euler: update velocity/rate first, THEN position/
        # attitude using the NEW velocity/rate (see module docstring).
        new_velocity = _vec_add(self.state.velocity_ned, _vec_scale(accel_world, dt_s))
        new_position = _vec_add(self.state.position_ned, _vec_scale(new_velocity, dt_s))

        inertia_diag = (cfg.inertia_xx, cfg.inertia_yy, cfg.inertia_zz)
        omega = self.state.angular_velocity_body
        # Euler's rigid-body rotation equation: I*wdot = M - w x (I*w)
        i_omega = tuple(inertia_diag[i] * omega[i] for i in range(3))
        gyroscopic = _vec_cross(omega, i_omega)
        angular_accel = tuple((total_moment_body[i] - gyroscopic[i]) / inertia_diag[i] for i in range(3))
        new_omega = _vec_add(omega, _vec_scale(angular_accel, dt_s))

        # Quaternion kinematics: qdot = 0.5 * q (x) [0, omega], integrated
        # with the NEW angular velocity (semi-implicit), then renormalized
        # every step (a fixed-step integrator accumulates norm drift
        # otherwise -- cheap and exact to correct).
        w, x, y, z = self.state.attitude_q_wxyz
        wx, wy, wz = new_omega
        dq = (
            0.5 * (-x * wx - y * wy - z * wz),
            0.5 * (w * wx + y * wz - z * wy),
            0.5 * (w * wy - x * wz + z * wx),
            0.5 * (w * wz + x * wy - y * wx),
        )
        new_q = _quat_normalize(tuple(self.state.attitude_q_wxyz[i] + dq[i] * dt_s for i in range(4)))

        self.state = RigidBodyState(
            position_ned=new_position,
            velocity_ned=new_velocity,
            angular_velocity_body=new_omega,
            attitude_q_wxyz=new_q,
            rotor_speed_u=new_u,
            sim_time_s=self.state.sim_time_s + dt_s,
        )

    # --- Deterministic sensor synthesis (pure functions of self.state) ---

    def _noise(self, std: float) -> float:
        if self._rng is None or std <= 0.0:
            return 0.0
        return self._rng.gauss(0.0, std)

    def _mag_noise(self, std: float) -> float:
        """Same contract as _noise() (0.0 whenever disabled), but reads
        from the dedicated `_mag_rng` stream -- see __init__'s own
        comment for why this must not share `_rng` with accel/gyro."""
        if self._mag_rng is None or std <= 0.0:
            return 0.0
        return self._mag_rng.gauss(0.0, std)

    def imu_reading(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        """Returns (accel_body_ms2, gyro_body_rads) exactly as a real
        IMU would report them: the accelerometer measures SPECIFIC
        FORCE (proper acceleration), NOT coordinate acceleration --
        gravity itself is not directly measurable. In this body frame
        (FRD, Z down) a level, stationary, ground-supported vehicle
        reads accel ~= (0, 0, -g): the ground's upward reaction force
        shows up as a negative-Z (i.e. "up") specific force, matching
        the standard PX4/ArduPilot sign convention. A freely
        accelerating (non-grounded) vehicle reads the net thrust+drag
        specific force instead, with gravity's own contribution
        correctly absent (a body in pure freefall reads ~0, which is
        real physics, not a bug)."""
        cfg = self.config
        dcm_w2b = _mat_transpose(quat_to_dcm_body_to_world(self.state.attitude_q_wxyz))
        altitude_m = -self.state.position_ned[2]
        if altitude_m <= 1e-6 and self.state.velocity_ned == (0.0, 0.0, 0.0):
            # Grounded (see step()'s ground-contact model): the ground
            # reaction force exactly cancels gravity, regardless of
            # commanded thrust, as long as step() judged it insufficient
            # to lift off -- consistent with a real board at rest.
            specific_force_body = (0.0, 0.0, -GRAVITY_MS2)
        else:
            # Recompute the same force model as step() to get instantaneous
            # true specific force at the CURRENT state (no re-integration).
            total_thrust_body = (0.0, 0.0, 0.0)
            for rotor, u in zip(self.rotors, self.state.rotor_speed_u):
                thrust_mag = rotor.ct * u * u * cfg.thrust_scale_n_per_ct_unit
                total_thrust_body = _vec_add(total_thrust_body, (0.0, 0.0, -thrust_mag))
            dcm_b2w = quat_to_dcm_body_to_world(self.state.attitude_q_wxyz)
            thrust_world = _mat_vec(dcm_b2w, total_thrust_body)
            drag_world = _vec_scale(self.state.velocity_ned, -cfg.linear_drag_per_s)
            specific_force_world = _vec_add(_vec_scale(thrust_world, 1.0 / cfg.mass_kg), drag_world)
            specific_force_body = _mat_vec(dcm_w2b, specific_force_world)
        accel = tuple(specific_force_body[i] + self._noise(cfg.accel_noise_std_ms2) for i in range(3))
        gyro = tuple(self.state.angular_velocity_body[i] + self._noise(cfg.gyro_noise_std_rads) for i in range(3))
        return accel, gyro

    def magnetometer_reading_gauss(self, declination_rad: float = WMM_DECLINATION_RAD,
                                    inclination_rad: float = WMM_INCLINATION_RAD,
                                    field_strength_gauss: float = WMM_FIELD_STRENGTH_GAUSS
                                    ) -> Tuple[float, float, float]:
        """A single uniform world (NED)-frame field, rotated into the
        current body frame. No hard/soft-iron distortion modeled.

        TASK-027 SS56 fix: the previous version of this function used a
        ZERO-INCLINATION field (`field_world[2] = 0.0`, i.e. purely
        horizontal) with a generic round ~0.5 gauss magnitude and zero
        declination -- an admitted simplification, but a real physics
        defect against this plant's own frozen HIL_GPS origin
        (gps_reading_ned_origin()'s default lat=47.3977508,
        lon=8.5455938, near Zurich): the real inclination there is
        ~63 degrees (mostly DOWN, not horizontal). This defect is
        fixed here regardless of whether it is THE cause of yaw_align
        never becoming true on real hardware -- it is not: live
        testing this session found the board's own `EKF2_MAG_CHECK`
        parameter = 1 (STRENGTH bit only; the INCLINATION bit, value
        2, is not set), and PX4's own `checkMagField()`
        (aid_sources/magnetometer/mag_control.cpp) only runs its
        inclination comparison against a World Magnetic Model
        reference at all when that bit is set -- so this specific
        defect was never actually exercised by the live check, and a
        bounded confirmation run with this exact fix in place still
        showed `_control_status.flags.mag` staying false throughout
        120s. This fix is justified on its own terms (the simulated
        sensor should present physically realistic data for its
        stated location, independent of which EKF checks happen to be
        enabled), not as a proven resolution of yaw_align -- see docs/
        TASK-027_STM32_CLOSED_LOOP_PIL_ARCHITECTURE.md SS56 for the
        full live-testing evidence chain and the still-unidentified
        remaining blocker in `controlMagFusion()`'s own
        `starting_conditions_passing` chain. Default parameters are no
        longer invented -- they are PX4's OWN
        `get_mag_declination_degrees()`/`get_mag_inclination_degrees()`/
        `get_mag_strength_gauss()` (src/lib/world_magnetic_model/
        geo_mag_declination.cpp, the SAME lookup table EKF2 itself
        would consult) float32 lookup output, at full precision (not
        further hand-rounded), for this frozen origin
        (WMM_DECLINATION_RAD/WMM_INCLINATION_RAD/
        WMM_FIELD_STRENGTH_GAUSS module constants below), not hand-
        tuned to pass any specific check.

        NED convention: north component = strength*cos(declination)*
        cos(inclination), east component = strength*sin(declination)*
        cos(inclination), down component = strength*sin(inclination)
        (positive inclination = field points INTO the ground, the
        standard convention in the northern hemisphere and the same
        one `EKF2::updateWorldMagneticModel()`
        (aid_sources/magnetometer/mag_control.cpp) uses to build its
        own `_wmm_earth_field_gauss` reference vector).

        TASK-027 SS59 fix: this function used to return a PERFECTLY
        noiseless value -- at the constant attitude this board's own
        sessions are always at (unarmed, stationary, per the driving
        instruction's own requirement across every session this task
        has run), that means bit-IDENTICAL output call after call.
        Real hardware testing (SS58) found this is a genuine defect,
        not just a simplification: PX4's own `DataValidator`
        (src/modules/sensors/data_validator/DataValidator.cpp) flags a
        sensor `ERROR_FLAG_STALE_DATA` once `_value_equal_count`
        exceeds `VehicleMagnetometer.cpp:56`'s own
        `set_equal_value_threshold(1000)` -- reached in well under this
        session's own 15s settle window at this board's own observed
        ~60-135Hz voter-feed rate -- and that flag, once latched, never
        clears while the value keeps repeating (`DataValidator.cpp`'s
        own `_error_mask` only resets on a fully clean pass), which is
        exactly why `vehicle_magnetometer` was proven (SS58) to never
        publish on real hardware. `imu_reading()` already avoids this
        exact problem for accel/gyro via `self._noise(std)`;
        `magnetometer_reading_gauss()` never had an equivalent term.

        Default noise standard deviation (`PlantConfig.mag_noise_std_
        gauss`, applied per body-frame axis, AFTER the NED-to-body
        rotation below -- i.e. in the same frame and at the same stage
        a real magnetometer's own output noise would appear) is 0.001
        gauss (1 milligauss), source-derived, not chosen merely to
        pass the validator:
          - Exceeds `DataValidator.cpp`'s own per-axis equality
            resolution (`fabsf(_value[i] - val[i]) < 0.000001f`, i.e.
            1 microgauss) by 3 orders of magnitude. SS59 independent
            review: a Gaussian draw cannot be given an ABSOLUTE
            guarantee of never landing within 1 microgauss of the
            previous sample (a probabilistic claim, not a
            deterministic one) -- but at this std, a single axis
            comparison has only a ~0.056% chance of doing so
            (`2*Phi(0.5*1e-6/0.001) - 1`), and PX4's own stale-data
            check additionally requires this to happen on ALL 3 axes,
            in the SAME direction, for ~334 CONSECUTIVE samples in a
            row before it would ever trip (`DataValidator.cpp:67-95`'s
            own single, cross-axis, reset-on-any-mismatch counter,
            compared against `VehicleMagnetometer.cpp:56`'s threshold
            of 1000) -- a vanishingly small joint probability, not
            "impossible." `test_hil_plant_dynamics.py`'s own validator-
            faithful regression test (not simple tuple equality --
            see that test's own comment for why the distinction
            matters) checks this exact PX4 mechanism directly, at
            MAVLink float32 precision, rather than relying on this
            probability argument alone.
          - Comfortably BELOW `EKF2_MAG_NOISE`'s own default (0.05
            gauss, `src/modules/ekf2/params_magnetometer.yaml`) --
            PX4's own assumed magnetometer measurement noise for
            fusion's innovation-variance calculation (`R_MAG` in
            `controlMagFusion()`) is 50x larger than what this plant
            actually injects, so this noise cannot itself inflate the
            innovation test ratio past `EKF2_MAG_GATE`'s own default
            3-sigma bound, and stays far inside `EKF2_MAG_CHK_STR`'s
            own default 0.2 gauss field-strength tolerance.
          - Physically plausible: ST's own LIS3MDL 3-axis magnetometer
            datasheet (a real, commonly-used part) specifies an RMS
            noise floor of roughly 3.2-4.1 milligauss at its own
            output data rates -- this plant's own 1 milligauss default
            std is within that same order of magnitude (a real sensor
            would not read perfectly noiselessly, and would not be
            noisier than this by a large factor either).
        Explicitly configurable (`PlantConfig.mag_noise_std_gauss`);
        set to 0.0 to reproduce the historical (pre-fix) noiseless
        behavior, e.g. for the regression test that reproduces the
        original STALE/TOUT failure fixture.
        """
        horizontal_gauss = field_strength_gauss * math.cos(inclination_rad)
        field_world = (horizontal_gauss * math.cos(declination_rad),
                        horizontal_gauss * math.sin(declination_rad),
                        field_strength_gauss * math.sin(inclination_rad))
        dcm_w2b = _mat_transpose(quat_to_dcm_body_to_world(self.state.attitude_q_wxyz))
        field_body = _mat_vec(dcm_w2b, field_world)
        std = self.config.mag_noise_std_gauss
        return tuple(field_body[i] + self._mag_noise(std) for i in range(3))

    def baro_reading_hpa(self, qnh_hpa: float = 1013.25,
                          sea_level_temp_k: float = 288.15) -> Tuple[float, float]:
        """Returns (abs_pressure_hpa, temperature_degc) from the ISA
        (International Standard Atmosphere) troposphere barometric
        formula -- a standard textbook model, not invented:
        P = P0 * (1 - L*h/T0)^(g*M/(R*L)), L=0.0065 K/m, M=0.0289644
        kg/mol, R=8.31446 J/(mol*K). Altitude is -position_ned[2]
        (NED: +Z is down, so altitude above the origin is -Z)."""
        altitude_m = -self.state.position_ned[2]
        lapse_rate = 0.0065
        molar_mass = 0.0289644
        gas_constant = 8.31446
        exponent = GRAVITY_MS2 * molar_mass / (gas_constant * lapse_rate)
        base = max(1e-6, 1.0 - lapse_rate * altitude_m / sea_level_temp_k)
        pressure_hpa = qnh_hpa * (base ** exponent)
        temperature_k = sea_level_temp_k - lapse_rate * altitude_m
        return pressure_hpa, temperature_k - 273.15

    def gps_reading_ned_origin(self, origin_lat_deg: float = 47.3977508,
                                origin_lon_deg: float = 8.5455938
                                ) -> Tuple[float, float, float, Tuple[float, float, float]]:
        """Projects the plant's NED position onto a local-tangent-plane
        approximation around `origin_lat_deg`/`origin_lon_deg` (default:
        a fixed, arbitrary, publicly-known map reference point used
        elsewhere in the PX4 ecosystem as a default home position --
        not this project's real location, and not meant to be; only a
        deterministic, reproducible coordinate anchor is required for a
        bounded closed-loop demonstration). Returns
        (lat_deg, lon_deg, alt_m_msl, (vn, ve, vd)_m_s). A flat-Earth
        approximation (valid for the meter-scale excursions this
        bounded plant ever produces) -- not a geodesic/WGS84 solve."""
        earth_radius_m = 6371000.0
        north_m, east_m, down_m = self.state.position_ned
        lat_deg = origin_lat_deg + math.degrees(north_m / earth_radius_m)
        lon_deg = origin_lon_deg + math.degrees(
            east_m / (earth_radius_m * math.cos(math.radians(origin_lat_deg))))
        alt_m_msl = -down_m
        return lat_deg, lon_deg, alt_m_msl, self.state.velocity_ned
