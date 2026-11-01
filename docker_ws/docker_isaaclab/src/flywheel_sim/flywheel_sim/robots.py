"""Isaac Lab config of the flywheel robot: a reaction-wheel inverted pendulum.

Files are in robot_file/fly_wheel (mounted at /workspace/robot_file): flywheel.usd is built once by
``scripts/build_flywheel_usd.py`` from the part USDs. The base stands on the rounded tip of its foot, 62.4 mm below
the part origin, and tips over about X (its foot is a 43 mm line along X, so it cannot fall about Y); the wheel
spins about X on the joint ``wheel`` at the origin, and its reaction torque balances the base. Fallen, the base
rests on a side corner at about 45 deg.
"""

import os

from isaaclab_newton.sim.schemas import NewtonArticulationCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg

import isaaclab.sim as sim_utils
from isaaclab.actuators import DCMotorCfg
from isaaclab.assets.articulation import ArticulationCfg

FLYWHEEL_DIR = os.environ.get("FLYWHEEL_DIR", "/workspace/robot_file/fly_wheel")

# tip of the foot below the part origin [m] (lowest point of the base collider)
FOOT_DEPTH = 0.06235

# wheel motor — identified on the real rig 2026-11-02 (skunk-mimic sysid/flywheel/, fit_result.json in
# robot_file/fly_wheel/; final structure-matched fit: firmware trapezoid profile reproduced in the
# model, measured torque as a third residual sensor; rollout rms 7-16 mrad). Earlier much-smaller
# torque-limit figures (0.38, 1.29 N m) were artifacts of a 2 A bench-supply CC limit and of the
# firmware acceleration limiter — the real clamp is the 15 A q-current limit x 0.85 N m/A output
# torque constant. Remaining known unmodeled effects: current-loop lag against back-EMF at >10 Hz
# and low-speed friction detail — cover with domain randomization, not tighter constants.
WHEEL_MAX_TORQUE = 12.75  # [N m]   current clamp 15 A x 0.85 N m/A (8.2 N m demonstrated in-run)
WHEEL_STALL_TORQUE = 20.0  # [N m]  electrical stall (shapes the DCMotor line only near no-load speed)
WHEEL_NO_LOAD_SPEED = 30.0  # [rad/s] (firmware velocity_limit is 33)
WHEEL_ARMATURE = 1.5e-3  # [kg m^2]  rotor x gear^2 (fit spread 1.4e-3..1.9e-3 — randomize)
WHEEL_FRICTION = 0.15  # [N m]       Coulomb (fit spread 0.10..0.18 — randomize)
WHEEL_VISCOUS = 0.005  # [N m s/rad] viscous
# position-loop PD at the output shaft for sim replay (firmware design values; identification is
# consistent with them within the current-loop-lag uncertainty):
WHEEL_KP = 30.0  # [N m/rad]
WHEEL_KD = 0.2  # [N m s/rad]

FLYWHEEL_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=f"{FLYWHEEL_DIR}/flywheel.usd",
        activate_contact_sensors=False,
        articulation_props=[
            # base and wheel overlap at the hub and are joint-connected
            PhysxArticulationCfg(enabled_self_collisions=False),
            NewtonArticulationCfg(self_collision_enabled=False),
        ],
    ),
    init_state=ArticulationCfg.InitialStateCfg(pos=(0.0, 0.0, FOOT_DEPTH), joint_pos={"wheel": 0.0}),
    actuators={
        # torque control (no PD): the DC motor model cuts the torque linearly to 0 at the no-load speed
        "wheel": DCMotorCfg(
            joint_names_expr=["wheel"],
            stiffness=0.0,
            damping=0.0,
            saturation_effort=WHEEL_STALL_TORQUE,
            actuator_effort_limit=WHEEL_MAX_TORQUE,
            actuator_velocity_limit=WHEEL_NO_LOAD_SPEED,
            armature=WHEEL_ARMATURE,
            friction=WHEEL_FRICTION,
            viscous_friction=WHEEL_VISCOUS,
        ),
    },
)
"""Flywheel robot: base free on the floor (z = 0), wheel joint about X at the base origin, driven by torque."""
