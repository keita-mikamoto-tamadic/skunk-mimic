"""Isaac Lab configs for RSARM and its table.

Where the USDs come from, and the joint axes: rsarm_sim.md「ロボットとテーブル」.
"""

import os

from isaaclab_newton.sim.schemas import NewtonArticulationCfg
from isaaclab_physx.sim.schemas import PhysxArticulationCfg

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import AssetBaseCfg, RigidObjectCfg
from isaaclab.assets.articulation import ArticulationCfg

RSARM_DIR = os.environ.get("RSARM_DIR", "/workspace/robot_file/rsarm_v0")

RSARM_CFG = ArticulationCfg(
    spawn=sim_utils.UsdFileCfg(
        usd_path=f"{RSARM_DIR}/rsarm.usd",
        activate_contact_sensors=False,
        articulation_props=[
            # adjacent links touch at the joints; collisions with the table stay enabled
            PhysxArticulationCfg(enabled_self_collisions=False),
            NewtonArticulationCfg(self_collision_enabled=False),
        ],
    ),
    init_state=ArticulationCfg.InitialStateCfg(
        # tcp at (0.03, -0.105) at the working height, table top + 25 mm (z = -0.265): the joint angles
        # rsarm_controller's position IK (frame_ik) reaches going there in a straight line from the pose before,
        # (-0.051, 0, 0, -1.182), tcp (0.199, -0.045). Same values as robot_config/rsarm_v0.json initial_position.
        joint_pos={"shoulder_pitch": 0.715, "shoulder_roll": -0.133, "shoulder_yaw": -0.179, "elbow_pitch": -1.637},
    ),
    actuators={
        # placeholders until the motor specs are known (links 0.12-0.76 kg, gravity torque < ~1 N m)
        "arm": ImplicitActuatorCfg(
            joint_names_expr=[".*"],
            stiffness=50.0,
            damping=2.0,
            joint_effort_limit=5.0,
            joint_velocity_limit=3.0,
        ),
    },
)
"""RSARM: A000 fixed to the world, A100..A400 serial (pitch, roll, yaw, pitch)."""

TABLE_CFG = AssetBaseCfg(
    spawn=sim_utils.UsdFileCfg(usd_path=f"{RSARM_DIR}/table.usd", scale=(1e-3, 1e-3, 1e-3)),  # mm -> m
    init_state=AssetBaseCfg.InitialStateCfg(pos=(0.0, 0.148, -0.290)),  # "World X,Y,Z" of frame_base.csv
)
"""Static table (colliders without rigid bodies), placed in the same frame as RSARM."""

# top face of the table plate at the blue box (its collider Cube too) [m]
TABLE_TOP_Z = -0.290
# edge of the real box: the AprilCube of robot_file/target_cube (config.json box_dims, 53.33 mm)
BLUE_BOX_SIZE = 0.05333
BLUE_BOX_MASS = 0.0333  # the real box, weighed [kg]

BLUE_BOX_CFG = RigidObjectCfg(
    prim_path="{ENV_REGEX_NS}/BlueBox",
    spawn=sim_utils.CuboidCfg(
        size=(BLUE_BOX_SIZE,) * 3,
        rigid_props=sim_utils.UsdPhysicsRigidBodyCfg(),
        collision_props=sim_utils.UsdPhysicsCollisionCfg(),
        mass_props=sim_utils.MassCfg(mass=BLUE_BOX_MASS),
        physics_material=sim_utils.RigidBodyMaterialCfg(static_friction=0.8, dynamic_friction=0.8),
        visual_material=sim_utils.PreviewSurfaceCfg(diffuse_color=(0.05, 0.2, 0.8)),
    ),
    init_state=RigidObjectCfg.InitialStateCfg(pos=(0.2, -0.05, TABLE_TOP_Z + BLUE_BOX_SIZE / 2)),
)
"""Blue cube (the real AprilCube's size) resting on the table at x = 200 mm, y = -50 mm (robot frame)."""
