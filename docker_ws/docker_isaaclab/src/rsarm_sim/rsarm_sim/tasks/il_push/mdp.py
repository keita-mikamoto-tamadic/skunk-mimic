"""MDP of the imitation-learning push task: the push task's scene and action (tasks/push) seen through the
observation of the real robot's demos (the push task of the repo's shared definitions, src/python/lib/il/tasks/
push.py), so that a policy cloned from real demos runs here unchanged.

No goal in the observation: every demo ends at the same place (GOAL_XY), which the success term checks.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import TYPE_CHECKING

import torch

from isaaclab.envs import mdp
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ManagerTermBase
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass

from rsarm_sim.robots import BLUE_BOX_SIZE, TABLE_TOP_Z
from rsarm_sim.tasks.push import mdp as push

from . import shared  # noqa: F401  (lib.il on the path)
from lib.il.tasks import push as il_task

# the task as the real robot's pipeline defines it: observation terms (and their order), where the demos end and
# where their boxes start
OBS_TERMS = il_task.TASK.obs_terms
GOAL_XY, START_X, START_Y = il_task.GOAL_XY, il_task.START_X, il_task.START_Y

if TYPE_CHECKING:
    from isaaclab.envs import ManagerBasedRLEnv
    from isaaclab.managers import TerminationTermCfg

# success: the box center within this of GOAL_XY (the demos end within 17 mm of it) and still, for this long
SUCCESS_RADIUS = 0.03
SUCCESS_STEPS = 25
# box spawn: clear of the goal and of the tcp's start (the cube's half diagonal + the tcp sphere + margin) [m]
SPAWN_MIN_GOAL_DISTANCE = 0.07
SPAWN_MIN_TCP_DISTANCE = BLUE_BOX_SIZE / 2 * 2**0.5 + push.TCP_RADIUS + 0.005
TCP_START_XY = (0.199, -0.045)  # tcp of the default pose


# ---- observations (the terms of OBS_TERMS not already in tasks/push) ------------------------------------------------


def box_xy(env: ManagerBasedRLEnv) -> torch.Tensor:
    return push.box_pos_b(env)[:, :2]


def box_yaw4(env: ManagerBasedRLEnv) -> torch.Tensor:
    """cos(4 yaw), sin(4 yaw) of the box about the robot's z (the box lies flat on the table)."""
    x, y, z, w = push.box_quat_b(env).unbind(dim=-1)
    yaw = torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return torch.stack([torch.cos(4 * yaw), torch.sin(4 * yaw)], dim=-1)


@configclass
class ObservationsCfg:

    @configclass
    class PolicyCfg(ObsGroup):
        # the order of OBS_TERMS (checked below)
        joint_pos = ObsTerm(func=mdp.joint_pos_rel)
        joint_vel = ObsTerm(func=mdp.joint_vel_rel)
        arm_target = ObsTerm(func=push.arm_target_rel)
        tcp_pos = ObsTerm(func=push.tcp_pos_b)
        tcp_goal = ObsTerm(func=push.tcp_goal_offset)
        box_xy = ObsTerm(func=box_xy)
        box_yaw4 = ObsTerm(func=box_yaw4)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


_fields = [name for name in vars(ObservationsCfg.PolicyCfg()) if name in OBS_TERMS]
assert _fields == list(OBS_TERMS), f"observation order {_fields} != the task's {list(OBS_TERMS)}"


# ---- events ---------------------------------------------------------------------------------------------------------


def reset_box_like_demos(
    env: ManagerBasedRLEnv,
    env_ids: torch.Tensor | slice | None,
    starts: list[tuple[float, float]] | None = None,
    jitter: float = 0.02,
    tries: int = 32,
) -> None:
    """Place the box where the demos start, any yaw, at rest, clear of the goal and of the tcp: anywhere in
    START_X x START_Y, or with ``starts`` (box xy of recorded demos) within ``jitter`` [m] of one of them (the
    demos do not cover the whole rectangle). An env whose every try fails (practically never) keeps the default."""
    ids = torch.arange(env.num_envs, device=env.device)
    if isinstance(env_ids, slice):  # the first reset passes a slice
        ids = ids[env_ids]
    elif env_ids is not None:
        ids = torch.as_tensor(env_ids, device=env.device)
    n = len(ids)
    lo = torch.tensor([START_X[0], START_Y[0]], device=env.device)
    hi = torch.tensor([START_X[1], START_Y[1]], device=env.device)
    goal = torch.tensor(GOAL_XY, device=env.device)
    tcp = torch.tensor(TCP_START_XY, device=env.device)
    box = env.scene[push.BOX.name]
    xy = box.data.default_root_pose.torch[ids, :2].clone()
    pending = torch.ones(n, dtype=torch.bool, device=env.device)
    for _ in range(tries):
        if starts:
            centers = torch.tensor(starts, dtype=torch.float32, device=env.device)
            pick = torch.randint(len(centers), (n,), device=env.device)
            sample = centers[pick] + (torch.rand(n, 2, device=env.device) * 2 - 1) * jitter
        else:
            sample = lo + (hi - lo) * torch.rand(n, 2, device=env.device)
        ok = (torch.norm(sample - goal, dim=-1) > SPAWN_MIN_GOAL_DISTANCE) & (
            torch.norm(sample - tcp, dim=-1) > SPAWN_MIN_TCP_DISTANCE
        )
        take = pending & ok
        xy[take] = sample[take]
        pending &= ~ok
        if not pending.any():
            break
    yaw = (torch.rand(n, device=env.device) * 2 - 1) * torch.pi
    pose = torch.zeros(n, 7, device=env.device)
    pose[:, :2] = xy
    pose[:, 2] = TABLE_TOP_Z + BLUE_BOX_SIZE / 2
    pose[:, :3] += env.scene.env_origins[ids]
    pose[:, 5], pose[:, 6] = torch.sin(yaw / 2), torch.cos(yaw / 2)  # (x, y, z, w) about z
    box.write_root_pose_to_sim_index(root_pose=pose, env_ids=ids)
    box.write_root_velocity_to_sim_index(root_velocity=torch.zeros(n, 6, device=env.device), env_ids=ids)


@configclass
class EventCfg:
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode="reset")
    reset_box = EventTerm(func=reset_box_like_demos, mode="reset")


# ---- terminations ---------------------------------------------------------------------------------------------------


def box_to_goal(env: ManagerBasedRLEnv) -> torch.Tensor:
    """Horizontal distance of the box center from where the demos end [m]."""
    goal = torch.tensor(GOAL_XY, device=env.device)
    return torch.norm(push.box_pos_b(env)[:, :2] - goal, dim=-1)


class GoalReachedTerm(ManagerTermBase):
    """The box has been within SUCCESS_RADIUS of the goal, still, for SUCCESS_STEPS steps."""

    def __init__(self, cfg: TerminationTermCfg, env: ManagerBasedRLEnv):
        super().__init__(cfg, env)
        self._count = torch.zeros(env.num_envs, dtype=torch.long, device=env.device)

    def reset(self, env_ids: Sequence[int] | None = None) -> None:
        self._count[slice(None) if env_ids is None else env_ids] = 0

    def __call__(self, env: ManagerBasedRLEnv) -> torch.Tensor:
        still = torch.norm(env.scene[push.BOX.name].data.root_lin_vel_w.torch, dim=1) < push.STILL_MAX_SPEED
        there = (box_to_goal(env) < SUCCESS_RADIUS) & still
        self._count = torch.where(there, self._count + 1, torch.zeros_like(self._count))
        return self._count >= SUCCESS_STEPS


@configclass
class TerminationsCfg:
    success = DoneTerm(func=GoalReachedTerm)
    table_contact = DoneTerm(func=push.table_contact)
    self_collision = DoneTerm(func=push.self_collision)
    box_dropped = DoneTerm(func=push.box_dropped)
    unstable_robot = DoneTerm(func=push.unstable_robot)
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
