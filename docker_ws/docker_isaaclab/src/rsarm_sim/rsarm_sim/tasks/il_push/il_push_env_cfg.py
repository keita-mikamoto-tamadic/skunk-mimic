"""Env of the imitation-learning push task: the push task's scene and tcp-goal action, the observation of the real
demos (the MDP is in mdp.py)."""

from isaaclab.utils import configclass

from rsarm_sim.tasks.il_push.mdp import EventCfg, ObservationsCfg, TerminationsCfg
from rsarm_sim.tasks.push.push_env_cfg import RsarmPushEnvCfg, RsarmPushSceneCfg


@configclass
class RsarmIlPushEnvCfg(RsarmPushEnvCfg):
    """Push the box to where the real demos end. No rewards: the task is for running cloned policies."""

    scene: RsarmPushSceneCfg = RsarmPushSceneCfg(num_envs=64, env_spacing=2.0)
    observations: ObservationsCfg = ObservationsCfg()
    events: EventCfg = EventCfg()
    terminations: TerminationsCfg = TerminationsCfg()

    def __post_init__(self):
        super().__post_init__()
        self.rewards = None
        # the demos take up to 27 s
        self.episode_length_s = 40.0
        # as the real controller (rsarm_controller kMaxGoalLag): the goal leads the tcp by 10 mm at most
        self.actions.arm_action.max_goal_lead = 0.01
        # and stays in the real controller's range: RSARM_Y_MIN .. RSARM_Y_MAX, above RSARM_Z_MIN (its defaults)
        self.actions.arm_action.goal_min = (-float("inf"), -0.25, -0.265)
        self.actions.arm_action.goal_max = (float("inf"), 0.1, float("inf"))
