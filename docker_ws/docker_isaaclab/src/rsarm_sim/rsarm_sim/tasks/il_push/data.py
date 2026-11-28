"""Real-robot push demos (rsarm_web_input's demo_NNN.npz) as imitation-learning samples.

No Isaac Lab or torch imports: the layout below is shared by the converter (numpy, here), the simulated task
(mdp.py) and the policy (policy.py), so the three cannot drift apart.

Observation, one vector per 50 Hz step (OBS_TERMS, in this order; the sim's il_push task gives the same):

    joint_pos    4  measured joint angles minus the default pose [rad]
    joint_vel    4  measured joint velocities [rad/s]
    arm_target   4  joint angles the drives hold (joint_cmd) minus the default pose [rad]
    tcp_pos      3  tcp from the measured joints (forward kinematics), robot frame [m]
    tcp_goal     3  the controller's tcp goal minus tcp_pos [m]
    box_xy       2  box center, robot frame [m]
    box_yaw4     2  cos(4 yaw), sin(4 yaw): the cube looks the same every 90 deg

Action: where the controller's tcp goal goes over the next HORIZON steps, relative to the goal it has now
(x, y only; the demos hold z): chunk[k - 1] = goal(t + k) - goal(t), k = 1..HORIZON. Relative to the goal, not to
the measured tcp: at rest the real arm stays 2 to 6 mm off its goal (friction, gravity), so "goal minus measured"
is not zero at rest and a policy trained on it keeps a simulated arm, which has no such offset, creeping.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

HZ = 50  # policy rate (the demos are recorded at the 500 Hz motor rate)
HORIZON = 20  # action chunk length [steps] (0.4 s)

JOINT_NAMES = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch"]
DEFAULT_JOINT_POS = np.array([-0.051, 0.0, 0.0, -1.182])  # RSARM_CFG.init_state == robot_config initial_position

OBS_TERMS = {"joint_pos": 4, "joint_vel": 4, "arm_target": 4, "tcp_pos": 3, "tcp_goal": 3, "box_xy": 2, "box_yaw4": 2}
OBS_DIM = sum(OBS_TERMS.values())

# where the demos end: mean of the box's final position over the recorded episodes, robot frame [m]
GOAL_XY = (0.279, -0.188)
# box start positions of the demos (robot frame) [m]; the sim's resets sample this rectangle
START_X = (0.06, 0.25)
START_Y = (-0.19, 0.06)

# trimming: steps kept before the goal first moves / after it last moves
LEAD_STEPS = 10
TAIL_STEPS = 25
MOVE_EPS = 0.001  # the goal has moved once it is this far from where it started [m]


def obs_slice(term: str) -> slice:
    start = 0
    for name, size in OBS_TERMS.items():
        if name == term:
            return slice(start, start + size)
        start += size
    raise KeyError(term)


def _rot(axis: int, angle: np.ndarray) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    i, j = [(1, 2), (2, 0), (0, 1)][axis]
    rot = np.zeros(angle.shape + (3, 3))
    rot[..., axis, axis] = 1.0
    rot[..., i, i] = c
    rot[..., j, j] = c
    rot[..., i, j] = -s
    rot[..., j, i] = s
    return rot


def tcp_fk(joint_pos: np.ndarray) -> np.ndarray:
    """Tcp position (N, 3) of joint angles (N, 4): the chain of robot_file/rsarm_v0/rsarm.urdf, frame ``tcp``."""
    rot = _rot(1, joint_pos[:, 0])
    pos = np.zeros((len(joint_pos), 3))
    for offset, axis, k in (((0.025, -0.045, 0.0), 0, 1), ((-0.025, 0.0, -0.101), 2, 2), ((0.0, -0.025, -0.099), 1, 3)):
        pos = pos + rot @ np.array(offset)
        rot = rot @ _rot(axis, joint_pos[:, k])
    return pos + rot @ np.array([0.0, 0.025, -0.2])


def load_demo(path: str | Path, horizon: int = HORIZON) -> dict:
    """One demo as 50 Hz samples: ``obs`` (N, OBS_DIM), ``chunk`` (N, horizon, 2), ``goal`` (N, 3), ``box`` (N, 4),
    ``tail`` (N,) bool: the steps after the goal's last move (the push is over), ``t`` (N,) the samples' times
    in the recording [s] (the clock of the demo's image file).

    ``arm_target`` is nan where the demo has no joint_cmd (recorded before it was added).
    """
    data = np.load(path)
    if list(data["joint_names"]) != JOINT_NAMES:
        raise ValueError(f"{path}: joint order {list(data['joint_names'])}")
    t = data["t"]
    index = np.searchsorted(t, np.arange(t[0], t[-1], 1.0 / HZ))
    index = index[index < len(t)]
    goal = data["goal"][index]

    # trim the waiting before and after the push
    moved = np.flatnonzero(np.linalg.norm(goal[:, :2] - goal[0, :2], axis=1) > MOVE_EPS)
    if len(moved) == 0:
        raise ValueError(f"{path}: the tcp goal never moves")
    last = np.flatnonzero(np.linalg.norm(goal[:, :2] - goal[-1, :2], axis=1) > MOVE_EPS)[-1]
    keep = slice(max(moved[0] - LEAD_STEPS, 0), min(last + TAIL_STEPS, len(index)))
    index, goal = index[keep], goal[keep]
    tail = np.arange(len(index)) > last - keep.start

    joint_pos = data["joint_pos"][index]
    # velocity: mean over the step (the raw 500 Hz samples are noisy)
    cumsum = np.cumsum(np.vstack([np.zeros((1, 4)), data["joint_vel"]]), axis=0)
    first = np.maximum(index - 9, 0)
    joint_vel = (cumsum[index + 1] - cumsum[first]) / (index + 1 - first)[:, None]
    if "joint_cmd" in data.files:
        arm_target = data["joint_cmd"][index] - DEFAULT_JOINT_POS
    else:
        arm_target = np.full((len(index), 4), np.nan)
    tcp = tcp_fk(joint_pos)
    box = data["box"][index]
    obs = np.concatenate(
        [
            joint_pos - DEFAULT_JOINT_POS,
            joint_vel,
            arm_target,
            tcp,
            goal - tcp,
            box[:, :2],
            np.cos(4 * box[:, 3:4]),
            np.sin(4 * box[:, 3:4]),
        ],
        axis=1,
    )
    # the goal stays where it ends after the demo
    padded = np.vstack([goal[:, :2], np.repeat(goal[-1:, :2], horizon, axis=0)])
    steps = np.arange(len(goal))[:, None] + np.arange(1, horizon + 1)[None, :]
    chunk = padded[steps] - goal[:, None, :2]
    return {"obs": obs, "chunk": chunk, "goal": goal, "box": box, "tail": tail, "t": t[index], "path": str(path)}


def find_demos(paths: list[str]) -> list[Path]:
    """demo_NNN.npz files of the given files / run directories (the image files beside them are skipped)."""
    found = []
    for p in map(Path, paths):
        files = sorted(p.glob("demo_[0-9][0-9][0-9].npz")) if p.is_dir() else [p]
        found += files
    return found
