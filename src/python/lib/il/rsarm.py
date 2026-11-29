"""RSARM (4 軸アーム) のうち、観測の定義に含まれる部分: 関節の並び・既定姿勢・TCP の順運動学。

学習済みの方策は、この値で作った観測を見ている。robot_config の initial_position や URDF を後で変えても、
ここは学習に使ったデモを取ったときの値のままにする (変えるなら学習し直す)。いまの robot_config / URDF と
食い違っていないかは selftest が知らせる。
"""

from __future__ import annotations

import numpy as np

JOINT_NAMES = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch"]
# 観測の joint_pos / arm_target はここからの差 (= robot_config/rsarm_v0.json の initial_position)
DEFAULT_JOINT_POS = np.array([-0.051, 0.0, 0.0, -1.182])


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
    """関節角 (N, 4) → TCP 位置 (N, 3)、ロボット基底座標 [m]。
    robot_file/rsarm_v0/rsarm.urdf の鎖 (フレーム ``tcp``) をそのまま書いたもの。"""
    rot = _rot(1, joint_pos[:, 0])
    pos = np.zeros((len(joint_pos), 3))
    for offset, axis, k in (((0.025, -0.045, 0.0), 0, 1), ((-0.025, 0.0, -0.101), 2, 2), ((0.0, -0.025, -0.099), 1, 3)):
        pos = pos + rot @ np.array(offset)
        rot = rot @ _rot(axis, joint_pos[:, k])
    return pos + rot @ np.array([0.0, 0.025, -0.2])
