"""タスク「箱を押してゴールへ運ぶ」(push) の定義。push を知っているのはこのファイルだけ。

観測の項の中身、行動を TCP ゴールの絶対値にしている理由は il.md「タスク push」。
"""

from __future__ import annotations

import numpy as np

from .. import rsarm
from ..task import Task

OBS_TERMS = {"joint_pos": 4, "joint_vel": 4, "arm_target": 4, "tcp_pos": 3, "tcp_goal": 3, "box_xy": 2, "box_yaw4": 2}
# 各項が使う信号 (observe の中身と対応)
SOURCES = {"joint_pos": ("joint_pos",), "joint_vel": ("joint_vel",), "arm_target": ("joint_cmd",),
           "tcp_pos": ("joint_pos",), "tcp_goal": ("joint_pos", "goal"), "box_xy": ("box",), "box_yaw4": ("box",)}

# 高さ一定のデモの作業高さ = 高さを出さない方策が指令する TCP ゴールの z [m]
# (テーブル天板 −0.290 の 25 mm 上。rsarm_controller の RSARM_Z_MIN と同じ値)
WORK_Z = -0.265
# デモが終わる場所: 収録した全エピソードの箱の最終位置の平均、ロボット基底座標 [m]
GOAL_XY = (0.279, -0.188)
# デモの箱の初期位置の範囲 (ロボット基底座標) [m]。シムのリセットはこの長方形から選ぶ
START_X = (0.06, 0.25)
START_Y = (-0.19, 0.06)


def observe(steps: dict) -> np.ndarray:
    """信号 (N ステップ) → 観測 (N, 22)、float64。デモの変換も実行ノード (N = 1) もこの関数を通る。

    使う信号: joint_pos (N, 4)、joint_vel (N, 4) = 周期内の平均、joint_cmd (N, 4)、goal (N, 3)、
    box (N, 4) = x, y, z, yaw。
    """
    joint_pos = steps["joint_pos"]
    tcp = rsarm.tcp_fk(joint_pos)
    box = steps["box"]
    return np.concatenate(
        [
            joint_pos - rsarm.DEFAULT_JOINT_POS,
            steps["joint_vel"],
            steps["joint_cmd"] - rsarm.DEFAULT_JOINT_POS,
            tcp,
            steps["goal"] - tcp,
            box[:, :2],
            np.cos(4 * box[:, 3:4]),
            np.sin(4 * box[:, 3:4]),
        ],
        axis=1,
    )


TASK = Task(
    name="push",
    hz=50,
    obs_terms=OBS_TERMS,
    observe=observe,
    sources=SOURCES,
    action=("goal_x", "goal_y"),
    # 高さも動かすデモ (tcp_dims 3) では goal_z も行動 (方策の出力) になり、WORK_Z は使われない
    action_3d=("goal_x", "goal_y", "goal_z"),
    trim_source_3d=(("goal", 0), ("goal", 1), ("goal", 2)),
    action_source={"goal_x": ("goal", 0), "goal_y": ("goal", 1), "goal_z": ("goal", 2)},
    command={"x": "goal_x", "y": "goal_y", "z": "goal_z"},
    command_default={"z": WORK_Z},
    trim_source=(("goal", 0), ("goal", 1)),
    lead_steps=10,
    tail_steps=25,
    move_eps=0.001,
    state_terms=("tcp_pos", "tcp_goal"),
    env_terms=("box_xy", "box_yaw4"),
    prompt="push the box to the goal",
)
