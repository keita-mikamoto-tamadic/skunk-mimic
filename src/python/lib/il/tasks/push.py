"""タスク「箱を押してゴールへ運ぶ」(push) の定義。push を知っているのはこのファイルだけ。

観測 (方策の 1 周期 = 50 Hz ごとに 1 つ。OBS_TERMS の順):

    joint_pos    4  実測の関節角 − 既定姿勢 [rad]
    joint_vel    4  実測の関節速度 [rad/s] (周期内の平均)
    arm_target   4  モータが保持している関節指令角 (joint_cmd) − 既定姿勢 [rad]
    tcp_pos      3  実測の関節角から求めた TCP 位置 (順運動学)、ロボット基底座標 [m]
    tcp_goal     3  コントローラの TCP ゴール − tcp_pos [m]
    box_xy       2  箱の中心、ロボット基底座標 [m]
    box_yaw4     2  cos(4 yaw), sin(4 yaw): 立方体は 90° ごとに同じに見える

行動: 次の周期にコントローラの TCP ゴールがある位置 x, y (ロボット基底座標、絶対値 [m])。z はデモが保っている
作業高さ (WORK_Z) に固定で、方策は出さない。実測の TCP ではなくゴールを基準にしているのは、実機のアームが
静止時にゴールから 2〜6 mm ずれて止まる (摩擦・重力) ため: 「ゴール − 実測」を行動にすると静止時もゼロにならず、
そのずれの無いシムのアームが動き続けてしまう。

LeRobot の方策には関節の項 (joint_pos, joint_vel, arm_target) を入れない: 4 軸のアームは TCP 位置に対して冗長で、
同じ TCP の経路でもシムの IK と実機のコントローラで関節角が変わる (肩ヨーが平均 0.1 rad ずれる)。関節を読む方策は
シムで学習していない入力を受けることになり、成功率は関節ありで 16 %、無しで 45 % だった。
"""

from __future__ import annotations

import numpy as np

from .. import rsarm
from ..task import Task

OBS_TERMS = {"joint_pos": 4, "joint_vel": 4, "arm_target": 4, "tcp_pos": 3, "tcp_goal": 3, "box_xy": 2, "box_yaw4": 2}
# 各項が使う信号 (observe の中身と対応)
SOURCES = {"joint_pos": ("joint_pos",), "joint_vel": ("joint_vel",), "arm_target": ("joint_cmd",),
           "tcp_pos": ("joint_pos",), "tcp_goal": ("joint_pos", "goal"), "box_xy": ("box",), "box_yaw4": ("box",)}

# デモの作業高さ = 方策が指令する TCP ゴールの z [m] (テーブル天板 −0.290 の 25 mm 上。rsarm_controller の RSARM_Z_MIN と同じ値)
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
    # goal_z は今は行動に入れていない。入れるときは action に足す (z は方策の出力になり、WORK_Z は使われなくなる)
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
