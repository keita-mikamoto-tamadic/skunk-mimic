"""Spawn the table and RSARM in Isaac Sim and keep it running (sim_base.SimApp).

The arm holds its initial pose; with --bridge ros it takes joint position targets over ROS 2 like the FANUC bridge.
With --bridge dora the blue box's pose is also published as ``box_pose`` (BoxPose, 50 Hz, robot-base frame) —
the same struct the real robot's realsense_box node estimates, so the dora side never knows which fed it.

    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py --viz kit
    # right-click drag in the Newton viewer works only with Newton physics
    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py --engine newton_mjwarp --viz newton
    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py --bridge ros --viz kit
"""

import math
import os
import random

from sim_base import SimApp

from rsarm_sim.robots import BLUE_BOX_CFG, BLUE_BOX_SIZE, RSARM_CFG, TABLE_CFG, TABLE_TOP_Z

BOX_POSE_DECIMATION = 10  # physics 0.002 s × 10 = 50 Hz

# home_command での箱リセットのサンプリング領域 (ロボット基底 xy)。テーブル天板
# x∈[0,0.35] y∈[-0.25,0.15] と作業高さの到達円 (P=(0,-0.045), 半径 ~0.29) の内側
BOX_RESET_X = (0.10, 0.27)
BOX_RESET_Y = (-0.18, 0.09)
BOX_RESET_R = 0.26          # 肩中心 P からの最大距離 [m] (到達円に 3 cm マージン)
BOX_RESET_TCP_CLEAR = 0.08  # ホーム位置の TCP からの最小距離 [m] (重なりスポーン防止)
HOME_TCP_XY = (0.199, -0.045)
SHOULDER_XY = (0.0, -0.045)


class RsarmSimApp(SimApp):
    description = "View RSARM."
    camera = ((1.0, -1.2, 0.4), (0.0, -0.1, -0.2))

    def robot_cfg(self):
        return RSARM_CFG

    def on_start(self):
        self._box_fmt = None
        if getattr(self.bridge, "name", "") == "dora":
            from sim_base.skunk_format import load_structs
            fmt_dir = os.environ.get("SKUNK_DATA_FORMAT", "/workspace/skunk_data_format")
            self._box_fmt = load_structs(f"{fmt_dir}/sensor_data.json")["BoxPose"]
            self._box_step = 0
            self.bridge.input_handlers["home_command"] = self._on_home
            print("[INFO] box_pose: publishing blue_box ground truth at "
                  f"{1.0 / (self.args.dt * BOX_POSE_DECIMATION):.0f} Hz; "
                  "home_command resets the box to a random pose")

    def _on_home(self, _data: bytes) -> None:
        """GUI の⌂初期姿勢: アームの再ホーミングに合わせて箱をランダム位置/向きへ。"""
        import torch
        for _ in range(100):
            x = random.uniform(*BOX_RESET_X)
            y = random.uniform(*BOX_RESET_Y)
            if (math.hypot(x - SHOULDER_XY[0], y - SHOULDER_XY[1]) <= BOX_RESET_R
                    and math.hypot(x - HOME_TCP_XY[0], y - HOME_TCP_XY[1]) >= BOX_RESET_TCP_CLEAR):
                break
        yaw = random.uniform(0.0, math.pi / 2)
        root = self.robot.data.root_pos_w.torch[0]
        box = self.scene["blue_box"]
        pose = torch.tensor([[float(root[0]) + x, float(root[1]) + y,
                              TABLE_TOP_Z + BLUE_BOX_SIZE / 2,
                              0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)]],   # (x, y, z, w)
                            device=box.device)
        box.write_root_pose_to_sim(pose)
        box.write_root_velocity_to_sim(torch.zeros(1, 6, device=box.device))
        print(f"[INFO] box reset -> ({x:+.3f}, {y:+.3f}), yaw {math.degrees(yaw):.0f} deg")

    def post_step(self):
        if self._box_fmt is None:
            return
        self._box_step += 1
        if self._box_step % BOX_POSE_DECIMATION:
            return
        # ロボット基底座標 (ロボットは world で無回転とみなす — RSARM_CFG は回転させない)
        p = (self.scene["blue_box"].data.root_pos_w.torch[0]
             - self.robot.data.root_pos_w.torch[0])
        qx, qy, qz, qw = self.scene["blue_box"].data.root_quat_w.torch[0].tolist()
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        self.bridge.send_output("box_pose", self._box_fmt.pack(
            timestamp=self.sim_time, x=float(p[0]), y=float(p[1]), z=float(p[2]),
            yaw=yaw, valid=1))

    def scene_assets(self):
        from isaaclab.assets import AssetBaseCfg
        from isaaclab.utils import replace

        assets = super().scene_assets()
        # floor under the table
        assets["ground"] = replace(assets["ground"], init_state=AssetBaseCfg.InitialStateCfg(pos=(0, 0, -1.188)))
        assets["table"] = replace(TABLE_CFG, prim_path="{ENV_REGEX_NS}/Table")
        assets["blue_box"] = BLUE_BOX_CFG
        return assets

    def newton_max_solver_dt(self):
        return 0.002


if __name__ == "__main__":
    RsarmSimApp().run()
