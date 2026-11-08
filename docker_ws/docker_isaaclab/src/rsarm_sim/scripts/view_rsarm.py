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

from sim_base import SimApp

from rsarm_sim.robots import BLUE_BOX_CFG, RSARM_CFG, TABLE_CFG

BOX_POSE_DECIMATION = 10  # physics 0.002 s × 10 = 50 Hz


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
            print("[INFO] box_pose: publishing blue_box ground truth at "
                  f"{1.0 / (self.args.dt * BOX_POSE_DECIMATION):.0f} Hz")

    def post_step(self):
        if self._box_fmt is None:
            return
        self._box_step += 1
        if self._box_step % BOX_POSE_DECIMATION:
            return
        # ロボット基底座標 (ロボットは world で無回転とみなす — RSARM_CFG は回転させない)
        p = (self.scene["blue_box"].data.root_pos_w.torch[0]
             - self.robot.data.root_pos_w.torch[0])
        qw, qx, qy, qz = self.scene["blue_box"].data.root_quat_w.torch[0].tolist()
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
