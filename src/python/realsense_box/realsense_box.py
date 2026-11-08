"""realsense_box — RealSense で箱 (青) の位置を推定して `box_pose` を送る dora ノード。

    realsense_box ──box_pose (BoxPose)──▶ rsarm_web_input (記録) / 任意の購読者

isaac_sim ブリッジが出す真値 box_pose と同じ構造体・同じ入力名なので、dora 側は
シムか実機かを知らずに済む (受け口共通)。カメラ未接続・ライブラリ未導入・検出ロストの
間も止まらず valid=0 を送り続ける (dataflow を道連れにしない。dualsense_input と同じ方針)。

推定: カラー画像の HSV しきい値 → 最大連結成分の重心 + マスク内 depth の中央値 →
カメラ座標へ逆投影 → 外部パラメータでロボット基底座標へ。yaw は minAreaRect の向きを
基底 xy へ回したもの (カメラがほぼ見下ろしである前提の近似。正方形の箱では mod π/2)。

設定は ROBOT_CONFIG の "realsense" セクション (無ければ既定値で起動し、外部パラメータ
未キャリブの警告を出す):
  {
    "t_base_cam":       [x, y, z],      # カメラ原点のロボット基底座標 [m]
    "rpy_base_cam_deg": [r, p, y],      # 基底→カメラの回転 (XYZ 固定角 [deg])
    "hsv_lo": [100, 120, 60], "hsv_hi": [130, 255, 255],   # 青の検出域
    "min_area_px": 300                  # これ未満の検出は無視
  }

依存: pyrealsense2, opencv-python-headless (pyproject には入れていない — Jetson では
wheel が無いことがあるため。`uv pip install pyrealsense2 opencv-python-headless` を
実機でのみ行う。無ければ valid=0 を送るだけのノードとして動く)。
"""

import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np
import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.sensor_data_format import BoxPose, pack_box_pose  # 自動生成

REPO = Path(__file__).resolve().parents[3]
RETRY_SEC = 2.0  # カメラ再接続の間隔


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = (f(v) for v in (r, p, y) for f in (math.cos, math.sin))
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


class Estimator:
    """RealSense + OpenCV が揃っているときだけ実体化できる検出器。"""

    def __init__(self, cfg: dict):
        import cv2
        import pyrealsense2 as rs
        self.cv2, self.rs = cv2, rs
        self.hsv_lo = np.array(cfg.get("hsv_lo", [100, 120, 60]), dtype=np.uint8)
        self.hsv_hi = np.array(cfg.get("hsv_hi", [130, 255, 255]), dtype=np.uint8)
        self.min_area = float(cfg.get("min_area_px", 300))
        self.pipeline = rs.pipeline()
        rs_cfg = rs.config()
        rs_cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
        rs_cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        self.pipeline.start(rs_cfg)
        self.align = rs.align(rs.stream.color)

    def close(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass

    def poll(self):
        """最新フレームで検出。(p_cam [m], yaw_img [rad]) か None (フレーム無し/未検出)。"""
        cv2, rs = self.cv2, self.rs
        frames = self.pipeline.poll_for_frames()
        if not frames:
            return None
        frames = self.align.process(frames)
        depth, color = frames.get_depth_frame(), frames.get_color_frame()
        if not depth or not color:
            return None
        bgr = np.asanyarray(color.get_data())
        mask = cv2.inRange(cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV), self.hsv_lo, self.hsv_hi)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        c = max(contours, key=cv2.contourArea)
        if cv2.contourArea(c) < self.min_area:
            return None
        m = cv2.moments(c)
        u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]
        box_mask = np.zeros_like(mask)
        cv2.drawContours(box_mask, [c], -1, 255, -1)
        d = np.asanyarray(depth.get_data())[box_mask > 0]
        d = d[d > 0]
        if d.size < 20:
            return None
        z = float(np.median(d)) * depth.get_units()
        intr = color.profile.as_video_stream_profile().intrinsics
        p_cam = np.array(rs.rs2_deproject_pixel_to_point(intr, [u, v], z))
        yaw_img = math.radians(self.cv2.minAreaRect(c)[2])
        return p_cam, yaw_img


def main():
    cfg_path = REPO / os.environ.get("ROBOT_CONFIG", "robot_config/rsarm_v0.json")
    cfg = json.loads(cfg_path.read_text()).get("realsense", {})
    if "t_base_cam" not in cfg:
        print("[realsense_box] 警告: robot_config に realsense.t_base_cam が無い — "
              "外部パラメータ未キャリブ (カメラ座標のまま送る)")
    t = np.array(cfg.get("t_base_cam", [0.0, 0.0, 0.0]))
    R = rpy_to_matrix(*(math.radians(v) for v in cfg.get("rpy_base_cam_deg", [0.0, 0.0, 0.0])))

    node = Node("realsense_box")
    est = None
    est_fail_logged = False
    last_try = -1e9
    detected = False

    while True:
        event = node.next()
        if event is None or event["type"] == "STOP":
            break
        if event["type"] != "INPUT" or event["id"] != "tick":
            continue

        now = time.monotonic()
        if est is None and now - last_try > RETRY_SEC:
            last_try = now
            try:
                est = Estimator(cfg)
                print("[realsense_box] カメラ接続")
                est_fail_logged = False
            except Exception as e:
                if not est_fail_logged:
                    print(f"[realsense_box] カメラ/ライブラリ無しで待機 (valid=0 送信): {e}")
                    est_fail_logged = True

        rec = BoxPose(timestamp=now, valid=0)
        if est is not None:
            try:
                hit = est.poll()
            except Exception as e:
                print(f"[realsense_box] カメラ切断 ({e}) — 再接続を試みる")
                est.close()
                est = None
                hit = None
            if hit is not None:
                p_cam, yaw_img = hit
                p = R @ p_cam + t
                # 画像面の向きを基底 xy へ (見下ろし近似): 画像 x 方向ベクトルを回す
                ex = R @ np.array([math.cos(yaw_img), math.sin(yaw_img), 0.0])
                yaw = math.atan2(ex[1], ex[0])
                rec = BoxPose(timestamp=now, x=p[0], y=p[1], z=p[2], yaw=yaw, valid=1)
            if (hit is not None) != detected:
                detected = hit is not None
                print(f"[realsense_box] {'検出' if detected else 'ロスト'}")
        node.send_output("box_pose", pa.array(list(pack_box_pose(rec)), type=pa.uint8()))


if __name__ == "__main__":
    main()
