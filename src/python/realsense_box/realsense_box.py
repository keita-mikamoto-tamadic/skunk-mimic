"""realsense_box — カメラ画像 + AprilCube で箱の位置を推定して `box_pose` を送る dora ノード。

realsense_camera の image を受けて推定する (カメラは開かない)。検出できない間も止まらず valid=0 を送る。
valid の意味・設定・推定の方法・キャリブは realsense_box.md。
"""

import json
import os
import sys
import time

import numpy as np
import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib import robot_config_file
from lib.image_msg import decode_image, intrinsics_of
from lib.sensor_data_format import BoxPose, pack_box_pose  # 自動生成

import cube_pose

HOLD_SEC = 0.3   # 新しい画像が来ない間、直前の推定を有効として保持する時間


def load_extrinsic(cfg: dict):
    """(R_base_cam, t_base_cam, 机の高さ z) か、未キャリブなら None。"""
    path = cube_pose.repo_path(cfg["extrinsic"]) if "extrinsic" in cfg else None
    if path is None or not path.is_file():
        return None
    data = json.loads(path.read_text())
    return np.array(data["R_base_cam"]), np.array(data["t_base_cam"]), data["table_z"]


def main():
    cfg = cube_pose.box_cfg(robot_config_file.load())
    extrinsic = load_extrinsic(cfg)
    if "cube_config" not in cfg:
        print(f"[realsense_box] robot_config に {cube_pose.CFG_WHERE['cube_config']} が無い — valid=0 のみ送信")
    elif extrinsic is None:
        print("[realsense_box] 外部パラメータ未キャリブ — valid=0 のみ送信 "
              "(realsense_box/calibrate.py を実行)")
    usable = "cube_config" in cfg and extrinsic is not None
    if usable:
        cube_config = cube_pose.repo_path(cfg["cube_config"])
        R_bc, t_bc, table_z = extrinsic
        z_center = table_z + cube_pose.cube_edge_m(cube_config) / 2.0   # 机上のキューブ中心の高さ

    node = Node("realsense_box")
    detector = detector_intr = None
    detected = False
    last = None   # 直近の有効な BoxPose
    held = None   # 最後に検出できた BoxPose (ロスト中も消さない。valid=0 で送る値に使う)

    while True:
        event = node.next()
        if event is None or event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        now = time.monotonic()

        if event["id"] == "image" and usable:
            bgr, meta = decode_image(event)
            intr = intrinsics_of(meta)
            if intr != detector_intr:      # 初回、またはカメラの解像度が変わった
                try:
                    detector = cube_pose.CubeDetector(cube_config, intr)
                    detector_intr = intr
                    print(f"[realsense_box] 画像受信 {meta['width']}x{meta['height']}")
                except Exception as e:
                    print(f"[realsense_box] 検出器を作れない — valid=0 のみ送信: {e}")
                    usable = False
                    continue
            hit = detector.detect(bgr)
            if hit is not None:
                p, yaw, _ = cube_pose.locate_on_table(detector, hit, R_bc, t_bc, z_center)
                last = held = BoxPose(timestamp=now, x=p[0], y=p[1], z=p[2], yaw=yaw, valid=1)
            else:
                last = None
            if (hit is not None) != detected:
                detected = hit is not None
                print(f"[realsense_box] {'検出' if detected else 'ロスト'}")

        elif event["id"] == "tick":
            # 画像の無い tick は直前の推定を保持。HOLD_SEC を超えて更新が無ければ無効
            if last is not None and now - last.timestamp > HOLD_SEC:
                last = None
            if last is not None:
                rec = last
            elif held is not None:      # ロスト中: 値は最後の検出のまま、valid だけ 0
                rec = BoxPose(timestamp=held.timestamp, x=held.x, y=held.y, z=held.z,
                              yaw=held.yaw, valid=0)
            else:
                rec = BoxPose(timestamp=now, valid=0)
            node.send_output("box_pose", pa.array(list(pack_box_pose(rec)), type=pa.uint8()))


if __name__ == "__main__":
    main()
