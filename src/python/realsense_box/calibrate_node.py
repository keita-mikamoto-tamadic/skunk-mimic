"""realsense_calib — カメラのキャリブを dataflow 上で、画像を見ながら行う dora ノード (dynamic)。

    realsense_camera ──image──▶ realsense_calib ──debug_image──▶ rerun_viewer
        (端末で Enter)                          └─box_pose ───▶ rerun_viewer

calibrate.py と同じ手順・同じ計算 (机上の既知点にキューブを順に置いて Enter)。違いは画像を
realsense_camera から受けることと、検出の様子を重ね描きした画像を出すこと。置き位置や
タグの見え方を Rerun で確かめながら進められる。計算が終わったらそのまま確認に移り、
置いたキューブのロボット基底座標を端末・画像・box_pose に出し続ける。

    dora start dora_dataflow/dataflow_realsense_calib.yaml
    cd src/python && .venv/bin/python realsense_box/calibrate_node.py           # キャリブ → 確認
    cd src/python && .venv/bin/python realsense_box/calibrate_node.py --check   # 保存済みの値で確認だけ

ロボットは動かさない (この dataflow に DCM は居ない)。終了は Ctrl-C。

重ね描きの見方:
  緑の枠と番号   検出したタグ (番号は aprilcube のタグ ID)
  黄の十字       キャリブ点 (計算後。画像上のその位置にキューブの底面中心が来るはず)
  赤・緑の線     机上に下ろしたロボット基底の原点から X・Y 方向に 10 cm (計算後)
  水色の枠       推定したキューブ (計算後。実物の稜線に重なっていれば合っている)
"""

import argparse
import json
import math
import os
import queue
import sys
import threading
import time

import numpy as np
import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.image_msg import decode_image, intrinsics_of, send_image
from lib.sensor_data_format import BoxPose, pack_box_pose  # 自動生成

import calibrate
import cube_pose

GREEN, YELLOW, CYAN, RED, WHITE, BLACK = ((0, 255, 0), (0, 255, 255), (255, 255, 0), (0, 0, 255),
                                          (255, 255, 255), (0, 0, 0))


class Overlay:
    """画像への重ね描き (cv2.putText は日本語を描けないので文字は英数字)。"""

    def __init__(self, cv2):
        self.cv2 = cv2

    def text(self, img, lines):
        scale = img.shape[0] / 720.0
        for k, line in enumerate(lines):
            org = (int(12 * scale), int((34 + 34 * k) * scale))
            for color, thick in ((BLACK, 5), (WHITE, 2)):
                self.cv2.putText(img, line, org, self.cv2.FONT_HERSHEY_SIMPLEX, 0.8 * scale, color,
                                 max(1, int(thick * scale)), self.cv2.LINE_AA)

    def tags(self, img, corners):
        for tag_id, c in corners:
            pts = np.round(c).astype(np.int32)
            self.cv2.polylines(img, [pts.reshape(-1, 1, 2)], True, GREEN, 2, self.cv2.LINE_AA)
            self.cv2.putText(img, str(tag_id), tuple(int(v) for v in pts.mean(axis=0)),
                             self.cv2.FONT_HERSHEY_SIMPLEX, 0.7, GREEN, 2, self.cv2.LINE_AA)

    def _px(self, det, pts_base, R_bc, t_bc):
        """基底座標の点 → 画素。カメラの後ろ・画面から大きく外れる点は None。"""
        cam = (np.atleast_2d(pts_base) - t_bc) @ R_bc
        px = det.project(cam)
        return [tuple(int(round(v)) for v in p) if z > 0.05 and np.all(np.abs(p) < 1e4) else None
                for p, z in zip(px, cam[:, 2])]

    def lines(self, img, det, segments, R_bc, t_bc, color, thick=2):
        for a, b in segments:
            pa_, pb = self._px(det, [a, b], R_bc, t_bc)
            if pa_ is not None and pb is not None:
                self.cv2.line(img, pa_, pb, color, thick, self.cv2.LINE_AA)

    def frame(self, img, det, R_bc, t_bc, table_z, points):
        """キャリブ点と、机上に下ろした基底原点の X・Y 軸。"""
        o = np.array([0.0, 0.0, table_z])
        self.lines(img, det, [(o, o + [0.1, 0.0, 0.0])], R_bc, t_bc, RED, 3)
        self.lines(img, det, [(o, o + [0.0, 0.1, 0.0])], R_bc, t_bc, GREEN, 3)
        for k, (_, xyz) in enumerate(points, start=1):
            (p,) = self._px(det, [xyz], R_bc, t_bc)
            if p is not None:
                self.cv2.drawMarker(img, p, YELLOW, self.cv2.MARKER_CROSS, 24, 2, self.cv2.LINE_AA)
                self.cv2.putText(img, f"P{k}", (p[0] + 10, p[1] - 10),
                                 self.cv2.FONT_HERSHEY_SIMPLEX, 0.7, YELLOW, 2, self.cv2.LINE_AA)

    def cube(self, img, det, R_bc, t_bc, center, yaw, edge):
        h = edge / 2.0
        c, s = math.cos(yaw), math.sin(yaw)
        v = [center + np.array([c * x - s * y, s * x + c * y, z])
             for z in (-h, h) for x, y in ((-h, -h), (h, -h), (h, h), (-h, h))]
        seg = [(v[i], v[(i + 1) % 4]) for i in range(4)]
        seg += [(v[4 + i], v[4 + (i + 1) % 4]) for i in range(4)] + [(v[i], v[4 + i]) for i in range(4)]
        self.lines(img, det, seg, R_bc, t_bc, CYAN, 2)


def stdin_lines() -> queue.Queue:
    """端末の入力を 1 行ずつ受ける (イベントループを止めないよう別スレッド)。"""
    q = queue.Queue()

    def reader():
        for line in sys.stdin:
            q.put(line.strip())
        q.put(None)                                    # 端末が閉じた

    threading.Thread(target=reader, daemon=True).start()
    return q


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="保存済みの外部パラメータで確認だけ行う")
    args = ap.parse_args()

    cfg = cube_pose.load_realsense_cfg(os.environ.get("ROBOT_CONFIG", "robot_config/rsarm_v0.json"))
    for key in ("cube_config", "calib_points", "extrinsic"):
        if key not in cfg:
            raise SystemExit(f"robot_config の perception.realsense.{key} が無い")
    cube_config = cube_pose.repo_path(cfg["cube_config"])
    out_path = cube_pose.repo_path(cfg["extrinsic"])
    edge = cube_pose.cube_edge_m(cube_config)
    points = cube_pose.load_calib_points(cube_pose.repo_path(cfg["calib_points"]))

    result = None          # {"R_base_cam", "t_base_cam", "table_z", ...} — あれば確認表示をする
    phase = "place"        # place (Enter 待ち) → capture → … → confirm (保存するか) → check
    if args.check:
        if not out_path.is_file():
            raise SystemExit(f"外部パラメータが無い: {out_path} (先に --check 無しでキャリブする)")
        data = json.loads(out_path.read_text())
        result = {"R_base_cam": np.array(data["R_base_cam"]), "t_base_cam": np.array(data["t_base_cam"]),
                  "table_z": data["table_z"]}
        phase = "check"

    import cv2
    overlay = Overlay(cv2)
    node = Node("realsense_calib")
    lines = stdin_lines()
    detector = detector_intr = None
    k = 0                  # 何点目を撮っているか (0 始まり)
    obs, samples, seen = [], [], 0
    last_print = 0.0
    got_image = False

    def ask():
        name, xyz = points[k]
        print(calibrate.place_message(k + 1, len(points), name, xyz))
        print("  置いたら Enter ▶ ", end="", flush=True)

    print(f"キューブ一辺 {edge * 1e3:.2f} mm、キャリブ点 {len(points)} 点。画像は Rerun に出ている")
    if phase == "check":
        print(f"保存済みの外部パラメータで確認: {out_path} (Ctrl-C で終了)")
    else:
        ask()

    try:
        for event in node:
            if event["type"] == "STOP":
                break
            if event["type"] != "INPUT":
                continue

            # ---- 端末の入力 --------------------------------------------------------------
            while not lines.empty():
                line = lines.get()
                if line is None:
                    return
                if phase == "place":
                    if not got_image:
                        print("  まだ画像が来ていない (realsense_camera のログを確認)")
                        print("  置いたら Enter ▶ ", end="", flush=True)
                    else:
                        phase, samples, seen = "capture", [], 0
                elif phase == "confirm":
                    if line.lower() == "y":
                        calibrate.save_extrinsic(out_path, result)
                    else:
                        print("保存しない (このまま確認はできる)")
                    print("確認: キューブを机上に置くと基底座標を表示する (Ctrl-C で終了)")
                    phase = "check"

            if event["id"] != "image":
                continue

            # ---- 画像 1 枚 ---------------------------------------------------------------
            bgr, meta = decode_image(event)
            intr = intrinsics_of(meta)
            if intr != detector_intr:
                detector, detector_intr = cube_pose.CubeDetector(cube_config, intr), intr
            got_image = True
            hit = detector.detect(bgr)
            now = time.monotonic()

            if phase == "capture":
                seen += 1
                if hit is not None:
                    samples.append(hit)
                if seen >= calibrate.N_FRAMES:
                    pose = calibrate.summarize(samples)
                    if pose is None:
                        print("  撮り直します。")
                        phase = "place"
                        print("  置いたら Enter ▶ ", end="", flush=True)
                    else:
                        obs.append(pose)
                        k += 1
                        if k < len(points):
                            phase = "place"
                            ask()
                        else:
                            print(f"\n[計算] {len(points)} 点の観測から外部パラメータを解いています…")
                            try:
                                result = cube_pose.solve_extrinsic(
                                    detector, obs, [xyz for _, xyz in points], edge)
                            except ValueError as e:
                                print(f"計算できない: {e}\n1 点目からやり直します。")
                                k, obs, phase = 0, [], "place"
                                ask()
                            else:
                                calibrate.report(result)
                                print("\n保存しますか? [y/N] ", end="", flush=True)
                                phase = "confirm"

            # ---- 重ね描きと出力 ----------------------------------------------------------
            img = bgr.copy()
            if hit is not None:
                overlay.tags(img, hit["corners"])
            status = {"place": f"CALIB {k + 1}/{len(points)}: place cube at P{k + 1}, then press Enter",
                      "capture": f"CALIB {k + 1}/{len(points)}: capturing {seen}/{calibrate.N_FRAMES}",
                      "confirm": "CALIB done: save? [y/N] in terminal",
                      "check": "CHECK"}[phase]
            text = [status, "cube: " + ("detected" if hit is not None else "NOT detected")]
            box = BoxPose(timestamp=now, valid=0)
            if result is not None:
                R, t = result["R_base_cam"], result["t_base_cam"]
                overlay.frame(img, detector, R, t, result["table_z"], points)
                if hit is not None:
                    p, yaw, on_table = cube_pose.locate_on_table(
                        detector, hit, R, t, result["table_z"] + edge / 2.0)
                    box = BoxPose(timestamp=now, x=p[0], y=p[1], z=p[2], yaw=yaw, valid=1)
                    overlay.cube(img, detector, R, t, p, yaw, edge)
                    pose_txt = (f"x {p[0] * 1e3:+7.1f}  y {p[1] * 1e3:+7.1f}  z {p[2] * 1e3:+7.1f} mm"
                                f"  yaw {math.degrees(yaw):+6.1f} deg")
                    text[1] = pose_txt + ("" if on_table else "  (off table)")
                    if phase == "check" and now - last_print > 0.5:
                        last_print = now
                        print(f"  ({p[0] * 1e3:+7.1f}, {p[1] * 1e3:+7.1f}, {p[2] * 1e3:+7.1f}) mm"
                              f"  yaw {math.degrees(yaw):+6.1f}°"
                              + ("" if on_table else "  (机から浮いている)"))
                elif phase == "check" and now - last_print > 2.0:
                    last_print = now
                    print("  検出なし")
            overlay.text(img, text)
            send_image(node, "debug_image", img, "bgr8", intr)
            node.send_output("box_pose", pa.array(list(pack_box_pose(box)), type=pa.uint8()))
    except KeyboardInterrupt:
        print()


if __name__ == "__main__":
    main()
