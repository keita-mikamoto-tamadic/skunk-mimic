"""RealSense の外部パラメータ (カメラ → ロボット基底) を、机上の既知点にキューブを置いて求める。

    cd src/python && .venv/bin/python realsense_box/calibrate.py

サーボ ON は不要 (ロボットは動かさない)。机にタグは貼らない。カメラを直接開くので、
realsense_camera ノードを含む dataflow は止めておく (RealSense は同時に 1 プロセスからしか開けない)。
手順: キャリブ点 (robot_config の perception.realsense.calib_points の CSV。キューブ中心を机に投影した点の
ロボット基底座標) に順にキューブを置いて Enter。置く向き・上にする面は自由 — 並進と水平面内の
向きは点どうしの位置関係から、傾きは「机に平らに置いたキューブの鉛直軸」から決まる。
結果は perception.realsense.extrinsic の JSON に書き、realsense_box ノードが次回起動時に読む。

確認の目安: 再投影誤差が 1 px 前後。大きいときは置き位置か、タグ寸法 (印刷スケール) を疑う。
キャリブ点は一直線に並ばないよう 3 点以上あると、机全体で精度が揃う (2 点だとその線から
離れた場所で誤差が増える)。--check で、キャリブ後に置いたキューブの基底座標を表示する。

画像を見ながら行うなら dataflow 版 (calibrate_node.py + dataflow_realsense_calib.yaml)。
"""

import argparse
import json
import math
import os
import sys
import time
from datetime import datetime

import numpy as np

import cube_pose

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.realsense import RealSense

N_FRAMES = 30      # 1 点あたり集めるフレーム数
MIN_HITS = 15      # そのうち検出成功が必要な数


def average_obs(samples):
    """静止したキューブの複数フレームを 1 つの観測にまとめる (隅点は画素位置の平均)。"""
    U, _, Vt = np.linalg.svd(np.mean([s["R_cam_cube"] for s in samples], axis=0))
    per_tag = {}
    for s in samples:
        for tag_id, c in s["corners"]:
            per_tag.setdefault(tag_id, []).append(c)
    return {
        "p_cam": np.median([s["p_cam"] for s in samples], axis=0),
        "R_cam_cube": U @ np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))]) @ Vt,
        # 半数以上のフレームで見えたタグだけ使う (ちらつく誤検出を除く)
        "corners": [(i, np.mean(cs, axis=0)) for i, cs in sorted(per_tag.items())
                    if len(cs) * 2 >= len(samples)],
    }


def summarize(samples, n_frames=None):
    """集めた検出結果を 1 つの観測にまとめて結果を表示する。検出不足なら None。"""
    n_frames = N_FRAMES if n_frames is None else n_frames
    if len(samples) < MIN_HITS:
        print(f"  検出 {len(samples)}/{n_frames} 枚 — 不足。照明・タグの見え方を確認して置き直す")
        return None
    obs = average_obs(samples)
    jitter = np.mean([np.std([c for s in samples for i, c in s["corners"] if i == tag_id], axis=0)
                      for tag_id, _ in obs["corners"]])
    print(f"  検出 {len(samples)}/{n_frames} 枚、タグ {[i for i, _ in obs['corners']]}、"
          f"隅点のばらつき {jitter:.2f} px")
    return obs


def capture(camera, detector):
    """キューブを静止させた状態で N_FRAMES 枚から姿勢を 1 つ得る。検出不足なら None。"""
    samples = []
    for _ in range(N_FRAMES):
        hit = detector.detect(camera.wait().color)
        if hit is not None:
            samples.append(hit)
    return summarize(samples)


def place_message(k, n, name, xyz) -> str:
    return (f"\n[{k}/{n} 回目] キューブを {name} に置く: "
            f"x = {xyz[0] * 1e3:.0f} mm, y = {xyz[1] * 1e3:.0f} mm (向き・上にする面は自由)")


def save_extrinsic(out_path, result):
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps({
        "_comment": "realsense_box/calibrate.py が生成。手で編集しない (再キャリブで上書き)",
        "calibrated_at": datetime.now().isoformat(timespec="seconds"),
        "R_base_cam": result["R_base_cam"].tolist(),
        "t_base_cam": result["t_base_cam"].tolist(),
        "table_z": result["table_z"],
        "reproj_rms_px": result["reproj_rms_px"],
    }, indent=2, ensure_ascii=False) + "\n")
    print(f"保存: {out_path}")


def run(camera, detector, points, edge, prompt=input):
    """キューブ 1 個を各キャリブ点へ順に置き直し、点ごとに Enter で撮る。全点そろったら計算。"""
    obs = []
    for k, (name, xyz) in enumerate(points, start=1):
        print(place_message(k, len(points), name, xyz))
        while True:
            prompt("  置いたら Enter ▶ ")
            pose = capture(camera, detector)
            if pose is not None:
                obs.append(pose)
                break
            print("  撮り直します。")
    print(f"\n[計算] {len(points)} 点の観測から外部パラメータを解いています…")
    return cube_pose.solve_extrinsic(detector, obs, [xyz for _, xyz in points], edge)


def report(result):
    R, t = result["R_base_cam"], result["t_base_cam"]
    print("\n=== 結果 ===")
    print(f"カメラ位置 (基底座標): ({t[0]:+.4f}, {t[1]:+.4f}, {t[2]:+.4f}) m")
    look = R @ np.array([0.0, 0.0, 1.0])
    print(f"視線方向 (基底座標):   ({look[0]:+.3f}, {look[1]:+.3f}, {look[2]:+.3f}) "
          f"— 水平から {math.degrees(math.asin(-look[2])):.1f}° 見下ろし")
    print(f"再投影誤差:            {result['reproj_rms_px']:.2f} px (隅点 {result['n_corners']} 個)")
    along, across = result["points_spread_mm"]
    print(f"キャリブ点の広がり:    {along:.0f} mm × {across:.0f} mm")
    if across < 0.2 * along:
        print("  注意: 点がほぼ一直線。その線から離れた場所ほど精度が落ちる — "
              "線から外れた点を CSV に足すと改善する")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true",
                    help="キャリブ済みの外部パラメータで、キューブの基底座標を表示し続ける")
    args = ap.parse_args()

    cfg = cube_pose.load_realsense_cfg(os.environ.get("ROBOT_CONFIG", "robot_config/rsarm_v0.json"))
    for key in ("cube_config", "calib_points", "extrinsic"):
        if key not in cfg:
            raise SystemExit(f"robot_config の perception.realsense.{key} が無い")
    cube_config = cube_pose.repo_path(cfg["cube_config"])
    out_path = cube_pose.repo_path(cfg["extrinsic"])
    edge = cube_pose.cube_edge_m(cube_config)

    try:
        camera = RealSense()
    except Exception as e:
        raise SystemExit(f"カメラを開けない: {e}\n(dataflow が動いていれば止める — realsense_camera がカメラを使っている)")
    print(f"カメラ: {camera.describe()}")
    detector = cube_pose.CubeDetector(cube_config, camera.intrinsics)
    try:
        if args.check:
            data = json.loads(out_path.read_text())
            R, t = np.array(data["R_base_cam"]), np.array(data["t_base_cam"])
            z_center = data["table_z"] + edge / 2.0
            print("キューブの基底座標を表示 (Ctrl-C で終了)")
            while True:
                obs = detector.detect(camera.wait().color)
                if obs is None:
                    print("  検出なし")
                else:
                    p, yaw, on_table = cube_pose.locate_on_table(detector, obs, R, t, z_center)
                    print(f"  ({p[0] * 1e3:+7.1f}, {p[1] * 1e3:+7.1f}, {p[2] * 1e3:+7.1f}) mm"
                          f"  yaw {math.degrees(yaw):+6.1f}°" + ("" if on_table else "  (机から浮いている)"))
                time.sleep(0.3)

        points = cube_pose.load_calib_points(cube_pose.repo_path(cfg["calib_points"]))
        print(f"キューブ一辺 {edge * 1e3:.2f} mm、キャリブ点 {len(points)} 点")
        result = run(camera, detector, points, edge)
        report(result)
        if input("\n保存しますか? [y/N] ").strip().lower() != "y":
            print("保存せず終了")
            return
        save_extrinsic(out_path, result)
    except KeyboardInterrupt:
        print()
    finally:
        camera.close()


if __name__ == "__main__":
    main()
