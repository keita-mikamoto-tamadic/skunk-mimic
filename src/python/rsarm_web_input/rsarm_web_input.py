"""rsarm_web_input — RSARM テレオペ用ブラウザ GUI + 学習デモ記録 (dora ノード)。

    ブラウザ (キー入力/XY プロット/記録ボタン) ⇄ 本ノード ──drive_command──▶ rsarm_controller
    rsarm_controller ──tcp_state──▶ 本ノード (TCP 実測/目標/作業球 — 幾何の正本はコントローラ)
    DCM / isaac_sim ──motor_status──▶ 本ノード (記録用の関節状態)
    isaac_sim / realsense_box ──box_pose──▶ 本ノード (箱位置: シム真値 or RealSense 推定)
    本ノード ──home_command──▶ rsarm_controller (初期姿勢ボタン → 再ホーミング)

dataflow に run_node.bash 経由で spawn される (dataflow_rsarm*.yaml)。キー割当はブラウザ側
(矢印 = ±x/±y、W/S = ±z。ページにフォーカスしていれば OK)。ブラウザは押下状態を
100 ms ごとに POST /drive {x,y,z} で送り、本ノードは 20 ms tick で DriveCommand
(forward=x, yaw=y, height=z の読み替え) を送出する。ブラウザが 300 ms 黙ったら 0
(rsarm_controller 側にも同じ 300 ms ガードがあるので二重に安全)。

記録 (teleop_rsarm.py の記録 GUI の dora 版): ●スタート → ■ゴール(保存) / ✕破棄。
motor_status イベントごとに 1 サンプル: t, joint_pos, joint_vel + 最新の tcp/goal/drive/box。
box は BoxPose [x,y,z,yaw] (box_valid=0 の間は直前値のまま。未受信なら nan)。
⌂初期姿勢は home_command を送り、rsarm_controller が servo on 時と同じ補間で
initial_position へ戻る (記録中なら破棄)。箱の位置はブリッジが出していないので未記録
(Isaac 側 teleop_rsarm.py の npz と違い box なし。action の代わりに goal を保存)。

環境変数:
  RSARM_WEB_PORT   既定 8795 (使用中なら +1 ずつ最大 10 個試す)
  RSARM_DEMO_DIR   npz 保存先の親 (既定 docker_ws/docker_isaaclab/src/rsarm_sim/data/demos)。
                   dataflow 実行 1 回ごとに直下へ run_YYYYmmdd_HHMMSS/ を作り (初回保存時)、
                   その回のエピソードは demo_001.npz, demo_002.npz, ... とベタ置き
  ROBOT_CONFIG     joint_names の取得元 (既定 robot_config/rsarm_v0.json)
  FOCTIVE_ROBOT_GUI_PORT  緊急サーボ OFF (Esc / ボタン) の送り先 = foctive_robot_gui のポート (既定 8790)
"""

import json
import os
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.axis_data_format import AXIS_ACT_SIZE, unpack_axis_act  # 自動生成
from lib.command_data_format import DriveCommand, pack_drive_command  # 自動生成
from lib.sensor_data_format import unpack_box_pose, unpack_tcp_state  # 自動生成

DRIVE_TIMEOUT = 0.3  # [s] ブラウザ途絶で drive = 0

REPO = Path(__file__).resolve().parents[3]

state_lock = threading.Lock()
drive = [0.0, 0.0, 0.0]
drive_rx = -1.0
tcp_json = b"{}"
cmds_pending: list[str] = []   # ブラウザのボタン → dora スレッドで処理

# 緊急サーボ OFF は foctive_robot_gui (状態機械の操作パネル) へ送る。ページにそのポートを埋める
HTML = (Path(__file__).parent / "rsarm_web_input.html").read_bytes().replace(
    b"__ROBOT_GUI_PORT__", os.environ.get("FOCTIVE_ROBOT_GUI_PORT", "8790").encode())


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def do_GET(self):
        body, ctype = ((tcp_json, "application/json") if self.path == "/state"
                       else (HTML, "text/html"))
        self.send_response(200)
        self.send_header("Content-Type", f"{ctype}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        global drive_rx
        if self.path in ("/start", "/goal", "/abort", "/home"):
            with state_lock:
                cmds_pending.append(self.path)
        else:
            n = int(self.headers.get("Content-Length", 0))
            try:
                d = json.loads(self.rfile.read(n) or b"{}")
                with state_lock:
                    drive[0] = max(-1.0, min(1.0, float(d.get("x", 0.0))))
                    drive[1] = max(-1.0, min(1.0, float(d.get("y", 0.0))))
                    drive[2] = max(-1.0, min(1.0, float(d.get("z", 0.0))))
                    drive_rx = time.monotonic()
            except (ValueError, TypeError):
                pass
        self.send_response(204)
        self.end_headers()


def start_server() -> int:
    base = int(os.environ.get("RSARM_WEB_PORT", "8795"))
    for port in range(base, base + 10):
        try:
            server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        except OSError:
            continue
        threading.Thread(target=server.serve_forever, daemon=True).start()
        return port
    raise RuntimeError(f"ports {base}..{base + 9} が全て使用中")


def main():
    global tcp_json, drive_rx
    port = start_server()
    node = Node("rsarm_web_input")

    demo_root = Path(os.environ.get(
        "RSARM_DEMO_DIR", REPO / "docker_ws/docker_isaaclab/src/rsarm_sim/data/demos"))
    run_dir = demo_root / f"run_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    cfg_path = REPO / os.environ.get("ROBOT_CONFIG", "robot_config/rsarm_v0.json")
    joint_names = [a["name"] for a in json.loads(cfg_path.read_text())["axes"]]
    n_axes = len(joint_names)

    print(f"[rsarm_web_input] GUI: http://localhost:{port}/ "
          "(矢印 = ±x/±y, W/S = ±z。ページにフォーカス)")
    print(f"[rsarm_web_input] 記録保存先: {run_dir} (初回保存時に作成)")

    # 記録状態 (dora スレッドのみが触る)
    recording = False
    rec: dict[str, list] = {}
    episodes = 0
    t0 = 0.0
    tcp = goal = None            # 最新の tcp_state
    extra = {}                   # /state に足す描画情報 (P, r_max)
    box = [float("nan")] * 4     # 最新の box_pose [x,y,z,yaw]
    box_valid = 0

    def rec_save():
        nonlocal recording, episodes
        recording = False
        n = len(rec.get("t", []))
        if n == 0:
            return
        run_dir.mkdir(parents=True, exist_ok=True)
        path = run_dir / f"demo_{episodes + 1:03d}.npz"
        np.savez(path, t=np.array(rec["t"]),
                 joint_pos=np.array(rec["qpos"]), joint_vel=np.array(rec["qvel"]),
                 tcp=np.array(rec["tcp"]), goal=np.array(rec["goal"]),
                 drive=np.array(rec["drive"]), box=np.array(rec["box"]),
                 box_valid=np.array(rec["box_valid"], dtype=np.uint8),
                 joint_names=np.array(joint_names))
        episodes += 1
        print(f"[rsarm_web_input] ■ 保存: {path.name} ({n} サンプル)")

    while True:
        event = node.next()
        if event is None or event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue

        if event["id"] == "tcp_state":
            ts = unpack_tcp_state(bytes(event["value"].to_pylist()))
            tcp = [ts.x, ts.y, ts.z]
            goal = [ts.goal_x, ts.goal_y, ts.goal_z]
            extra = {"P": [ts.center_x, ts.center_y, ts.center_z], "r_max": ts.r_max}

        elif event["id"] == "box_pose":
            bp = unpack_box_pose(bytes(event["value"].to_pylist()))
            box_valid = bp.valid
            if bp.valid:
                box = [bp.x, bp.y, bp.z, bp.yaw]

        elif event["id"] == "motor_status":
            if not recording or tcp is None:
                continue
            buf = bytes(event["value"].to_pylist())
            q = [0.0] * n_axes
            dq = [0.0] * n_axes
            for i in range(min(n_axes, len(buf) // AXIS_ACT_SIZE)):
                act = unpack_axis_act(buf, i * AXIS_ACT_SIZE)
                q[i], dq[i] = act.position, act.velocity
            with state_lock:
                d = list(drive)
            rec["t"].append(time.monotonic() - t0)
            rec["qpos"].append(q)
            rec["qvel"].append(dq)
            rec["tcp"].append(tcp)
            rec["goal"].append(goal)
            rec["drive"].append(d)
            rec["box"].append(list(box))
            rec["box_valid"].append(box_valid)

        elif event["id"] == "tick":
            with state_lock:
                stale = drive_rx < 0 or time.monotonic() - drive_rx > DRIVE_TIMEOUT
                d = [0.0, 0.0, 0.0] if stale else list(drive)
                cmds, cmds_pending[:] = list(cmds_pending), []
            for c in cmds:
                if c == "/start" and not recording:
                    rec.clear()
                    rec.update(t=[], qpos=[], qvel=[], tcp=[], goal=[], drive=[],
                               box=[], box_valid=[])
                    t0 = time.monotonic()
                    recording = True
                    print("[rsarm_web_input] ● 記録開始")
                elif c == "/goal" and recording:
                    rec_save()
                elif c == "/abort" and recording:
                    recording = False
                    print(f"[rsarm_web_input] ✕ 中断: {len(rec.get('t', []))} サンプル破棄")
                    rec.clear()
                elif c == "/home":
                    if recording:
                        recording = False
                        print(f"[rsarm_web_input] 記録破棄 ({len(rec.get('t', []))} サンプル) "
                              "→ 初期姿勢へ")
                        rec.clear()
                    node.send_output("home_command", pa.array([1], type=pa.uint8()))

            dc = DriveCommand(timestamp=time.monotonic(),
                              forward=d[0], yaw=d[1], height=d[2])
            node.send_output("drive_command",
                             pa.array(list(pack_drive_command(dc)), type=pa.uint8()))
            if tcp is not None:
                tcp_json = json.dumps({
                    "tcp": tcp, "goal": goal, **extra,
                    "box": box[:2] if box_valid else None,
                    "recording": recording,
                    "n_samples": len(rec.get("t", [])) if recording else 0,
                    "episodes": episodes,
                }).encode()


if __name__ == "__main__":
    main()
