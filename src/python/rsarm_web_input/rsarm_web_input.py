"""rsarm_web_input — RSARM テレオペ用ブラウザ GUI (dora ノード)。

    ブラウザ (キー入力/XY プロット) ⇄ 本ノード ──drive_command──▶ rsarm_controller
    rsarm_controller ──tcp_state──▶ 本ノード (TCP 実測/目標/作業球 — 幾何の正本はコントローラ)

dataflow に run_node.bash 経由で spawn される (dataflow_rsarm*.yaml)。キー割当はブラウザ側
(矢印 = ±x/±y、W/S = ±z。ページにフォーカスしていれば OK)。ブラウザは押下状態を
100 ms ごとに POST /drive {x,y,z} で送り、本ノードは 20 ms tick で DriveCommand
(forward=x, yaw=y, height=z の読み替え) を送出する。ブラウザが 300 ms 黙ったら 0
(rsarm_controller 側にも同じ 300 ms ガードがあるので二重に安全)。

環境変数: RSARM_WEB_PORT (既定 8795。使用中なら +1 ずつ最大 10 個試す)
"""

import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.command_data_format import DriveCommand, pack_drive_command  # 自動生成
from lib.sensor_data_format import unpack_tcp_state  # 自動生成

DRIVE_TIMEOUT = 0.3  # [s] ブラウザ途絶で drive = 0

state_lock = threading.Lock()
drive = [0.0, 0.0, 0.0]
drive_rx = -1.0
tcp_json = b"{}"

HTML = (Path(__file__).parent / "rsarm_web_input.html").read_bytes()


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
    print(f"[rsarm_web_input] GUI: http://localhost:{port}/ "
          "(矢印 = ±x/±y, W/S = ±z。ページにフォーカス)")

    while True:
        event = node.next()
        if event is None or event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        if event["id"] == "tcp_state":
            ts = unpack_tcp_state(bytes(event["value"].to_pylist()))
            tcp_json = json.dumps({
                "tcp": [ts.x, ts.y, ts.z],
                "goal": [ts.goal_x, ts.goal_y, ts.goal_z],
                "P": [ts.center_x, ts.center_y, ts.center_z],
                "r_max": ts.r_max,
            }).encode()
        elif event["id"] == "tick":
            with state_lock:
                stale = drive_rx < 0 or time.monotonic() - drive_rx > DRIVE_TIMEOUT
                d = [0.0, 0.0, 0.0] if stale else list(drive)
            rec = DriveCommand(timestamp=time.monotonic(),
                               forward=d[0], yaw=d[1], height=d[2])
            node.send_output("drive_command",
                             pa.array(list(pack_drive_command(rec)), type=pa.uint8()))


if __name__ == "__main__":
    main()
