"""rsarm_policy — 学習した押し方策を RSARM で実行する (dora ノード)。

    DCM / isaac_sim ──motor_status──▶ 本ノード ──policy_command──▶ rsarm_controller
    rsarm_controller ──tcp_state / motor_commands──▶ 本ノード
    realsense_box / isaac_sim ──box_pose──▶ 本ノード
    realsense_camera ──image──▶ 本ノード (画像で学習した方策のとき、箱の位置の代わりに使う)
    本ノード ⇄ lerobot_ws/policy_server.py (ソケット。LeRobot は別の Python 環境なので方策はそちらで動く)

20 ms の tick ごとに、デモと同じ観測 (rsarm_sim/tasks/il_push/data.py の 22 次元) を組み立てて、方策が出した
「1 周期後の TCP ゴール x, y」を policy_command (TcpCommand) で送る。周期の間の補間・作業空間のクランプ・IK は
rsarm_controller が行う (RUN の run mode でのみ効く。XR の tcp_command の次に優先)。z はデモの作業高さに固定。

方策の推論は 1 回 30 ms 前後かかり 1 周期を超えるので、別スレッドで問い合わせる。方策は 1 回で先の何ステップ
ぶんものゴールを返す。tick j の観測から求めた計画の i 番目は tick j + i に送るゴールなので、応答が届いた時点の
tick に当たる所から使い、遅れたぶん (2 ステップ前後) の先頭は捨てる。問い合わせは execute ステップごと。

操作は本ノードのページ (http://<host>:8798/) の 開始 / 停止。先に foctive_robot_gui で RUN (run mode) にし、
lerobot_ws で `uv run policy_server.py outputs/<名前>` を起動しておく。開始でサーバーに繋ぎ、停止で切る
(サーバーは同時に 1 つしか相手にしないので、止めている間はシムの il_play.py が同じサーバーを使える)。
次のときは自分で止まる (アームはその場で止まる): rsarm_controller が RUN (run mode) でなくなった、
箱を見失ったまま RSARM_POLICY_BOX_TIMEOUT 秒たった、方策サーバーが切れた・応答が計画の残りより遅れた。
箱を一時的に見失っている間は、デモの記録と同じく最後に検出できた位置を使う。

画像で学習した方策 (convert_demos.py --image) のときは、箱の位置を使わず (検出できていなくてよい)、カメラ画像を
デモの記録と同じ手順で縮小して、観測と一緒にサーバーへ送る。画像が 0.3 秒途絶えたら止まる。

環境変数:
  RSARM_POLICY_SERVER       方策サーバー HOST[:PORT] (既定 127.0.0.1:8797)
  RSARM_POLICY_PORT         操作ページのポート (既定 8798)
  RSARM_POLICY_EXECUTE      計画を作り直す間隔 [ステップ] (既定 0 = 方策の n_action_steps。il_play.py の --execute)
  RSARM_POLICY_Z            送る TCP ゴールの z [m] (既定 -0.265 = デモの作業高さ = rsarm_controller の RSARM_Z_MIN)
  RSARM_POLICY_BOX_TIMEOUT  箱を見失ったまま動き続けてよい時間 [s] (既定 2.0。デモでは最長 1.1 s)
  ROBOT_CONFIG              軸の並びの確認用 (既定 robot_config/rsarm_v0.json)
"""

import json
import os
import queue
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import pyarrow as pa
from dora import Node

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, str(REPO / "lerobot_ws"))
import il_push  # lerobot_ws: rsarm_sim の il_push モジュールを Isaac Lab 無しで読み込む
from lib.axis_data_format import AXIS_ACT_SIZE, AXIS_REF_SIZE, unpack_axis_act, unpack_axis_ref  # 自動生成
from lib.command_data_format import TcpCommand, pack_tcp_command  # 自動生成
from lib.image_msg import decode_image
from lib.sensor_data_format import unpack_box_pose, unpack_tcp_state  # 自動生成

data = il_push.module("data")      # 観測の並び・FK (デモの変換と同じもの)
remote = il_push.module("remote")  # 方策サーバーとの通信形式

STALE = 0.3          # [s] tcp_state / motor_status がこれだけ途絶えたら止まる
EXTRA_STEPS = 6      # 作り直しの間隔に加えて貰っておくステップ数 (推論の遅れ 120 ms ぶんまで持つ)

PAGE = """<!doctype html><meta charset="utf-8"><title>rsarm_policy</title>
<style>body{font-family:sans-serif;margin:2em}button{font-size:1.5em;padding:.4em 1.2em;margin-right:.5em}
#s{margin-top:1em;font-size:1.1em;white-space:pre-line}</style>
<h2>rsarm_policy</h2>
<button onclick="fetch('/start',{method:'POST'})">開始</button>
<button onclick="fetch('/stop',{method:'POST'})">停止</button>
<div id="s"></div>
<script>
setInterval(async()=>{try{const s=await(await fetch('/state')).json();
document.getElementById('s').textContent=s.phase+'\\n'+s.message+'\\n'+s.detail}catch(e){}},200);
</script>
"""

state_lock = threading.Lock()
pending: list[str] = []       # ページのボタン → dora スレッドで処理
state_json = b"{}"


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def do_GET(self):
        body, ctype = ((state_json, "application/json") if self.path == "/state"
                       else (PAGE.encode(), "text/html"))
        self.send_response(200)
        self.send_header("Content-Type", f"{ctype}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        if self.path in ("/start", "/stop"):
            with state_lock:
                pending.append(self.path)
        self.send_response(204)
        self.end_headers()


class PolicyClient:
    """方策サーバーとのやり取り (別スレッド)。connect() / request() の結果は info / take() / error で見る。"""

    def __init__(self, address: str):
        self.address = address
        self.info = None        # 接続中ならサーバーが言う方策の情報
        self.error = ""         # 直近の失敗 (connect() で消える)
        self.latency = 0.0      # 直近の問い合わせの所要 [s]
        self._sock = None
        self._jobs: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self._plan = None
        self._left = 0          # 済んでいない仕事の数
        threading.Thread(target=self._work, daemon=True).start()

    @property
    def busy(self) -> bool:
        """接続・問い合わせ・切断のどれかが済んでいない。"""
        return self._left > 0

    def _submit(self, *job):
        with self._lock:
            self._left += 1
        self._jobs.put(job)

    def connect(self):
        self.error = ""
        self._submit("connect")

    def close(self):
        self._submit("close")

    def request(self, tick: int, history: np.ndarray, steps: int, images: np.ndarray | None = None):
        self._submit("plan", tick, history, steps, images)

    def take(self):
        """届いた計画 (問い合わせた tick, ゴール (steps, 2))。無ければ None。"""
        with self._lock:
            plan, self._plan = self._plan, None
        return plan

    def _drop(self):
        if self._sock is not None:
            self._sock.close()
        self._sock, self.info = None, None
        with self._lock:
            self._plan = None

    def _work(self):
        while True:
            job = self._jobs.get()
            try:
                if job[0] == "close":
                    self._drop()
                elif job[0] == "connect":
                    self._drop()
                    self._sock, info = remote.connect(self.address)
                    if "max_steps" not in info:
                        raise ConnectionError("policy_server.py が古い (起動し直す)")
                    # サーバーの最初の推論は遅い (GPU の準備で 0.3 s 前後)。動かす前に 1 回済ませておく
                    shape, image = (1, info["n_obs_steps"]), info.get("image")
                    remote.send(self._sock, {"steps": 1}, np.zeros(shape + (info["obs_dim"],)),
                                np.zeros(shape + (image["height"], image["width"], 3)) if image else None)
                    remote.recv(self._sock)
                    self.info = info
                elif self._sock is not None:
                    _, tick, history, steps, images = job
                    start = time.monotonic()
                    remote.send(self._sock, {"steps": steps}, history[None], None if images is None else images[None])
                    goals = remote.recv(self._sock)[1][0].copy()
                    self.latency = time.monotonic() - start
                    with self._lock:
                        self._plan = (tick, goals)
            except (OSError, ValueError) as e:
                self._drop()
                self.error = f"方策サーバー {self.address}: {e}"
            finally:
                with self._lock:
                    self._left -= 1


def main():
    global state_json
    cfg_path = REPO / os.environ.get("ROBOT_CONFIG", "robot_config/rsarm_v0.json")
    joint_names = [a["name"] for a in json.loads(cfg_path.read_text())["axes"]]
    if joint_names != data.JOINT_NAMES:
        sys.exit(f"[rsarm_policy] 軸の並び {joint_names} がデモ ({data.JOINT_NAMES}) と違う")
    n_axes = len(joint_names)
    execute_env = int(os.environ.get("RSARM_POLICY_EXECUTE", "0"))
    z_goal = float(os.environ.get("RSARM_POLICY_Z", "-0.265"))
    box_timeout = float(os.environ.get("RSARM_POLICY_BOX_TIMEOUT", "2.0"))
    client = PolicyClient(os.environ.get("RSARM_POLICY_SERVER", "127.0.0.1:8797"))

    port = int(os.environ.get("RSARM_POLICY_PORT", "8798"))
    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node = Node("rsarm_policy")
    print(f"[rsarm_policy] 操作ページ: http://localhost:{port}/ (方策サーバー {client.address})")

    # 最新の入力 (受信時刻は time.monotonic)
    joint_pos = np.zeros(n_axes)
    joint_vels: deque = deque(maxlen=10)      # 1 周期ぶん (500 Hz × 20 ms) の平均を観測にする (data.load_demo と同じ)
    joint_cmd = np.full(n_axes, np.nan)
    status_rx = tcp_rx = box_rx = -1e9
    goal = np.zeros(3)
    box = None                                # 最後に検出できた箱 (x, y, yaw)
    frame, frame_rx, frame_new = None, -1e9, False   # 最新のカメラ画像 (BGR、カメラの大きさ)
    image = images = None                     # 方策用に縮小した最新の画像と、その直近 n_obs_steps 枚
    camera = None                             # 実行中の方策が画像を使うなら、その大きさ (サーバーの info["image"])

    phase, message = "停止中", ""
    history = plan = None
    tick = plan_tick = request_tick = execute = steps = 0
    late = 0                                  # 計画の先頭を捨てたステップ数の最大 (表示用)

    def stop(why: str = ""):
        nonlocal phase, message, camera
        if phase != "停止中":
            client.close()
            camera = None
            print(f"[rsarm_policy] 停止{': ' + why if why else ''} ({tick} ステップ, 遅れ最大 {late} ステップ)")
        phase, message = "停止中", why

    def not_ready(now: float, policy_known: bool = True) -> str:
        """動かせない理由 (動かせるなら空)。policy_known=False: サーバーに繋ぐ前で、方策が画像を使うか
        箱の位置を使うかまだ分からないので、どちらの方策にも要るものだけを見る。"""
        if now - status_rx > STALE:
            return "motor_status が来ていない"
        if now - tcp_rx > STALE:
            return "rsarm_controller が RUN (run mode) でない"
        if not policy_known:
            return ""
        if camera:
            return "カメラ画像が来ていない" if now - frame_rx > STALE else ""
        if box is None:
            return "箱がまだ一度も検出できていない"
        if now - box_rx > box_timeout:
            return f"箱を {box_timeout:.0f} 秒見失った"
        return ""

    def send(engaged: int, xy=(0.0, 0.0)):
        tc = TcpCommand(timestamp=time.monotonic(), x=float(xy[0]), y=float(xy[1]), z=z_goal, engaged=engaged)
        node.send_output("policy_command", pa.array(np.frombuffer(pack_tcp_command(tc), dtype=np.uint8)))

    while True:
        event = node.next()
        if event is None or event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        now = time.monotonic()

        if event["id"] == "motor_status":
            buf = event["value"].to_numpy(zero_copy_only=False).tobytes()
            vel = np.zeros(n_axes)
            for i in range(min(n_axes, len(buf) // AXIS_ACT_SIZE)):
                act = unpack_axis_act(buf, i * AXIS_ACT_SIZE)
                joint_pos[i], vel[i] = act.position, act.velocity
            joint_vels.append(vel)
            status_rx = now

        elif event["id"] == "motor_commands":
            buf = event["value"].to_numpy(zero_copy_only=False).tobytes()
            for i in range(min(n_axes, len(buf) // AXIS_REF_SIZE)):
                joint_cmd[i] = unpack_axis_ref(buf, i * AXIS_REF_SIZE).ref_val

        elif event["id"] == "tcp_state":
            ts = unpack_tcp_state(event["value"].to_numpy(zero_copy_only=False).tobytes())
            goal[:] = ts.goal_x, ts.goal_y, ts.goal_z
            tcp_rx = now

        elif event["id"] == "box_pose":
            bp = unpack_box_pose(event["value"].to_numpy(zero_copy_only=False).tobytes())
            if bp.valid:
                box = (bp.x, bp.y, bp.yaw)
                box_rx = now

        elif event["id"] == "image":
            img, meta = decode_image(event)
            if meta["encoding"] == "bgr8":
                frame, frame_rx, frame_new = img.copy(), now, True   # 受信バッファは次のイベントで無効になる

        elif event["id"] == "tick":
            with state_lock:
                buttons, pending[:] = list(pending), []
            for b in buttons:
                if b == "/stop":
                    stop()
                elif phase == "停止中":
                    message = not_ready(now, policy_known=False)
                    if not message:
                        client.connect()
                        phase = "接続中"

            if phase == "接続中" and not client.busy:
                if client.info is None:
                    stop(client.error)
                else:
                    info = client.info
                    execute = execute_env or info["n_action_steps"]
                    steps = min(execute + EXTRA_STEPS, info["max_steps"])
                    camera = info.get("image")
                    history = plan = images = None
                    frame_new = True
                    tick = late = 0
                    phase, message = "実行中", info["name"]
                    print(f"[rsarm_policy] 開始: {info['name']} ({execute} ステップごとに作り直す"
                          f"{', カメラ画像を使う' if camera else ''})")

            if phase == "実行中":
                why = not_ready(now) or client.error
                if why:
                    stop(why)

            if phase != "実行中":
                send(0)
            else:
                # デモと同じ観測 (data.load_demo): 実測の関節角・その FK の TCP・コントローラのゴール・箱
                tcp = data.tcp_fk(joint_pos[None])[0]
                seen = box or (0.0, 0.0, 0.0)     # 画像の方策は箱の項を読まない
                obs = np.concatenate([
                    joint_pos - data.DEFAULT_JOINT_POS, np.mean(joint_vels, axis=0), joint_cmd - data.DEFAULT_JOINT_POS,
                    tcp, goal - tcp, seen[:2], [np.cos(4 * seen[2]), np.sin(4 * seen[2])]]).astype(np.float32)
                # 方策に渡すのは直近 n_obs_steps 回の観測。最初はデモの始まりと同じく同じ観測を並べる
                history = (np.repeat(obs[None], client.info["n_obs_steps"], axis=0) if history is None
                           else np.concatenate([history[1:], obs[None]]))
                if camera:
                    # デモの記録と同じ縮小: カメラ → 記録の大きさ → データセットの大きさ。画像は 30 Hz なので
                    # 新しいのが来ていない tick は前のを並べる (デモの変換と同じ)
                    if frame_new:
                        image = il_push.scale_image(frame, (camera["width"], camera["height"]), camera["source"])
                        frame_new = False
                    images = (np.repeat(image[None], client.info["n_obs_steps"], axis=0) if images is None
                              else np.concatenate([images[1:], image[None]]))
                new = client.take()
                if new is not None:
                    plan_tick, plan = new
                    late = max(late, tick - plan_tick)
                if not client.busy and (plan is None or tick - request_tick >= execute):
                    client.request(tick, history.copy(), steps, images.copy() if camera else None)
                    request_tick = tick
                if plan is None:                  # 最初の計画を待っている
                    send(0)
                elif tick - plan_tick >= len(plan):
                    stop(f"方策サーバーの応答が遅い ({client.latency * 1e3:.0f} ms)")
                    send(0)
                else:
                    send(1, plan[tick - plan_tick])
                tick += 1

            detail = (f"{tick * 0.02:.1f} s, 推論 {client.latency * 1e3:.0f} ms, 遅れ最大 {late} ステップ"
                      if phase == "実行中" else "")
            if box is not None and not camera and now - box_rx > 0.2:
                detail += f" 箱を見失っている ({now - box_rx:.1f} s)"
            state_json = json.dumps({"phase": phase, "message": message, "detail": detail}).encode()

    client.close()


if __name__ == "__main__":
    main()
