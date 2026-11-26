"""rsarm_web_input — RSARM テレオペ用ブラウザ GUI + 学習デモ記録 (dora ノード)。

    ブラウザ (キー入力/XY プロット/記録ボタン) ⇄ 本ノード ──drive_command──▶ rsarm_controller
    rsarm_controller ──tcp_state──▶ 本ノード (TCP 実測/目標/作業球 — 幾何の正本はコントローラ)
    DCM / isaac_sim ──motor_status──▶ 本ノード (記録用の関節状態)
    rsarm_controller ──motor_commands──▶ 本ノード (記録用の関節指令角)
    isaac_sim / realsense_box ──box_pose──▶ 本ノード (箱位置: シム真値 or RealSense 推定)
    本ノード ──home_command──▶ rsarm_controller (初期姿勢ボタン → 再ホーミング)
    realsense_camera ──image──▶ 本ノード (配線してあれば、ページにカメラ画像を出し、記録中は保存もする)

dataflow に run_node.bash 経由で spawn される (dataflow_rsarm*.yaml)。キー割当はブラウザ側
(矢印 = ±x/±y、W/S = ±z。ページにフォーカスしていれば OK)。ブラウザは押下状態を
100 ms ごとに POST /drive {x,y,z} で送り、本ノードは 20 ms tick で DriveCommand
(forward=x, yaw=y, height=z の読み替え) を送出する。ブラウザが 300 ms 黙ったら 0
(rsarm_controller 側にも同じ 300 ms ガードがあるので二重に安全)。

記録 (teleop_rsarm.py の記録 GUI の dora 版): ●スタート → ■ゴール(保存) / ✕破棄。
motor_status イベントごとに 1 サンプル: t, joint_pos, joint_vel + 最新の joint_cmd/tcp/goal/drive/box。
joint_cmd は関節の位置指令 [rad] (motor_commands の ref_val)。その実測値を測った時点でモータが
保持していた指令 = 1 周期前に送られたもの。motor_commands を配線していない dataflow では nan。
tcp は指令角の FK で goal と同じ値 (実測の TCP が要るなら joint_pos から FK で求める)。
box は BoxPose [x,y,z,yaw] (box_valid=0 の間は直前値のまま。未受信なら nan)。
⌂初期姿勢は home_command を送り、rsarm_controller が servo on 時と同じ補間で
initial_position へ戻る (記録中なら破棄)。箱の位置はブリッジが出していないので未記録
(Isaac 側 teleop_rsarm.py の npz と違い box なし。action の代わりに goal を保存)。

画像の記録 (image 入力を配線した dataflow のみ): ●スタート〜■ゴールの間に届いた画像を縮小して
JPEG にし、demo_NNN.npz と同じ時刻軸で demo_NNN_image.npz に保存する (✕破棄・⌂初期姿勢では捨てる):
    t       (N,)   各画像の時刻 [s] — demo_NNN.npz の t と同じ原点
    jpeg    (M,)   全画像の JPEG バイト列を連結したもの (uint8)
    offset  (N+1,) i 枚目 = jpeg[offset[i]:offset[i+1]] → cv2.imdecode(..., cv2.IMREAD_COLOR) で BGR
    width, height, quality, fx, fy, cx, cy, distortion (保存サイズに換算した内部パラメータ)
    truncated      1 = 上限に達して途中で画像の保存を打ち切った (関節などの記録は続く)
1 デモの画像が RSARM_DEMO_IMAGE_MAX_MB を超えたら、以降の画像は保存しない。

カメラ画像の表示 (image 入力を配線した dataflow のみ): ページの右側に、保存と同じ大きさ・品質の画像を
GET /camera (MJPEG) で流す。箱の推定位置を重ねる (表示だけ。保存する画像には描かない):
緑の丸 + 線 = 検出中 (線は yaw の向き)、赤の丸 = ロスト中 (最後に検出できた位置)。
印を出すには ROBOT_CONFIG の realsense.extrinsic (カメラの外部パラメータ) が要る。
ページを開いている間だけ変換する (誰も見ておらず記録中でもなければ、画像には触らない)。

環境変数:
  RSARM_WEB_PORT   既定 8795 (使用中なら +1 ずつ最大 10 個試す)
  RSARM_DEMO_DIR   npz 保存先の親 (既定 docker_ws/docker_isaaclab/src/rsarm_sim/data/demos)。
                   dataflow 実行 1 回ごとに直下へ run_YYYYmmdd_HHMMSS/ を作り (初回保存時)、
                   その回のエピソードは demo_001.npz, demo_002.npz, ... とベタ置き
  RSARM_DEMO_IMAGE_SIZE    保存する画像の大きさ (既定 640x360)
  RSARM_DEMO_IMAGE_JPEG    JPEG 品質 1〜100 (既定 85)
  RSARM_DEMO_IMAGE_MAX_MB  1 デモあたりの画像の上限 [MB] (既定 100。0 で画像を保存しない)
  ROBOT_CONFIG     joint_names の取得元 (既定 robot_config/rsarm_v0.json)
  FOCTIVE_ROBOT_GUI_PORT  緊急サーボ OFF (Esc / ボタン) の送り先 = foctive_robot_gui のポート (既定 8790)
"""

import json
import os
import queue
import socket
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
from lib.axis_data_format import AXIS_ACT_SIZE, AXIS_REF_SIZE, unpack_axis_act, unpack_axis_ref  # 自動生成
from lib.command_data_format import DriveCommand, pack_drive_command  # 自動生成
from lib.image_msg import decode_image, intrinsics_of
from lib.sensor_data_format import unpack_box_pose, unpack_tcp_state  # 自動生成

DRIVE_TIMEOUT = 0.3  # [s] ブラウザ途絶で drive = 0

REPO = Path(__file__).resolve().parents[3]

state_lock = threading.Lock()
drive = [0.0, 0.0, 0.0]
drive_rx = -1.0
tcp_json = b"{}"
cmds_pending: list[str] = []   # ブラウザのボタン → dora スレッドで処理
images = None                  # ImageRecorder (main で作る。HTTP スレッドは /camera で使う)

# 緊急サーボ OFF は foctive_robot_gui (状態機械の操作パネル) へ送る。ページにそのポートを埋める
HTML = (Path(__file__).parent / "rsarm_web_input.html").read_bytes().replace(
    b"__ROBOT_GUI_PORT__", os.environ.get("FOCTIVE_ROBOT_GUI_PORT", "8790").encode())


def load_extrinsic():
    """カメラの外部パラメータ (R_base_cam, t_base_cam)。設定が無い・未キャリブなら None。"""
    try:
        cfg = json.loads((REPO / os.environ.get("ROBOT_CONFIG", "robot_config/rsarm_v0.json")).read_text())
        data = json.loads((REPO / cfg["realsense"]["extrinsic"]).read_text())
        return np.array(data["R_base_cam"]), np.array(data["t_base_cam"])
    except (OSError, KeyError, ValueError):
        return None


def scale_intrinsics(k: dict, sx: float, sy: float) -> dict:
    """内部パラメータを縮小後の画像に換算する (画素中心 = 整数 + 0.5 の約束を保つ)。"""
    return {"fx": k["fx"] * sx, "fy": k["fy"] * sy,
            "cx": (k["cx"] + 0.5) * sx - 0.5, "cy": (k["cy"] + 0.5) * sy - 0.5, "dist": k["dist"]}


def draw_box(cv2, img: np.ndarray, box, extrinsic, intr):
    """箱の推定位置 box = (x, y, z, yaw, valid) [ロボット基底] を画像に重ねる。"""
    x, y, z, yaw, valid = box
    color = (0, 255, 0) if valid else (0, 0, 255)
    if not valid:
        cv2.putText(img, "LOST", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(img, "LOST", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
    if extrinsic is None or intr is None:
        return
    R_bc, t_bc = extrinsic
    p = np.array([x, y, z])
    tip = p + 0.04 * np.array([np.cos(yaw), np.sin(yaw), 0.0])     # yaw の向きに 4 cm
    cam = (np.stack([p, tip]) - t_bc) @ R_bc          # 基底 → カメラ (行ベクトルなので R^T を右から)
    if cam[:, 2].min() < 0.05:                        # カメラの後ろ
        return
    K = np.array([[intr["fx"], 0, intr["cx"]], [0, intr["fy"], intr["cy"]], [0, 0, 1]])
    uv, _ = cv2.projectPoints(cam, np.zeros(3), np.zeros(3), K, np.array(intr["dist"], dtype=float))
    (u0, v0), (u1, v1) = np.round(uv.reshape(2, 2)).astype(int)
    cv2.circle(img, (u0, v0), 7, color, 2)
    if valid:
        cv2.line(img, (u0, v0), (u1, v1), color, 2)


class ImageRecorder:
    """カメラ画像を縮小 + JPEG にして、記録中は溜め、ページを開いている間は表示用に配る。

    縮小と圧縮 (1 枚 2〜3 ms) は別スレッドで行う: dora のイベントループで行うと、その間
    motor_status の受信が遅れて関節サンプルの時刻が乱れるため。追いつかない分は捨てる。
    """

    def __init__(self):
        w, _, h = os.environ.get("RSARM_DEMO_IMAGE_SIZE", "640x360").partition("x")
        self.size = (int(w), int(h))
        self.quality = int(os.environ.get("RSARM_DEMO_IMAGE_JPEG", "85"))
        self.max_bytes = int(float(os.environ.get("RSARM_DEMO_IMAGE_MAX_MB", "100")) * 1e6)
        self.enabled = self.max_bytes > 0
        self._q: queue.Queue = queue.Queue(maxsize=4)
        self._lock = threading.Lock()
        self._gen = 0          # 記録の世代。破棄・保存で進め、古い世代の画像は捨てる
        self._reset()
        # 表示 (GET /camera)
        self.clients = 0       # 見ているブラウザの数。0 なら表示用の変換をしない
        self.last_rx = -1e9    # 最後に画像を受けた時刻 (ページがカメラ欄を出すかどうかに使う)
        self.box = None        # 最新の箱位置 (x, y, z, yaw, valid)。一度も検出できていなければ None
        self.extrinsic = load_extrinsic()
        self._view_cond = threading.Condition()
        self._view = (0, b"")  # (通し番号, 表示用 JPEG)
        self.working = True    # False = cv2 が無く、記録も表示もできない
        threading.Thread(target=self._work, daemon=True).start()

    def _reset(self):
        self.t: list[float] = []
        self.jpeg: list[bytes] = []
        self.nbytes = 0
        self.dropped = 0
        self.full = False
        self.intrinsics = None
        self.src_size = None

    def start(self):
        with self._lock:
            self._gen += 1
            self._reset()

    def push(self, t: float | None, event):
        """dora スレッドから。t = 記録中ならその時刻、記録中でなければ None。
        画像を複製してキューへ (受信バッファは次のイベントで無効になる)。"""
        self.last_rx = time.monotonic()
        rec = t is not None and self.enabled and not self.full
        if not self.working or (not rec and self.clients == 0):
            return
        img, meta = decode_image(event)
        if meta["encoding"] != "bgr8":
            return
        try:
            self._q.put_nowait((self._gen, t if rec else None, img.copy(), intrinsics_of(meta)))
        except queue.Full:
            if rec:
                self.dropped += 1

    def _work(self):
        try:
            import cv2
        except ImportError as e:
            print(f"[rsarm_web_input] 画像は保存も表示もしない (cv2 が無い: {e})")
            self.enabled = self.working = False
            return
        params = [cv2.IMWRITE_JPEG_QUALITY, self.quality]
        while True:
            gen, t, img, intr = self._q.get()
            try:
                small = img if (img.shape[1], img.shape[0]) == self.size else cv2.resize(
                    img, self.size, interpolation=cv2.INTER_AREA)
                ok, buf = cv2.imencode(".jpg", small, params)
                if not ok:
                    continue
                if t is not None:
                    self._store(gen, t, buf.tobytes(), intr, (img.shape[1], img.shape[0]))
                if self.clients > 0:
                    box = self.box
                    if box is not None:     # 印は表示用の複製にだけ描く (保存する画像には描かない)
                        view = small.copy()
                        k = intr and scale_intrinsics(intr, self.size[0] / img.shape[1],
                                                      self.size[1] / img.shape[0])
                        draw_box(cv2, view, box, self.extrinsic, k)
                        ok, buf = cv2.imencode(".jpg", view, params)
                    with self._view_cond:
                        self._view = (self._view[0] + 1, buf.tobytes())
                        self._view_cond.notify_all()
            except Exception as e:          # 1 枚の不具合でスレッドを止めない
                print(f"[rsarm_web_input] 画像の変換に失敗: {type(e).__name__}: {e}")
            finally:
                self._q.task_done()

    def _store(self, gen: int, t: float, jpeg: bytes, intr, src_size):
        with self._lock:
            if gen != self._gen or self.full:
                return
            if self.nbytes + len(jpeg) > self.max_bytes:
                self.full = True
                print(f"[rsarm_web_input] 画像が上限 {self.max_bytes / 1e6:.0f} MB に達した "
                      f"({len(self.t)} 枚, {t:.1f} s) — 以降の画像は保存しない (関節などは記録を続ける)")
                return
            self.t.append(t)
            self.jpeg.append(jpeg)
            self.nbytes += len(jpeg)
            self.intrinsics = intr
            self.src_size = src_size

    def wait_view(self, seq: int, timeout: float) -> tuple:
        """通し番号が seq より新しい表示用 JPEG を待つ。(番号, JPEG)。時間切れなら番号は seq のまま。"""
        with self._view_cond:
            self._view_cond.wait_for(lambda: self._view[0] != seq, timeout)
            return self._view

    def discard(self):
        with self._lock:
            self._gen += 1
            self._reset()

    def save(self, path: Path) -> tuple:
        """溜めた画像を path に保存し (0 枚なら書かない)、(枚数, バイト数, 捨てた数, 打ち切り) を返す。"""
        if self.working:
            self._q.join()      # 変換待ちの数枚を済ませる
        with self._lock:
            self._gen += 1
            n = len(self.t)
            if n > 0:
                extra = {}
                if self.intrinsics:
                    k = scale_intrinsics(self.intrinsics, self.size[0] / self.src_size[0],
                                         self.size[1] / self.src_size[1])
                    extra = dict(fx=k["fx"], fy=k["fy"], cx=k["cx"], cy=k["cy"],
                                 distortion=np.array(k["dist"]))
                np.savez(path, t=np.array(self.t),
                         jpeg=np.frombuffer(b"".join(self.jpeg), dtype=np.uint8),
                         offset=np.cumsum([0] + [len(b) for b in self.jpeg]),
                         width=self.size[0], height=self.size[1], quality=self.quality,
                         truncated=np.uint8(self.full), **extra)
            info = (n, self.nbytes, self.dropped, self.full)
            self._reset()
        return info


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def camera(self):
        """GET /camera: 表示用 JPEG を MJPEG (multipart/x-mixed-replace) で流し続ける。"""
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        images.clients += 1
        try:
            self.wfile.write(b"--frame\r\n")
            seq, idle = 0, 0.0
            while idle < 5.0:               # 画像が 5 秒来なければ閉じる (ページ側が繋ぎ直す)
                new, jpeg = images.wait_view(seq, 0.5)
                if new == seq:
                    idle += 0.5
                    continue
                seq, idle = new, 0.0
                # 区切りを画像の直後に送る: ブラウザは次の区切りを見てから 1 枚を表示するので、
                # 次の画像と一緒に送ると表示が 1 枚ぶん (33 ms) 遅れる
                self.wfile.write(b"Content-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpeg)
                                 + jpeg + b"\r\n--frame\r\n")
        except OSError:                     # ブラウザが閉じた
            pass
        finally:
            images.clients -= 1

    def do_GET(self):
        if self.path.split("?")[0] == "/camera":
            self.camera()
            return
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
    global tcp_json, drive_rx, images
    images = ImageRecorder()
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
    q_cmd = [float("nan")] * n_axes   # 最新の関節指令角 (motor_commands 未受信なら nan)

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
                 joint_cmd=np.array(rec["qcmd"]),
                 tcp=np.array(rec["tcp"]), goal=np.array(rec["goal"]),
                 drive=np.array(rec["drive"]), box=np.array(rec["box"]),
                 box_valid=np.array(rec["box_valid"], dtype=np.uint8),
                 joint_names=np.array(joint_names))
        n_img, nbytes, dropped, full = images.save(run_dir / f"demo_{episodes + 1:03d}_image.npz")
        episodes += 1
        print(f"[rsarm_web_input] ■ 保存: {path.name} ({n} サンプル)"
              + (f" + 画像 {n_img} 枚 {nbytes / 1e6:.1f} MB"
                 + (f" (変換が追いつかず {dropped} 枚を捨てた)" if dropped else "")
                 + (" (上限で打ち切り)" if full else "") if n_img else ""))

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
            if not np.isnan(box[0]):        # 画像に重ねる印 (ロスト中は最後に検出できた位置)
                images.box = (*box, box_valid)

        elif event["id"] == "image":
            images.push(time.monotonic() - t0 if recording else None, event)

        elif event["id"] == "motor_commands":
            buf = event["value"].to_numpy(zero_copy_only=False).tobytes()
            for i in range(min(n_axes, len(buf) // AXIS_REF_SIZE)):
                q_cmd[i] = unpack_axis_ref(buf, i * AXIS_REF_SIZE).ref_val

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
            rec["qcmd"].append(list(q_cmd))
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
                    rec.update(t=[], qpos=[], qvel=[], qcmd=[], tcp=[], goal=[], drive=[],
                               box=[], box_valid=[])
                    t0 = time.monotonic()
                    images.start()
                    recording = True
                    print("[rsarm_web_input] ● 記録開始")
                elif c == "/goal" and recording:
                    rec_save()
                elif c == "/abort" and recording:
                    recording = False
                    print(f"[rsarm_web_input] ✕ 中断: {len(rec.get('t', []))} サンプル破棄")
                    rec.clear()
                    images.discard()
                elif c == "/home":
                    if recording:
                        recording = False
                        print(f"[rsarm_web_input] 記録破棄 ({len(rec.get('t', []))} サンプル) "
                              "→ 初期姿勢へ")
                        rec.clear()
                        images.discard()
                    node.send_output("home_command", pa.array([1], type=pa.uint8()))

            dc = DriveCommand(timestamp=time.monotonic(),
                              forward=d[0], yaw=d[1], height=d[2])
            node.send_output("drive_command",
                             pa.array(list(pack_drive_command(dc)), type=pa.uint8()))
            camera = time.monotonic() - images.last_rx < 1.0 and images.working
            if tcp is None:
                tcp_json = json.dumps({"camera": camera}).encode()
            else:
                tcp_json = json.dumps({
                    "tcp": tcp, "goal": goal, **extra, "camera": camera,
                    "box": box[:2] if box_valid else None,
                    "recording": recording,
                    "n_samples": len(rec.get("t", [])) if recording else 0,
                    "n_images": len(images.t) if recording else 0,
                    "image_full": images.full,
                    "episodes": episodes,
                }).encode()


if __name__ == "__main__":
    main()
