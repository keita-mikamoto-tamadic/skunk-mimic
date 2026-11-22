"""FOCTIVE ロボット操作 GUI ノード (foctive_robot_gui)。

rsarm_controller (RSARM 版の RCM) の操作パネル。状態機械と補間軌道は全て
rsarm_controller が持ち、このノードは操作 (ArmCommand) を送って状態 (ArmStatus) と
motor_status を表示するだけ。指令値は一切作らない。

  ブラウザ ──HTTP──▶ foctive_robot_gui ──arm_command──▶ rsarm_controller ──motor_commands──▶ DCM
                            ▲──────────── arm_status ──────────┘
                            ▲──────────── motor_status (表示用) ───────────────────────────────┘

操作 (遷移ガードは rsarm_controller が正本。ここでは即時エラー表示のためにミラーするだけ):
  サーボOFF (緊急、常時) / サーボON (OFF) / STOP (OFF 以外、その場で保持) /
  READY STEP1 (STOP: kp_scale 0.3 / kd_scale 0.1 で初期姿勢へ) /
  READY STEP2 (STEP1 完了: kp/kd scale を robot_config の既定値へ) / RUN (STEP2 完了) /
  モード run/debug (RUN 以外) / kp/kd scale (初期姿勢遷移完了後・STOP・RUN) /
  debug 目標 (pos / FF トルク / 所要時間 → 最小ジャーク軌道、debug mode の RUN 中) /
  重力補償の倍率 (0.01 刻み・0 以上、初期値は robot_config の grav_scale。常時変更可) /
  サイン波 開始・停止 (反対側の端 pos / 周期 → 今の指令位置との間を往復、debug-sin mode の RUN 中)

環境変数:
  FOCTIVE_ROBOT_GUI_PORT   HTTP ポート (既定 8790)
  ROBOT_CONFIG             robot_config JSON (軸名・リミット表示用。相対パスはリポジトリルート基準)
"""

import json
import os
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.axis_data_format import AXIS_ACT_SIZE, unpack_axis_act  # noqa: E402  自動生成
from lib.command_data_format import (  # noqa: E402  自動生成(command_data.json 正本)
    ARM_STATUS_SIZE, ArmCommand, pack_arm_command, unpack_arm_status,
)
from lib import robot_config  # noqa: E402

PORT = int(os.environ.get("FOCTIVE_ROBOT_GUI_PORT", "8790"))
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
HTML_PATH = os.path.join(SCRIPT_DIR, "foctive_robot_gui.html")
PROJECT_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", "..", ".."))

LINK_TIMEOUT_S = 0.5
READY_RAMP_TIME = float(os.environ.get("RSARM_READY_RAMP_TIME", "3.0"))  # 表示用 (正本は rsarm_controller)

# ArmCommand.op (rsarm_controller の ArmOp と一致)
OPS = {"servo_off": 1, "servo_on": 2, "stop": 3, "ready1": 4, "ready2": 5, "run": 6}
OP_SET_MODE, OP_SET_GAIN, OP_SET_TARGET, OP_SIN_START, OP_SIN_STOP, OP_SET_GRAV = 7, 8, 9, 10, 11, 12
MODES = {"run": 0, "debug": 1, "sin": 2}
MODE_NAMES = {v: k for k, v in MODES.items()}
STATE_NAMES = {0: "OFF", 1: "STOP", 2: "READY", 3: "RUN"}
ERRORS = {1: "fault 検出で OFF", 2: "rsarm_controller が操作を拒否 (ログ参照)"}
NAN = float("nan")


def _load_config():
    path = os.environ.get("ROBOT_CONFIG", "robot_config/rsarm_v0.json")
    if not os.path.isabs(path):
        path = os.path.join(PROJECT_ROOT, path)
    return robot_config.load_from_file(path)


CFG = _load_config()
AXES = CFG.axes
N = len(AXES)


def opt(v):
    """JSON の数値 → float、None/非数値 → NaN (= 変更しない)。"""
    return float(v) if isinstance(v, (int, float)) else NAN


def arm_command(op, **kw):
    """未指定の数値フィールドは NaN (= 変更しない) で埋めた ArmCommand。"""
    base = dict(kp_scale=NAN, kd_scale=NAN, pos=NAN, torq=NAN, grav_scale=NAN, move_time=NAN)
    base.update(kw)
    return ArmCommand(op=op, **base)


class Gui:
    """HTTP スレッドと node ループで共有する状態。lock で保護。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.arm = None          # 最新 ArmStatus
        self.arm_t = 0.0
        self.acts = None         # 最新 AxisAct リスト
        self.acts_t = 0.0
        self.last_cmd = "(none)"
        self.cmd_q = queue.Queue(maxsize=64)   # 要素 = ArmCommand

    def _guard(self, name):
        """遷移ガードのミラー (正本は rsarm_controller)。拒否なら ValueError。"""
        if name == "servo_off":
            return
        a = self.arm
        if a is None or time.monotonic() - self.arm_t > LINK_TIMEOUT_S:
            raise ValueError("rsarm_controller の arm_status が来ていない")
        st = a.state
        if name == "servo_on" and st != 0:
            raise ValueError("サーボON は OFF でのみ可")
        if name == "stop" and st == 0:
            raise ValueError("STOP は OFF では不可")
        if name == "ready1" and st != 1:
            raise ValueError("READY STEP1 は STOP でのみ可")
        if name == "ready2" and not (st == 2 and a.ready_stage == 1 and a.step1_done):
            raise ValueError("READY STEP2 は STEP1 完了後のみ可")
        if name == "run" and not (st == 2 and a.ready_done):
            raise ValueError("RUN は READY STEP2 完了後のみ可")
        if name == "mode" and st == 3:
            raise ValueError("モード切替は RUN 以外で")
        if name == "gain" and not (a.ready_done or st in (1, 3)):
            raise ValueError("kp/kd scale は初期姿勢遷移の完了後に変更可")
        if name == "target" and not (st == 3 and a.mode == 1):
            raise ValueError("目標指令は debug mode の RUN 中のみ")
        if name == "sin_start" and not (st == 3 and a.mode == 2):
            raise ValueError("サイン波は debug-sin mode の RUN 中のみ")

    def _push(self, name, cmd):
        with self.lock:
            self._guard(name)
            self.last_cmd = name.upper()
        self.cmd_q.put_nowait(cmd)

    def request(self, name):
        op = OPS.get(name)
        if op is None:
            raise ValueError(f"unknown cmd: {name}")
        self._push(name, arm_command(op))

    def set_mode(self, mode):
        if mode not in MODES:
            raise ValueError(f"unknown mode: {mode}")
        self._push("mode", arm_command(OP_SET_MODE, mode=MODES[mode]))

    @staticmethod
    def _axis(axis):
        if axis == "all":
            return 255
        i = int(axis)
        if not 0 <= i < N:
            raise ValueError(f"axis out of range: {axis}")
        return i

    def set_gain(self, axis, kp, kd):
        self._push("gain", arm_command(OP_SET_GAIN, axis=self._axis(axis),
                                       kp_scale=opt(kp), kd_scale=opt(kd)))

    def set_target(self, axis, pos, torq, move_time):
        self._push("target", arm_command(OP_SET_TARGET, axis=self._axis(axis), pos=opt(pos),
                                         torq=opt(torq), move_time=opt(move_time)))

    def set_grav(self, scale):
        if not isinstance(scale, (int, float)) or scale != scale:
            raise ValueError("重力補償の倍率を入力")
        if scale < 0:
            raise ValueError("重力補償の倍率に負は不可")
        self._push("grav", arm_command(OP_SET_GRAV, grav_scale=float(scale)))

    def sin_start(self, axis, pos, period):
        if not isinstance(pos, (int, float)):
            raise ValueError("サイン波の端 pos を入力")
        self._push("sin_start", arm_command(OP_SIN_START, axis=self._axis(axis), pos=float(pos),
                                            move_time=opt(period)))

    def sin_stop(self, axis):
        self._push("sin_stop", arm_command(OP_SIN_STOP, axis=self._axis(axis)))

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            a = self.arm
            arm_ok = a is not None and now - self.arm_t < LINK_TIMEOUT_S
            axes = []
            for i, ax in enumerate(AXES):
                m = self.acts[i] if self.acts else None
                axes.append({
                    "name": ax.name, "lim_min": ax.mech_lim_min, "lim_max": ax.mech_lim_max,
                    "initial": ax.initial_position,
                    "pos": m.position if m else None, "vel": m.velocity if m else None,
                    "torq": m.torque if m else None, "fault": m.fault if m else None,
                    "cmd_pos": a.cmd_pos[i] if a else None,
                    "cmd_kp": a.cmd_kp[i] if a else None, "cmd_kd": a.cmd_kd[i] if a else None,
                    "kp": a.kp_set[i] if a else 1.0, "kd": a.kd_set[i] if a else 0.5,
                    "dbg_target": a.target[i] if a else 0.0,
                    "dbg_torq": a.torq_ff[i] if a else 0.0,
                    "sin_active": bool(a and (a.sin_mask >> i) & 1),
                    "grav_torq": a.grav_torq[i] if a else None,
                })
            st = a.state if a else None
            return {
                "robot_name": CFG.robot_name,
                "state": STATE_NAMES.get(st, "----") if arm_ok else "----",
                "mode": MODE_NAMES.get(a.mode, "run") if a else "run",
                "ready_stage": a.ready_stage if a else 0,
                "step1_done": bool(a and a.step1_done), "ready_done": bool(a and a.ready_done),
                "ready_progress": round(a.progress, 3) if a else 0.0,
                "arm_ok": arm_ok,
                "status_ok": self.acts is not None and now - self.acts_t < LINK_TIMEOUT_S,
                "gain_editable": bool(a and (a.ready_done or st in (1, 3))),
                "last_cmd": self.last_cmd,
                "error": ERRORS.get(a.error, "") if a else "",
                "grav_scale": a.grav_scale if a else 0.0,
                "interpolation_time": CFG.interpolation_time, "ramp_time": READY_RAMP_TIME,
                "axes": axes,
            }


GUI = Gui()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self._serve_html()
        elif self.path == "/status":
            self._json(200, GUI.snapshot())
        else:
            self.send_error(404)

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            if self.path == "/cmd":
                GUI.request(body.get("cmd", ""))
            elif self.path == "/mode":
                GUI.set_mode(body.get("mode", ""))
            elif self.path == "/gain":
                GUI.set_gain(body.get("axis", "all"), body.get("kp"), body.get("kd"))
            elif self.path == "/debug":
                GUI.set_target(body.get("axis", "all"), body.get("pos"), body.get("torq"),
                               body.get("time"))
            elif self.path == "/grav":
                GUI.set_grav(body.get("scale"))
            elif self.path == "/sin":
                if body.get("on"):
                    GUI.sin_start(body.get("axis", "all"), body.get("pos"), body.get("period"))
                else:
                    GUI.sin_stop(body.get("axis", "all"))
            else:
                self.send_error(404)
                return
        except (ValueError, TypeError, json.JSONDecodeError, queue.Full) as e:
            self._json(409, {"ok": False, "error": str(e)})
            return
        self._json(200, {"ok": True})

    def _serve_html(self):
        try:
            with open(HTML_PATH, "rb") as fp:
                body = fp.read()
        except OSError:
            self.send_error(500, "foctive_robot_gui.html not found")
            return
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)


def serve_http():
    httpd = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    httpd.daemon_threads = True
    print(f"foctive_robot_gui: http://0.0.0.0:{PORT}/")
    httpd.serve_forever()


def main():
    threading.Thread(target=serve_http, daemon=True).start()
    node = Node("foctive_robot_gui")
    print(f"[foctive_robot_gui] ready: {CFG.robot_name} ({N} axes)")
    while True:
        event = node.next(timeout=0.5)
        if event is not None and event["type"] == "STOP":
            break
        if event is not None and event["type"] == "INPUT":
            now = time.monotonic()
            raw = bytes(event["value"].to_pylist())
            if event["id"] == "arm_status" and len(raw) >= ARM_STATUS_SIZE:
                with GUI.lock:
                    GUI.arm = unpack_arm_status(raw)
                    GUI.arm_t = now
            elif event["id"] == "motor_status" and len(raw) >= N * AXIS_ACT_SIZE:
                acts = [unpack_axis_act(raw, i * AXIS_ACT_SIZE) for i in range(N)]
                with GUI.lock:
                    GUI.acts = acts
                    GUI.acts_t = now
        # 操作はどのイベントでも即 drain (arm_status / motor_status / tick で頻繁に起きる)
        while True:
            try:
                cmd = GUI.cmd_q.get_nowait()
            except queue.Empty:
                break
            node.send_output("arm_command", pa.array(list(pack_arm_command(cmd)), type=pa.uint8()))
            print(f"[foctive_robot_gui] sent op={cmd.op} axis={cmd.axis}")


if __name__ == "__main__":
    main()
