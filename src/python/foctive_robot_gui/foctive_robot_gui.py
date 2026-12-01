"""FOCTIVE ロボット操作 GUI ノード (foctive_robot_gui)。

RSARM の操作パネル。状態 (OFF / STOP / READY / RUN) は robot_control_manager (RCM) が、RUN の動き方
(テレオペ / debug / debug-sin と重力補償) は rsarm_controller が持つ。このノードは操作を送り、
状態を表示するだけ。指令値は一切作らず、操作を受け付けるかどうかも決めない。

  ブラウザ ──HTTP──▶ foctive_robot_gui ──state_command──▶ robot_control_manager ──motor_commands──▶ DCM
                            ├──gain_command───▶ robot_control_manager (STOP / READY 中のゲイン)
                            │                └▶ rsarm_controller      (RUN 中のゲイン)
                            └──arm_command────▶ rsarm_controller      (mode / debug 目標 / サイン波 / 重力補償の倍率)
                            ▲── rcm_status (状態・READY の進捗・受理しなかった理由・停止理由) ── RCM
                            ▲── motor_commands (送信中の指令位置とゲイン) ── RCM
                            ▲── arm_status (mode / debug 目標 / 重力補償トルク) ── rsarm_controller
                            ▲── motor_status (実測) ── DCM

操作:
  サーボOFF (緊急、常時) / サーボON (OFF) / READY (STOP: 初期姿勢へ) / RUN (READY 完了後) /
  STOP (OFF 以外、その場で保持) → state_command。受理するかは RCM が決め、受理しなかった理由は
  rcm_status で返る (ここでは遷移の条件を持たない)
  kp/kd scale (0〜2) → gain_command。STOP・READY 完了後・RUN で効く。READY 開始とサーボ ON で既定値に戻る
  モード run / debug / debug-sin (RUN 以外)、debug 目標 (pos / FF トルク / 所要時間)、
  サイン波 開始・停止、重力補償の倍率 → arm_command

緊急停止 (全軸サーボ OFF) を出すのはこのノードだけ。他のページ (rsarm_web_input など) の
停止ボタンと Esc キーも、このノードの POST /cmd {"cmd": "servo_off"} を呼ぶ (lib/webgui の gui.estopOn)。
そのため別ポートのページから応答を読めるようにしてある (Handler.cors)。

設定 (軸名・リミット・既定ゲインの表示用) は RCM が配る robot_info で受け取る。届くまでの間 (起動直後の
1 秒ほど) も HTTP は動いていて、/status は 503 を返し、/cmd (緊急停止を含む状態コマンド) は通す。

環境変数:
  FOCTIVE_ROBOT_GUI_PORT   HTTP ポート (既定 8790)
"""

import os
import queue
import sys
import threading
import time
from types import SimpleNamespace

import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.axis_data_format import (  # noqa: E402  自動生成 (axis_data.json 正本)
    AXIS_ACT_SIZE, AXIS_REF_SIZE, AxisGain, pack_axis_gain, unpack_axis_act, unpack_axis_ref,
)
from lib.command_data_format import (  # noqa: E402  自動生成 (command_data.json 正本)
    ARM_STATUS_SIZE, RCM_STATUS_SIZE, ArmCommand, pack_arm_command, unpack_arm_status,
    unpack_rcm_status,
)
from lib.enum_def import MotorState, RcmCause, RcmFlag, RcmReject, State, StateCommand  # noqa: E402
from lib import robot_info  # noqa: E402
from lib.webgui import GuiHandler, serve  # noqa: E402

PORT = int(os.environ.get("FOCTIVE_ROBOT_GUI_PORT", "8790"))
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
HTML_PATH = os.path.join(SCRIPT_DIR, "foctive_robot_gui.html")

LINK_TIMEOUT_S = 0.5
GAIN_MAX = 2.0   # gain_command の上限 (RCM / rsarm_controller と同じ)。ここでは入力の早期チェックだけ

# 状態の操作 → RCM の state_command
STATE_CMDS = {
    "servo_off": StateCommand.SERVO_OFF, "servo_on": StateCommand.SERVO_ON,
    "stop": StateCommand.STOP, "ready": StateCommand.READY, "run": StateCommand.RUN,
}
# ArmCommand.op (rsarm_controller の ArmOp と一致)
OP_SET_MODE, OP_SET_TARGET, OP_SIN_START, OP_SIN_STOP, OP_SET_GRAV = 1, 2, 3, 4, 5
MODES = {"run": 0, "debug": 1, "sin": 2}
MODE_NAMES = {v: k for k, v in MODES.items()}
NAN = float("nan")

REJECT_TEXT = {
    RcmReject.WRONG_STATE: "今の状態では受け付けない",
    RcmReject.READY_NOT_DONE: "初期姿勢への移動が終わっていない",
    RcmReject.NO_MOTOR_STATUS: "保持位置にする motor_status が来ていない",
    RcmReject.FAULT_ACTIVE: "フォルト中の軸がある",
}
CAUSE_TEXT = {
    RcmCause.FAULT: "フォルトで OFF",
    RcmCause.MOTOR_STATUS_TIMEOUT: "motor_status 途絶で OFF",
    RcmCause.RUN_COMMAND_TIMEOUT: "run_command 途絶で STOP (rsarm_controller を確認)",
}

# 設定 (RCM の robot_info)。届くまでは空 (apply_robot_info が埋める)
ROBOT_NAME = ""
INTERPOLATION_TIME = 0.0
AXES = []    # 各軸: name / mech_lim_min / mech_lim_max / initial_position / kp_scale / kd_scale
N = 0
NO_CONFIG = "設定 (robot_info) をまだ受け取っていない (robot_control_manager の起動待ち)"


def apply_robot_info(info):
    """受け取った設定 (robot_config の JSON) から、表示に使う値を取り出す。"""
    global ROBOT_NAME, INTERPOLATION_TIME, AXES, N
    axes = []
    for axis in info["axes"]:
        life = axis["lifecycle"]
        axes.append(SimpleNamespace(
            name=axis["name"], mech_lim_min=life["mech_lim_min"], mech_lim_max=life["mech_lim_max"],
            initial_position=life["initial_position"], kp_scale=life["kp_scale"], kd_scale=life["kd_scale"]))
    ROBOT_NAME = info["robot_name"]
    INTERPOLATION_TIME = info["lifecycle"]["interpolation_time"]
    AXES = axes
    N = len(axes)


def opt(v):
    """JSON の数値 → float、None/非数値 → NaN (= 変更しない)。"""
    return float(v) if isinstance(v, (int, float)) else NAN


def arm_command(op, **kw):
    """未指定の数値フィールドは NaN (= 変更しない) で埋めた ArmCommand。"""
    base = dict(mode=0, axis=255, pos=NAN, torq=NAN, grav_scale=NAN, move_time=NAN)
    base.update(kw)
    return ArmCommand(op=op, **base)


def enum_name(enum, value):
    try:
        return enum(value).name
    except ValueError:
        return str(value)


class Gui:
    """HTTP スレッドと node ループで共有する状態。lock で保護。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.rcm = None          # 最新 RcmStatus
        self.rcm_t = 0.0
        self.arm = None          # 最新 ArmStatus
        self.arm_t = 0.0
        self.acts = None         # 最新 AxisAct リスト (実測)
        self.acts_t = 0.0
        self.cmds = None         # 最新 AxisRef リスト (RCM が送っている指令)
        self.cmds_t = 0.0
        self.last_cmd = "(none)"
        self.out_q = queue.Queue(maxsize=64)   # 要素 = (出力名, 送る値)

    def _push(self, label, output, value):
        with self.lock:
            self.last_cmd = label
        self.out_q.put_nowait((output, value))

    # --- 状態の操作 (RCM が受理するかを決める) ---
    def request(self, name):
        cmd = STATE_CMDS.get(name)
        if cmd is None:
            raise ValueError(f"unknown cmd: {name}")
        self._push(name.upper(), "state_command", cmd)

    # --- ゲイン (RCM と rsarm_controller の両方へ) ---
    @staticmethod
    def _axis(axis):
        if N == 0:
            raise ValueError(NO_CONFIG)   # 軸数が分からないうちは、軸を指す操作を作れない
        if axis == "all":
            return 255
        i = int(axis)
        if not 0 <= i < N:
            raise ValueError(f"axis out of range: {axis}")
        return i

    def set_gain(self, axis, kp, kd):
        target = self._axis(axis)
        kp, kd = opt(kp), opt(kd)
        for v in (kp, kd):
            if v == v and not 0.0 <= v <= GAIN_MAX:
                raise ValueError(f"kp/kd scale は 0〜{GAIN_MAX:g}")
        gains = [AxisGain(kp_scale=kp, kd_scale=kd) if target in (255, i)
                 else AxisGain(kp_scale=NAN, kd_scale=NAN) for i in range(N)]
        self._push("GAIN", "gain_command", b"".join(pack_axis_gain(g) for g in gains))

    # --- RUN の動き方 (rsarm_controller が受け付けるかを決める) ---
    def _arm(self, label, cmd):
        self._push(label, "arm_command", cmd)

    def set_mode(self, mode):
        if mode not in MODES:
            raise ValueError(f"unknown mode: {mode}")
        self._arm("MODE", arm_command(OP_SET_MODE, mode=MODES[mode]))

    def set_target(self, axis, pos, torq, move_time):
        self._arm("TARGET", arm_command(OP_SET_TARGET, axis=self._axis(axis), pos=opt(pos),
                                        torq=opt(torq), move_time=opt(move_time)))

    def set_grav(self, scale):
        if not isinstance(scale, (int, float)) or scale != scale:
            raise ValueError("重力補償の倍率を入力")
        if scale < 0:
            raise ValueError("重力補償の倍率に負は不可")
        self._arm("GRAV", arm_command(OP_SET_GRAV, grav_scale=float(scale)))

    def sin_start(self, axis, pos, period):
        if not isinstance(pos, (int, float)):
            raise ValueError("サイン波の端 pos を入力")
        self._arm("SIN_START", arm_command(OP_SIN_START, axis=self._axis(axis), pos=float(pos),
                                           move_time=opt(period)))

    def sin_stop(self, axis):
        self._arm("SIN_STOP", arm_command(OP_SIN_STOP, axis=self._axis(axis)))

    # --- 表示 ---
    def _messages(self, r, a, arm_ok):
        """RCM / rsarm_controller が伝えている「うまくいっていないこと」を文にする。"""
        out = []
        if r is not None:
            if r.cause:
                text = CAUSE_TEXT.get(r.cause, f"cause {r.cause}")
                if r.cause == RcmCause.FAULT and r.fault_axis < N:
                    text += f" (軸 {r.fault_axis}: {AXES[r.fault_axis].name}, fault {r.fault_code})"
                out.append(text)
            if r.reject:
                out.append(f"{enum_name(StateCommand, r.reject_cmd)} を受理せず: "
                           + REJECT_TEXT.get(r.reject, f"reject {r.reject}"))
            flags = RcmFlag(r.flags)
            if flags & RcmFlag.HOLD_PENDING:
                out.append("保持位置の確定待ち (motor_status を待っている)")
            if flags & RcmFlag.GAIN_COMMAND_REJECTED:
                out.append(f"ゲイン変更を受け付けず (OFF / READY の移動中 / 0〜{GAIN_MAX:g} の範囲外)")
            if flags & RcmFlag.RUN_COMMAND_REJECTED:
                out.append("RCM が rsarm_controller の指令を通していない")
            if r.trip_mask:
                names = [AXES[i].name for i in range(N) if (r.trip_mask >> i) & 1]
                out.append("トルクリミットに連続して到達: " + ", ".join(names))
        if arm_ok and a.error:
            out.append("rsarm_controller が操作を受け付けず (理由はノードのログ)")
        return out

    def snapshot(self):
        with self.lock:
            now = time.monotonic()
            r, a, cmds = self.rcm, self.arm, self.cmds
            rcm_ok = r is not None and now - self.rcm_t < LINK_TIMEOUT_S
            arm_ok = a is not None and now - self.arm_t < LINK_TIMEOUT_S
            if cmds is not None and now - self.cmds_t > LINK_TIMEOUT_S:
                cmds = None
            state = State(r.state) if rcm_ok else None
            flags = RcmFlag(r.flags) if rcm_ok else RcmFlag(0)
            axes = []
            for i, ax in enumerate(AXES):
                m = self.acts[i] if self.acts else None
                c = cmds[i] if cmds and cmds[i].motor_state != MotorState.OFF else None   # サーボが入っている軸
                axes.append({
                    "name": ax.name, "lim_min": ax.mech_lim_min, "lim_max": ax.mech_lim_max,
                    "initial": ax.initial_position,
                    "pos": m.position if m else None, "vel": m.velocity if m else None,
                    "torq": m.torque if m else None, "fault": m.fault if m else None,
                    # 送信中の指令 (RCM の motor_commands)
                    "cmd_pos": c.ref_val if c else None,
                    "cmd_kp": c.kp_scale if c else None, "cmd_kd": c.kv_scale if c else None,
                    "cmd_ff": c.ref_val_2 if c else None,
                    # 設定欄に出す値: サーボが入っていれば今のゲイン、OFF なら既定値
                    "kp": c.kp_scale if c else ax.kp_scale, "kd": c.kv_scale if c else ax.kd_scale,
                    "dbg_target": a.target[i] if a else 0.0,
                    "dbg_torq": a.torq_ff[i] if a else 0.0,
                    "sin_active": bool(a and (a.sin_mask >> i) & 1),
                    "grav_torq": a.grav_torq[i] if arm_ok else None,
                })
            gain_editable = rcm_ok and (
                (state == State.STOP and not flags & RcmFlag.HOLD_PENDING)
                or (state == State.READY and bool(r.ready_done))
                or state == State.RUN)
            return {
                "robot_name": ROBOT_NAME,
                "state": state.name if state is not None else "----",
                "mode": MODE_NAMES.get(a.mode, "run") if a else "run",
                "ready_done": bool(rcm_ok and r.ready_done),
                "ready_progress": round(r.progress, 3) if rcm_ok else 0.0,
                "hold_pending": bool(flags & RcmFlag.HOLD_PENDING),
                "passing": bool(flags & RcmFlag.PASS_THROUGH),
                "rcm_ok": rcm_ok,
                "arm_ok": arm_ok,
                "status_ok": self.acts is not None and now - self.acts_t < LINK_TIMEOUT_S,
                "gain_editable": bool(gain_editable),
                "last_cmd": self.last_cmd,
                "error": " / ".join(self._messages(r if rcm_ok else None, a, arm_ok)),
                "grav_scale": a.grav_scale if a else 0.0,
                "interpolation_time": INTERPOLATION_TIME,
                "gain_max": GAIN_MAX,
                "axes": axes,
            }


GUI = Gui()


class Handler(GuiHandler):
    page = HTML_PATH
    cors = True   # 他ページの緊急停止ボタンが応答を読めるように (届かなかったら表示するため)

    def get(self, path):
        if path == "/status":
            if N == 0:
                return 503, {"ok": False, "error": NO_CONFIG}
            return GUI.snapshot()
        return None

    def post(self, path, body):
        # 入力として成り立たない値は GUI.* が ValueError を投げ、409 {"ok": false, "error": ...} になる。
        # 状態や順序による可否はここでは見ない (RCM / rsarm_controller が決め、/status に出る)
        if path == "/cmd":
            GUI.request(body.get("cmd", ""))
        elif path == "/mode":
            GUI.set_mode(body.get("mode", ""))
        elif path == "/gain":
            GUI.set_gain(body.get("axis", "all"), body.get("kp"), body.get("kd"))
        elif path == "/debug":
            GUI.set_target(body.get("axis", "all"), body.get("pos"), body.get("torq"),
                           body.get("time"))
        elif path == "/grav":
            GUI.set_grav(body.get("scale"))
        elif path == "/sin":
            if body.get("on"):
                GUI.sin_start(body.get("axis", "all"), body.get("pos"), body.get("period"))
            else:
                GUI.sin_stop(body.get("axis", "all"))
        else:
            return None
        return {"ok": True}


def send(node, output, value):
    if output == "state_command":
        node.send_output(output, pa.array([int(value)], type=pa.uint8()))
        print(f"[foctive_robot_gui] state_command {StateCommand(value).name}")
    elif output == "gain_command":
        node.send_output(output, pa.array(list(value), type=pa.uint8()))
        print("[foctive_robot_gui] gain_command")
    else:
        node.send_output(output, pa.array(list(pack_arm_command(value)), type=pa.uint8()))
        print(f"[foctive_robot_gui] arm_command op={value.op} axis={value.axis}")


def main():
    serve(Handler, PORT, "foctive_robot_gui")
    node = Node("foctive_robot_gui")
    print("[foctive_robot_gui] started (robot_info 待ち)", flush=True)
    while True:
        event = node.next(timeout=0.5)
        if event is not None and event["type"] == "STOP":
            break
        if event is not None and event["type"] == "INPUT":
            now = time.monotonic()
            raw = bytes(event["value"].to_pylist())
            eid = event["id"]
            if eid == robot_info.INPUT_ID:
                if N == 0:   # 最初の 1 通だけ使う (設定は起動中に変わらない)
                    apply_robot_info(robot_info.decode(raw))
                    print(f"[foctive_robot_gui] ready: {ROBOT_NAME} ({N} axes)", flush=True)
            elif eid == "rcm_status" and len(raw) == RCM_STATUS_SIZE:
                with GUI.lock:
                    GUI.rcm = unpack_rcm_status(raw)
                    GUI.rcm_t = now
            elif eid == "arm_status" and len(raw) == ARM_STATUS_SIZE:
                with GUI.lock:
                    GUI.arm = unpack_arm_status(raw)
                    GUI.arm_t = now
            elif eid == "motor_status" and len(raw) == N * AXIS_ACT_SIZE:
                acts = [unpack_axis_act(raw, i * AXIS_ACT_SIZE) for i in range(N)]
                with GUI.lock:
                    GUI.acts = acts
                    GUI.acts_t = now
            elif eid == "motor_commands" and len(raw) == N * AXIS_REF_SIZE:
                cmds = [unpack_axis_ref(raw, i * AXIS_REF_SIZE) for i in range(N)]
                with GUI.lock:
                    GUI.cmds = cmds
                    GUI.cmds_t = now
        # 操作はどのイベントでも即 drain (motor_status が DCM の周期で届く)。送信は必ずこのスレッド
        while True:
            try:
                output, value = GUI.out_q.get_nowait()
            except queue.Empty:
                break
            send(node, output, value)


if __name__ == "__main__":
    main()
