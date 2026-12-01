"""FOCTIVE Studio (foctive_checker_gui): FOCTIVE をロボット (dora) の外から直接確かめる GUI。

  cd scripts && uv run foctive_checker_gui can0          # 1 チャンネル
  cd scripts && uv run foctive_checker_gui can0 can1     # 複数チャンネルを同時に
  → ブラウザで http://<このマシン>:8780/

  ブラウザ ⇄ HTTP/SSE ⇄ この GUI ⇄ 標準入出力の JSON ⇄ foctive_checker (C++) ⇄ CAN

起動時に指定するのは CAN チャンネルだけ。対象のノード数とデバイス ID は画面で指定する
(ID を全チャンネルに問い合わせ、応答のあったチャンネルに割り当てる)。

CAN とプロトコルは foctive_checker (src/cpp/tool/foctive_checker、device_control_manager と同じ
FoctiveCanDriver) が持つ。ここはプロトコルを書き写さない: 指令は AxisRef、パラメータの名前・番号・型は
src/data_format/axis_data.json から生成された src/python/lib/axis_data_format.py から取る。

できること: 各軸の生モード駆動 (電圧 / 電流 / 速度 / 位置 / インピーダンス / カスケード PID / OFF)、
パラメータの読み書きと EEPROM 保存、初期値ロード、電気角キャリブ、摩擦キャリブ、現在位置の設定、
電流ステップ (RAM キャプチャ)。

設定モード (読み出しを含む) とキャプチャは「全軸 OFF のときだけ」「同時に 1 件ずつ」。FOCTIVE は設定フレームを
サーボ OFF として扱い、foctive_checker も処理中は周期送信が止まる。処理中に止めたいときは端末で Ctrl-C
(完了待ちを打ち切って全軸 OFF を送り、終了する)。

標準ライブラリだけで動く (scripts の環境に追加の依存は無い)。
"""

import argparse
import json
import os
import queue
import struct
import subprocess
import sys
import threading
import time

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
sys.path.insert(0, os.path.join(REPO_ROOT, "src", "python"))
from lib.axis_data_format import (  # noqa: E402  自動生成 (axis_data.json が正本)
    AxisRef, unpack_param_scalars,
    PARAM_SCALARS_FIELDS, PARAM_SCALARS_SIZE, PARAM_SCALARS_WIRE_INDEX, PARAM_SCALARS_WIRE_REPR,
)
from lib.enum_def import MotorState  # noqa: E402
from lib.webgui import Broadcaster, GuiHandler, serve  # noqa: E402

DEFAULT_PORT = 8780
DEFAULT_BIN = os.path.join(REPO_ROOT, "src", "cpp", "tool", "foctive_checker", "build", "foctive_checker")
UPLOT_DIR = os.path.join(REPO_ROOT, "tools", "gui")   # web_monitor 同梱の uPlot を共用

PUB_INTERVAL_S = 0.033   # ブラウザへの配信 ~30 Hz (foctive_checker の状態は 100 Hz で来る)
# FOCTIVE は制御モード同士の直接遷移を無視する (必ず Idle 経由)。モードが変わる軸は先に OFF を送り、
# foctive_checker が確実に 1 回以上送信するだけ待ってから新しい指令を送る (周期は 10 ms)。
IDLE_HOLD_S = 0.05
MAX_NODES = 32
CAPTURE_MAX_SAMPLES = 400

# 設定 op → (FOCTIVE の SettingsCmd, 応答待ち [s])。待ちは foctive_checker 側の待ち時間 + 余裕
SETTINGS_OPS = {
    "pread":      (104, 2.0),
    "pwrite":     (103, 2.0),
    "readall":    (102, 2.0),
    "save":       (100, 2.0),
    "load":       (101, 2.0),
    "calib":      (1, 33.0),    # 30 s + 余裕 (バーニア有効時は従動側の判定でほぼ倍かかる)
    "fcalib":     (3, 65.0),    # 摩擦キャリブ。ファームに打ち切りが無い → 60 s + 余裕
    "setpos":     (110, 2.0),
    "setpos_max": (111, 2.0),   # 現在位置 = pos_out_mx (上端ストッパー)
    "setpos_min": (112, 2.0),   # 現在位置 = pos_out_mn (下端ストッパー)
    "capture":    (None, 5.0),  # RAM キャプチャ (2 s + 余裕)
}

LUT_INDEX = PARAM_SCALARS_WIRE_INDEX["elec_angle_ofs"]   # 書き込み不可
# uint32 として扱う param_index (それ以外は float の生ビット)。axis_data.json の repr 由来
INT_PARAM_INDICES = {i for n, i in PARAM_SCALARS_WIRE_INDEX.items()
                     if PARAM_SCALARS_WIRE_REPR[n] != "float" and i != LUT_INDEX}
PARAM_INDICES = set(PARAM_SCALARS_WIRE_INDEX.values())

OFF_REF = AxisRef(motor_state=int(MotorState.OFF))


def f2u(v):
    return struct.unpack("<I", struct.pack("<f", float(v)))[0]


def u2f(u):
    return struct.unpack("<f", struct.pack("<I", u & 0xFFFFFFFF))[0]


def decode_param(index, raw):
    return raw if index in INT_PARAM_INDICES else u2f(raw)


def encode_param(index, value):
    return int(float(value)) & 0xFFFFFFFF if index in INT_PARAM_INDICES else f2u(value)


def build_ref(typ, p):
    """指令 type + params → (AxisRef, 表示用の説明)。"""
    p = p or {}

    def n(key, default=0.0):
        v = p.get(key)
        return float(v) if isinstance(v, (int, float)) else float(default)

    S = MotorState
    if typ == "off":
        return OFF_REF, "OFF"
    if typ == "v":
        d, q, fr = n("volt_d"), n("volt_q"), n("vir_ang_freq")
        return (AxisRef(motor_state=int(S.VOLTAGE), ref_val=d, ref_val_1=q, ref_val_2=fr,
                        kp_scale=1.0, kv_scale=1.0),
                f"VOLTAGE d={d} q={q} freq={fr}")
    if typ == "c":
        d, q = n("cur_d"), n("cur_q")
        return (AxisRef(motor_state=int(S.CURRENT), ref_val=d, ref_val_1=q, kp_scale=1.0, kv_scale=1.0),
                f"CURRENT d={d} q={q}")
    if typ == "vel":
        vel, kp, kd, ac = n("vel"), n("kp", 1.0), n("kd", 1.0), n("accel")
        return (AxisRef(motor_state=int(S.VELOCITY), ref_val=vel, accel_limit=ac, kp_scale=kp, kv_scale=kd),
                f"VELOCITY vel={vel} kp={kp} kd={kd} accel={ac}")
    if typ == "p":
        pos, kp, kd, ac = n("pos"), n("kp", 1.0), n("kd", 1.0), n("accel")
        return (AxisRef(motor_state=int(S.POSITION), ref_val=pos, accel_limit=ac, kp_scale=kp, kv_scale=kd),
                f"POSITION pos={pos} kp={kp} kd={kd} accel={ac}")
    if typ == "pd":
        pos, vel, torq = n("pos"), n("vel"), n("torq")
        kp, kd = n("kp", 1.0), n("kd", 1.0)
        return (AxisRef(motor_state=int(S.POSITION_PD), ref_val=pos, ref_val_1=vel, ref_val_2=torq,
                        kp_scale=kp, kv_scale=kd),
                f"IMPEDANCE pos={pos} vel={vel} torq={torq} kp={kp} kd={kd}")
    if typ == "cpos":
        pos, ac = n("pos"), n("accel")
        return (AxisRef(motor_state=int(S.CASCADE_POS_PID), ref_val=pos, accel_limit=ac,
                        kp_scale=1.0, kv_scale=1.0),
                f"CASCADE_POS pos={pos} accel={ac}")
    if typ == "cvel":
        vel, ac = n("vel"), n("accel")
        return (AxisRef(motor_state=int(S.CASCADE_VEL_PID), ref_val=vel, accel_limit=ac,
                        kp_scale=1.0, kv_scale=1.0),
                f"CASCADE_VEL vel={vel} accel={ac}")
    raise ValueError(f"unknown command type: {typ}")


# ---- foctive_checker (子プロセス) ---------------------------------------------

class HelperGone(Exception):
    """foctive_checker が終了している。"""


class Helper:
    """foctive_checker を起動し、標準入出力の JSON で話す。

    読み取りスレッドは GUI の状態のロックを取らない (応答待ちの相手がそのロックを持っているため)。
    状態は latest_axes、途絶の通知は forced_off に置くだけにして、使う側が取りに来る。
    """

    def __init__(self, binary, channels):
        self.proc = subprocess.Popen([binary, *channels], stdin=subprocess.PIPE,
                                     stdout=subprocess.PIPE, text=True, bufsize=1)
        self._write_lock = threading.Lock()
        self._cond = threading.Condition()
        self._replies = {}          # seq → reply
        self._seq = 0
        self._start = None          # hello か fatal
        self.gone = False
        self.latest_axes = []       # 直近の status の axes
        self.last_status = 0.0      # それを受けた時刻 (time.monotonic)
        self.forced_off = queue.SimpleQueue()   # 途絶で OFF に戻された軸の番号
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            try:
                ev = json.loads(line)
            except ValueError:
                print(f"foctive_checker_gui: 読めない出力を無視: {line.rstrip()}", file=sys.stderr)
                continue
            kind = ev.get("ev")
            if kind == "status":
                self.latest_axes = ev.get("axes", [])
                self.last_status = time.monotonic()
            elif kind == "reply":
                with self._cond:
                    self._replies[ev.get("seq")] = ev
                    self._cond.notify_all()
            elif kind == "forced_off":
                self.forced_off.put(ev.get("axis"))
            elif kind in ("hello", "fatal"):
                with self._cond:
                    self._start = ev
                    self._cond.notify_all()
        with self._cond:
            self.gone = True
            self._cond.notify_all()

    def wait_start(self, timeout):
        """起動の結果 (hello か fatal のイベント) を返す。どちらも来なければ None。"""
        with self._cond:
            self._cond.wait_for(lambda: self._start is not None or self.gone, timeout)
            return self._start

    def post(self, op, **fields):
        """要求を送るだけ (応答を待たない)。"""
        line = json.dumps(dict(op=op, **fields)) + "\n"
        with self._write_lock:
            if self.gone:
                raise HelperGone("foctive_checker が終了しています")
            try:
                self.proc.stdin.write(line)
                self.proc.stdin.flush()
            except (BrokenPipeError, ValueError, OSError):
                raise HelperGone("foctive_checker が終了しています") from None

    def request(self, op, timeout, **fields):
        """要求を送り、応答 (dict) を返す。"""
        with self._cond:
            self._seq += 1
            seq = self._seq
        self.post(op, seq=seq, **fields)
        with self._cond:
            if not self._cond.wait_for(lambda: seq in self._replies or self.gone, timeout):
                return {"ok": False, "error": "foctive_checker が応答しません"}
            if seq not in self._replies:
                raise HelperGone("foctive_checker が終了しました")
            return self._replies.pop(seq)

    def close(self):
        """標準入力を閉じる (foctive_checker は全軸 OFF を送って終了する)。"""
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(3)
        except subprocess.TimeoutExpired:
            self.proc.terminate()
            self.proc.wait(3)


# ---- GUI の状態 ----------------------------------------------------------------

class Gui:
    def __init__(self, helper, channels):
        self.helper = helper
        self.channels = list(channels)
        self.lock = threading.Lock()            # 以下の状態を守る
        self.settings_lock = threading.Lock()   # 設定・キャプチャ・ノード指定を 1 件ずつにする
        self.nodes = []        # [{"device_id", "channel", "ifname"}]
        self.nodes_rev = 0     # ノードを指定し直すたびに増える (ページが作り直しを知る)
        self.refs = []         # 各軸に最後に送った指令 (AxisRef)
        self.servo = []        # その説明 (表示用)
        self.switching = {}    # Idle 経由の切り替え待ち: 軸 → 世代
        self.gen = 0
        self.busy = None       # 処理中の設定 op
        self.last = "(none)"
        self.broadcast = Broadcaster()
        threading.Thread(target=self._publish_loop, daemon=True).start()

    # --- 表示 -----------------------------------------------------------------
    def label(self, axis):
        return "ALL" if axis == "all" else f"[{axis}] dev {self.nodes[axis]['device_id']}"

    def _sync_forced_off(self):
        """foctive_checker が途絶で OFF に戻した軸を、こちらの状態にも反映する (lock を持って呼ぶ)。"""
        while True:
            try:
                axis = self.helper.forced_off.get_nowait()
            except queue.Empty:
                return
            if isinstance(axis, int) and 0 <= axis < len(self.refs):
                self.refs[axis] = OFF_REF
                self.servo[axis] = "OFF (応答なし)"
                self.switching.pop(axis, None)
                self.last = f"{self.label(axis)}: 応答が途絶えたので OFF に戻した"
                print(f"[foctive_checker_gui] {self.last}", flush=True)

    def _publish_loop(self):
        while True:
            time.sleep(PUB_INTERVAL_S)
            with self.lock:
                self._sync_forced_off()
                axes = self.helper.latest_axes
                snap = {
                    "t": time.time(),
                    "axes": axes if len(axes) == len(self.nodes) else [],
                    "servo": list(self.servo),
                    "busy": self.busy,
                    "last": self.last,
                    "nodes_rev": self.nodes_rev,
                    # 処理中は周期の状態が止まるので、その間は生存の判定をしない
                    "helper": (not self.helper.gone) and (
                        self.busy is not None or time.monotonic() - self.helper.last_status < 1.0),
                }
            self.broadcast.publish(json.dumps(snap))

    def config(self):
        params = []
        for name in PARAM_SCALARS_FIELDS:
            idx = PARAM_SCALARS_WIRE_INDEX[name]
            params.append({"name": name, "index": idx,
                           "type": "lut" if idx == LUT_INDEX
                           else ("int" if idx in INT_PARAM_INDICES else "float")})
        params.sort(key=lambda p: p["index"])
        with self.lock:
            return {"channels": self.channels, "nodes": list(self.nodes), "nodes_rev": self.nodes_rev,
                    "params": params, "max_nodes": MAX_NODES, "capture_max": CAPTURE_MAX_SAMPLES}

    # --- ノードの指定 ----------------------------------------------------------
    def set_nodes(self, ids):
        if (not isinstance(ids, list) or not ids
                or not all(isinstance(i, int) and not isinstance(i, bool) for i in ids)):
            raise ValueError("ids はデバイス ID (整数) の配列で指定してください")
        if len(ids) > MAX_NODES:
            raise ValueError(f"ノードは {MAX_NODES} 個まで")
        if not self.settings_lock.acquire(blocking=False):
            raise ValueError("設定処理中です")
        try:
            with self.lock:
                self.busy = "nodes"
                self.switching.clear()
            try:
                rep = self.helper.request("nodes", 5.0, ids=ids)
            finally:
                with self.lock:
                    self.busy = None
            if not rep.get("ok"):
                raise ValueError(rep.get("error", "nodes 失敗"))
            with self.lock:
                self.nodes = rep["nodes"]
                self.nodes_rev += 1
                self.refs = [OFF_REF] * len(self.nodes)
                self.servo = ["OFF"] * len(self.nodes)
                self.switching.clear()
                while not self.helper.forced_off.empty():   # 前のノードへの通知は捨てる
                    self.helper.forced_off.get_nowait()
                found = ", ".join(f"dev {n['device_id']} → {n['ifname'] or '応答なし'}" for n in self.nodes)
                self.last = f"ノード: {found}"
            print(f"[foctive_checker_gui] {self.last}", flush=True)
            return {"ok": True, "nodes": rep["nodes"], "warnings": rep.get("warnings", [])}
        finally:
            self.settings_lock.release()

    def parse_axis(self, body, allow_all):
        axis = body.get("axis", "all" if allow_all else 0)
        if allow_all and axis == "all":
            return "all"
        if isinstance(axis, int) and not isinstance(axis, bool) and 0 <= axis < len(self.nodes):
            return axis
        if not self.nodes:
            raise ValueError("ノードが未指定です (先にデバイス ID を指定)")
        raise ValueError(f"axis は 0..{len(self.nodes) - 1}: {axis!r}")

    # --- 指令 -----------------------------------------------------------------
    def _send_refs(self, targets, rec, desc):
        """targets の各軸へ rec を送る。通らなかった軸の理由を返す (lock を持って呼ぶ)。"""
        errors = []
        for i in targets:
            rep = self.helper.request("ref", 1.0, axis=i, ref=rec._asdict())
            if rep.get("ok"):
                self.refs[i] = rec
                self.servo[i] = desc
            else:
                errors.append(rep.get("error", f"axis {i}: 失敗"))
        return errors

    def command(self, axis, rec, desc):
        is_off = rec.motor_state == int(MotorState.OFF)
        with self.lock:
            self._sync_forced_off()
            if axis == "all":
                targets = list(range(len(self.nodes)))
            else:
                targets = [axis]
            if self.busy is not None:
                # 設定処理中は foctive_checker が要求を読まない。OFF だけは積んでおき
                # (処理が終わりしだい送られる)、それ以外は断る
                if not is_off:
                    raise ValueError(f"設定処理中 ({self.busy}) は指令を送れません")
                self.helper.post("off")
                for i in range(len(self.nodes)):
                    self.refs[i] = OFF_REF
                    self.servo[i] = "OFF"
                self.switching.clear()
                self.last = "ALL: OFF (設定処理が終わりしだい送られます)"
                return {"ok": True, "queued": self.last}

            # 新しい指令で、その軸の切り替え待ちは取り消す (OFF は即時)
            for i in targets:
                self.switching.pop(i, None)
            if is_off and axis == "all":
                rep = self.helper.request("off", 1.0)   # 周期を待たずに全軸へ送る
                if not rep.get("ok"):
                    raise ValueError(rep.get("error", "off 失敗"))
                for i in targets:
                    self.refs[i] = OFF_REF
                    self.servo[i] = "OFF"
                errors, via_idle = [], []
            else:
                direct, via_idle = [], []
                for i in targets:
                    cur = self.refs[i].motor_state
                    if not is_off and cur != int(MotorState.OFF) and cur != rec.motor_state:
                        via_idle.append(i)
                    else:
                        direct.append(i)
                errors = self._send_refs(direct, rec, desc)
                if via_idle:
                    errors += self._send_refs(via_idle, OFF_REF, "OFF (モード切替中)")
                    self.gen += 1
                    gen = self.gen
                    for i in via_idle:
                        self.switching[i] = gen
                    threading.Timer(IDLE_HOLD_S, self._switch, (via_idle, gen, rec, desc)).start()
            if errors and len(errors) == len(targets):
                raise ValueError("; ".join(errors))
            self.last = f"{self.label(axis)}: {desc}"
            print(f"[foctive_checker_gui] sent: {self.last}"
                  + (f" (Idle 経由: {via_idle})" if via_idle else "")
                  + (f" (送れなかった軸: {'; '.join(errors)})" if errors else ""), flush=True)
            out = {"ok": True, "queued": desc}
            if errors:
                out["warnings"] = errors
            return out

    def command_batch(self, items):
        """複数軸の指令をまとめて送る (操作タブの Send all)。入力が 1 つでも不正なら、何も送らない。"""
        if not isinstance(items, list) or not items:
            raise ValueError("batch は指令の配列で指定してください")
        parsed = []
        for item in items:
            if not isinstance(item, dict) or "axis" not in item:
                raise ValueError("batch の各要素には axis / type / params が要ります")
            axis = self.parse_axis(item, allow_all=False)
            rec, desc = build_ref(item.get("type"), item.get("params", {}))
            parsed.append((axis, rec, desc))
        if len({axis for axis, _, _ in parsed}) != len(parsed):
            raise ValueError("batch に同じ軸が 2 回あります")
        # 検証が済んでから送る。軸ごとの可否 (応答なし・設定処理中) は foctive_checker と command が決める
        sent, warnings = [], []
        for axis, rec, desc in parsed:
            try:
                out = self.command(axis, rec, desc)
            except ValueError as e:
                warnings.append(str(e))
                continue
            sent.append(f"{self.label(axis)}: {desc}")
            warnings += out.get("warnings", [])
        if not sent:
            raise ValueError("; ".join(warnings))
        out = {"ok": True, "queued": " / ".join(sent)}
        if warnings:
            out["warnings"] = warnings
        return out

    def _switch(self, axes, gen, rec, desc):
        """Idle を挟み終えた軸へ、待たせていた指令を送る (タイマーのスレッド)。"""
        try:
            with self.lock:
                self._sync_forced_off()
                targets = [i for i in axes if self.switching.get(i) == gen]
                for i in targets:
                    del self.switching[i]
                if self.busy is not None or not targets:
                    return
                errors = self._send_refs(targets, rec, desc)
                if errors:
                    self.last = "モード切替に失敗: " + "; ".join(errors)
                    print(f"[foctive_checker_gui] {self.last}", flush=True)
        except HelperGone:
            pass

    # --- 設定・キャプチャ -------------------------------------------------------
    def _block_reason(self):
        if self.switching or any(r.motor_state != int(MotorState.OFF) for r in self.refs):
            return "サーボ中は設定不可 (先に OFF)"
        return None

    def settings(self, body):
        op = body.get("op")
        if op not in SETTINGS_OPS:
            raise ValueError(f"unknown op: {op!r}")
        cmd, timeout = SETTINGS_OPS[op]
        axis = self.parse_axis(body, allow_all=False)
        index = int(body.get("index", 0))
        value = float(body.get("value", 0.0))
        if op in ("pread", "pwrite") and index not in PARAM_INDICES:
            raise ValueError(f"index が範囲外: {index}")
        if op == "pwrite" and index == LUT_INDEX:
            raise ValueError(f"LUT (index {LUT_INDEX}) は書き込み不可")
        fields = {"axis": axis}
        if op == "capture":
            channel = int(body.get("channel", 1))
            if channel not in (0, 1):
                raise ValueError("channel は 0 (cur_d) か 1 (cur_q)")
            num = int(body.get("num_samples", CAPTURE_MAX_SAMPLES))
            if not 1 <= num <= CAPTURE_MAX_SAMPLES:
                raise ValueError(f"num_samples は 1〜{CAPTURE_MAX_SAMPLES}")
            # 選んだ電流 (channel) にだけステップを掛け、同じ電流の実測を記録する
            fields.update(channel=channel, num_samples=num,
                          cur_d=value if channel == 0 else 0.0, cur_q=value if channel == 1 else 0.0)
        else:
            if op == "pwrite":
                raw = encode_param(index, value)
            elif op in ("calib", "setpos"):
                raw = f2u(value)
            else:
                raw = 0
            fields.update(cmd=cmd, index=index, value=raw)

        with self.settings_lock:   # 前の処理が終わるまで待つ (1 件ずつ)
            with self.lock:
                self._sync_forced_off()
                reason = self._block_reason()
                if reason:
                    return {"ok": False, "error": reason}
                self.busy = op
            print(f"[foctive_checker_gui] {op}: {self.label(axis)} index={index} value={value}", flush=True)
            try:
                rep = self.helper.request("capture" if op == "capture" else "settings", timeout, **fields)
            finally:
                with self.lock:
                    self.busy = None
        return self._settings_result(op, rep, fields)

    def _settings_result(self, op, rep, fields):
        if op == "capture":
            data = [0.0 if v is None else v for v in rep.get("data", [])]
            count = rep.get("count", 0)
            out = {"ok": bool(rep.get("ok")), "op": op, "channel": fields["channel"], "count": count,
                   "num_samples": fields["num_samples"],
                   "amp": fields["cur_d"] if fields["channel"] == 0 else fields["cur_q"], "data": data}
            if not out["ok"]:
                out["error"] = rep.get("error") or (
                    f"キャプチャ未完了 ({count}/{fields['num_samples']} 点。"
                    "torq/電流リミット・配線・ファーム版を確認)")
            return out
        if not rep.get("ok"):
            return {"ok": False, "error": rep.get("error") or f"{op} 失敗 (CAN timeout/エラー)"}
        out = {"ok": True, "op": op}
        index = rep.get("index", 0)
        if op in ("pread", "pwrite"):
            out["index"] = index
            out["value"] = decode_param(index, rep.get("value", 0))
            if op == "pwrite":
                out["old_value"] = decode_param(index, rep.get("old_value", 0))
        elif op == "calib":
            out["pos"] = u2f(rep.get("value", 0))
        elif op in ("setpos", "setpos_max", "setpos_min"):
            out["offset"] = u2f(rep.get("value", 0))
        elif op in ("readall", "load"):
            raw = bytes.fromhex(rep.get("dump", ""))
            if len(raw) != PARAM_SCALARS_SIZE:
                return {"ok": False, "error": "パラメータの一覧が届いていない"}
            ps = unpack_param_scalars(raw)
            dump = {}
            for name in PARAM_SCALARS_FIELDS:
                idx = PARAM_SCALARS_WIRE_INDEX[name]
                v = getattr(ps, name)
                dump[name] = list(v) if idx == LUT_INDEX else decode_param(idx, v)
            out["params"] = dump
        return out


GUI = None


class Handler(GuiHandler):
    page = os.path.join(SCRIPT_DIR, "foctive_checker_gui.html")
    files = {
        "/uPlot.iife.min.js": os.path.join(UPLOT_DIR, "uPlot.iife.min.js"),
        "/uPlot.min.css": os.path.join(UPLOT_DIR, "uPlot.min.css"),
    }

    def get(self, path):
        if path == "/stream":
            self.send_events(GUI.broadcast)
            return True
        if path == "/config":
            return GUI.config()
        return None

    def post(self, path, body):
        # 受け付けられない操作は ValueError → 409 {"ok": false, "error": ...}
        try:
            if path == "/nodes":
                return GUI.set_nodes(body.get("ids"))
            if path == "/cmd":
                if "batch" in body:
                    return GUI.command_batch(body["batch"])
                axis = GUI.parse_axis(body, allow_all=True)
                rec, desc = build_ref(body.get("type"), body.get("params", {}))
                return GUI.command(axis, rec, desc)
            if path == "/settings":
                return GUI.settings(body)
        except HelperGone as e:
            return 503, {"ok": False, "error": str(e)}
        return None


def main():
    global GUI
    ap = argparse.ArgumentParser(
        prog="foctive_checker_gui",
        description="FOCTIVE Studio: FOCTIVE を直接確かめる GUI (パラメータ・キャリブ・電流ステップ・生モード駆動)。"
                    "対象のデバイス ID は起動後に画面で指定する。")
    ap.add_argument("channels", nargs="+", metavar="CAN", help="CAN チャンネル (例: can0 can1)")
    ap.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"HTTP ポート (既定 {DEFAULT_PORT})")
    args = ap.parse_args()

    binary = os.environ.get("FOCTIVE_CHECKER_BIN") or DEFAULT_BIN
    if not os.path.isfile(binary):
        sys.exit(f"foctive_checker_gui: {binary} がありません。先にビルドしてください:\n"
                 "  cd src/cpp && mkdir -p build && cd build && cmake .. && make foctive_checker")

    helper = Helper(binary, args.channels)
    start = helper.wait_start(5.0)
    if not start or start.get("ev") != "hello":
        helper.close()
        sys.exit("foctive_checker_gui: 起動できません: "
                 + (start.get("error", "") if start else "foctive_checker が応答しない"))

    GUI = Gui(helper, args.channels)
    try:
        try:
            serve(Handler, args.port, "foctive_checker_gui")
        except OSError as e:
            sys.exit(f"foctive_checker_gui: {e} (--port で変えられます)")
        print(f"foctive_checker_gui: CAN = {' '.join(args.channels)}。終了は Ctrl-C (全軸 OFF を送る)",
              flush=True)
        code = helper.proc.wait()
        print(f"foctive_checker_gui: foctive_checker が終了しました (code {code})", file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        pass
    finally:
        helper.close()


if __name__ == "__main__":
    main()
