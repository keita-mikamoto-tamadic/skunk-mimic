"""xr_input — Quest コントローラのクラッチテレオペ → dora `tcp_command` (dora 動的ノード)。

    CloudXR ランタイム (compose の cloudxr) ⇄ 本ノード (OpenXR クライアント)
    本ノード ──tcp_command (TcpCommand)──▶ rsarm_controller
    rsarm_controller ──tcp_state──▶ 本ノード (係合時の TCP 初期値)

ros_for_isaaclab の xr_ros_bridge + clutch_teleop_node の dora 移植 (位置のみ版):
  - 右グリップ (squeeze > 0.5) = クラッチ/デッドマン。握っている間だけ TCP が追従
  - 右 B (secondary_click)     = ファインモード (XR_FINE_SCALE、スケール切替は再ラッチで跳ばない)
  - 係合時のコントローラ向き (ヨー) をロボット +x に対応づけ、以後は変位の相対マッピング
  - XR_USE_TORSO=1 (既定): ヘッドセットのヨー基準でコントローラ位置を測る
    (首掛け運用で体ごと向きを変えてもロボットが動かない)
  - 座標変換: OpenXR (x右, y上, -z前) → ロボット (x前, y左, z上)

構造体レイアウトは /workspace/skunk_data_format/*.json から実行時に導出する
(sim_base/skunk_format.py と同じ考え方 — C++ 側とドリフトしない)。

環境変数:
  CLOUDXR_DIR     既定 ~/.cloudxr (ランタイムの共有ディレクトリ)
  XR_NODE_ID      dora ノード id (既定 xr_input)
  XR_RATE_HZ      送信レート (既定 60)
  XR_POS_SCALE    並進スケール (既定 1.5)
  XR_FINE_SCALE   ファインモードのスケール (既定 0.3)
  XR_USE_TORSO    1 = ヘッドセットヨー基準 (既定 1)
  XR_CLUTCH_TH    クラッチしきい値 (既定 0.5)
  XR_LOCK_Z       1 = z は係合時の高さに固定、XY 変位のみ反映 (既定 1。RSARM は定高運用)
"""

import json
import os
import shlex
import struct as pystruct
import time
from collections import namedtuple
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

# ---- skunk-mimic 構造体 (JSON 正本から導出。配列フィールドなしの構造体のみ) ----------

_TYPES = {"double": ("d", 8, 8), "uint32": ("I", 4, 4), "uint8": ("B", 1, 1)}


class StructFormat:
    def __init__(self, spec):
        fmt, offset, max_align = "<", 0, 1
        for f in spec["fields"]:
            py, size, align = _TYPES[f["type"]]
            pad = -offset % align
            fmt += f"{pad}x" if pad else ""
            fmt += py
            offset += pad + size
            max_align = max(max_align, align)
        pad = -offset % max_align
        self.format = fmt + (f"{pad}x" if pad else "")
        self.size = pystruct.calcsize(self.format)
        self.tuple = namedtuple(spec["name"], [f["name"] for f in spec["fields"]],
                                defaults=(0,) * len(spec["fields"]))

    def pack(self, **kw) -> bytes:
        return pystruct.pack(self.format, *self.tuple(**kw))

    def unpack(self, buf):
        return self.tuple(*pystruct.unpack_from(self.format, buf, 0))


def load_struct(json_path: str, name: str) -> StructFormat:
    data = json.loads(Path(json_path).read_text())
    for s in data["structs"]:
        if s["name"] == name:
            return StructFormat(s)
    raise KeyError(name)


# ---- 座標変換 (xr_ros_bridge.py と同一) ----------------------------------------------
# ロボット軸を OpenXR 軸で表すと x = -z_xr, y = -x_xr, z = y_xr
_C = np.array([[0.0, 0.0, -1.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
_C_ROT = Rotation.from_matrix(_C)


def load_cloudxr_env(cloudxr_dir: str) -> None:
    env_file = Path(cloudxr_dir) / "run" / "cloudxr.env"
    if not env_file.is_file():
        print(f"[xr_input] {env_file} 待ち (CloudXR ランタイム未起動でも先に起動してよい)…")
        while not env_file.is_file():
            time.sleep(2.0)
    for line in env_file.read_text().splitlines():
        parts = shlex.split(line)
        if len(parts) == 2 and parts[0] == "export" and "=" in parts[1]:
            key, value = parts[1].split("=", 1)
            os.environ[key] = value


def xr_to_robot(position, orientation_xyzw):
    p = _C @ np.asarray(position, dtype=float)
    r = _C_ROT * Rotation.from_quat(np.asarray(orientation_xyzw, dtype=float)) * _C_ROT.inv()
    return p, r


def main():
    fmt_dir = os.environ.get("SKUNK_DATA_FORMAT", "/workspace/skunk_data_format")
    tcp_command = load_struct(f"{fmt_dir}/command_data.json", "TcpCommand")
    tcp_state = load_struct(f"{fmt_dir}/sensor_data.json", "TcpState")

    rate_hz = float(os.environ.get("XR_RATE_HZ", "60"))
    pos_scale = float(os.environ.get("XR_POS_SCALE", "1.5"))
    fine_scale = float(os.environ.get("XR_FINE_SCALE", "0.3"))
    use_torso = os.environ.get("XR_USE_TORSO", "1") != "0"
    clutch_th = float(os.environ.get("XR_CLUTCH_TH", "0.5"))
    lock_z = os.environ.get("XR_LOCK_Z", "1") != "0"

    load_cloudxr_env(os.environ.get("CLOUDXR_DIR", os.path.expanduser("~/.cloudxr")))

    # isaacteleop は cloudxr.env 反映後に import (OpenXR ローダが環境変数を読む)
    from isaacteleop.retargeting_engine.deviceio_source_nodes import ControllersSource, HeadSource
    from isaacteleop.retargeting_engine.interface import OutputCombiner
    from isaacteleop.retargeting_engine.tensor_types.indices import ControllerInputIndex as C
    from isaacteleop.retargeting_engine.tensor_types.indices import HeadPoseIndex as H
    from isaacteleop.teleop_session_manager import TeleopSession, TeleopSessionConfig

    import pyarrow as pa
    from dora import Node

    # dataflow がまだ無くても待つ (起動順フリー化)
    node_id = os.environ.get("XR_NODE_ID", "xr_input")
    node = None
    while node is None:
        try:
            node = Node(node_id)
        except RuntimeError:
            print(f"[xr_input] dataflow 待ち (dynamic ノード `{node_id}` を持つ dataflow が未起動)…")
            time.sleep(2.0)

    # テレオペ状態
    engaged = False
    scale_active = pos_scale
    p_c0 = np.zeros(3)      # 係合時のコントローラ位置 (ロボット系)
    p_ee0 = np.zeros(3)     # 係合時の TCP (tcp_state から)
    p_target = np.zeros(3)
    R_xr_to_base = Rotation.identity()
    ee_now = None           # 最新の tcp_state

    def send(engaged_flag: int, p):
        buf = tcp_command.pack(timestamp=time.monotonic(),
                               x=float(p[0]), y=float(p[1]), z=float(p[2]),
                               engaged=engaged_flag)
        node.send_output("tcp_command", pa.array(np.frombuffer(buf, dtype=np.uint8)))

    stopped = False

    def drain_dora():
        # dora 入力 (tcp_state) を非ブロッキングで回収。STOP で stopped を立てる
        nonlocal stopped, ee_now
        while (event := node.try_recv()) is not None:
            if event["type"] == "STOP":
                stopped = True
                return
            if event["type"] == "INPUT" and event["id"] == "tcp_state":
                ts = tcp_state.unpack(bytes(event["value"].to_numpy(zero_copy_only=False)))
                ee_now = np.array([ts.x, ts.y, ts.z])

    def run_session():
        # XR セッション 1 回分。ランタイム切断などの例外は呼び出し側でリトライ
        nonlocal engaged, scale_active, p_c0, p_ee0, p_target, R_xr_to_base
        controllers = ControllersSource(name="controllers")
        head = HeadSource(name="head")
        pipeline = OutputCombiner({
            "right": controllers.output(ControllersSource.RIGHT),
            "head": head.output("head"),
        })
        period = 1.0 / rate_hz
        with TeleopSession(TeleopSessionConfig(app_name="xr_input", pipeline=pipeline)) as session:
            print("[xr_input] 接続。右グリップでクラッチ係合")
            while not stopped:
                t0 = time.monotonic()
                drain_dora()
                if stopped:
                    break

                result = session.step()
                ctrl = result["right"]
                head_r = result["head"]
                squeeze = 0.0 if ctrl.is_none else float(ctrl[C.SQUEEZE_VALUE])
                fine = (not ctrl.is_none) and float(ctrl[C.SECONDARY_CLICK]) > 0.5

                if squeeze < clutch_th or ctrl.is_none or not bool(ctrl[C.GRIP_IS_VALID]):
                    if engaged:
                        print("[xr_input] クラッチ解放")
                    engaged = False
                    send(0, p_target)
                else:
                    p_c, R_c = xr_to_robot(ctrl[C.GRIP_POSITION], ctrl[C.GRIP_ORIENTATION])
                    if use_torso and not head_r.is_none and bool(head_r[H.IS_VALID]):
                        # ヘッドセットのヨー基準 (体の向きを変えてもロボットが動かない)
                        p_h, R_h = xr_to_robot(head_r[H.POSITION], head_r[H.ORIENTATION])
                        fwd_h = R_h.apply([1.0, 0.0, 0.0])
                        R_torso_inv = Rotation.from_euler("z", -np.arctan2(fwd_h[1], fwd_h[0]))
                        p_c = R_torso_inv.apply(p_c - p_h)
                        R_c = R_torso_inv * R_c

                    if not engaged:
                        if ee_now is None:
                            # TCP 現在値が来るまで係合できない (dataflow 側の tcp_state 配線を確認)
                            send(0, p_target)
                        else:
                            fwd = R_c.apply([1.0, 0.0, 0.0])
                            heading = np.arctan2(fwd[1], fwd[0])
                            R_xr_to_base = Rotation.from_euler("z", -heading)
                            p_c0, p_ee0 = p_c.copy(), ee_now.copy()
                            p_target = ee_now.copy()
                            scale_active = fine_scale if fine else pos_scale
                            engaged = True
                            print(f"[xr_input] クラッチ係合 (tcp {ee_now.round(3).tolist()}, "
                                  f"scale {scale_active})")
                    if engaged:
                        scale = fine_scale if fine else pos_scale
                        if scale != scale_active:
                            # スケール切替は現在目標から継続 (跳ばない)
                            p_ee0, p_c0, scale_active = p_target.copy(), p_c.copy(), scale
                        p_target = p_ee0 + scale_active * R_xr_to_base.apply(p_c - p_c0)
                        if lock_z:
                            p_target[2] = p_ee0[2]  # 係合時の高さを維持 (高さは web GUI 側で操作)
                        send(1, p_target)

                time.sleep(max(0.0, period - (time.monotonic() - t0)))


    print(f"[xr_input] CloudXR ランタイムへ接続中… (rate {rate_hz:g} Hz, scale {pos_scale}, "
          f"torso 基準 {'ON' if use_torso else 'OFF'}, z 固定 {'ON' if lock_z else 'OFF'})")
    while not stopped:
        try:
            run_session()
        except Exception as e:  # ランタイム切断・OpenXR 失敗など。dora 接続は維持したまま再試行
            engaged = False
            send(0, p_target)
            print(f"[xr_input] XR セッション失敗/切断: {e} — 5 秒後に再接続")
            t_retry = time.monotonic()
            while not stopped and time.monotonic() - t_retry < 5.0:
                drain_dora()
                time.sleep(0.2)

    send(0, p_target)
    print("[xr_input] 終了")


if __name__ == "__main__":
    main()
