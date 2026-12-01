"""robot_info: robot_control_manager (RCM) が配る設定 (robot_config の JSON) を受け取る。

ROBOT_CONFIG を読むのは RCM だけで、既定値を埋めた JSON 全体を robot_info (UTF-8 の JSON を UInt8 の配列で)
として起動直後と 1 秒ごとに出す。他のノードは dataflow の yaml で

    inputs:
      robot_info: robot_control_manager/robot_info

を繋ぎ、ここで受け取る。受け取るのは dict (JSON そのまま。形は robot_config/README.md)。既定値は RCM が
埋めてあるので、ここにも各ノードにも既定値や検証は書かない (必要な値を取るだけ)::

    info = robot_info.wait(node, "my_node")          # Node() の直後。届くまで待つ
    if info is None:                                 # 待っている間に停止した
        return
    names = robot_info.axis_names(info)
    limit = info["axes"][0]["lifecycle"]["mech_lim_max"]

リミット (velocity_limit / accel_limit) は数値か文字列 "nan" (リミットなし) なので、使うなら limit() を通す。

標準ライブラリだけで動く (dora の外のツール data_viewer.py / web_monitor.py も decode を使う)。
"""

import json
import math
import sys
import time

INPUT_ID = "robot_info"


def decode(value) -> dict:
    """INPUT イベントの value (UInt8 の配列)、または bytes → 設定の dict。"""
    if not isinstance(value, (bytes, bytearray)):
        value = bytes(value.to_numpy(zero_copy_only=False))
    return json.loads(value.decode("utf-8"))


def wait(node, who: str = "node"):
    """最初の robot_info が届くまで待ち、設定の dict を返す。

    待っている間に届いた他の入力は捨てる (設定が無いと解釈できないため)。停止要求が来た、入力が閉じた
    (RCM が終了した) ときは None。待ちが続くときは 5 秒ごとにその旨を出す。
    """
    next_log = time.monotonic() + 5.0
    while True:
        event = node.next(timeout=0.5)
        if event is None:                       # イベントの流れが終わった
            return None
        kind = event["type"]
        if kind == "INPUT" and event["id"] == INPUT_ID:
            return decode(event["value"])
        if kind == "STOP":
            return None
        if kind == "INPUT_CLOSED" and event.get("id") == INPUT_ID:
            print(f"[{who}] robot_info を受け取る前に robot_control_manager が終了した",
                  file=sys.stderr, flush=True)
            return None
        if time.monotonic() >= next_log:
            next_log += 5.0
            print(f"[{who}] robot_info を待っています (robot_control_manager が動いていて、"
                  "yaml で robot_info が繋がっていますか)", file=sys.stderr, flush=True)


def axis_names(info: dict) -> list:
    """軸の名前 (並びが軸の番号)。"""
    return [axis["name"] for axis in info["axes"]]


def limit(value) -> float:
    """リミットの値 (数値、または "nan" = リミットなし) → float。"""
    return math.nan if isinstance(value, str) else float(value)
