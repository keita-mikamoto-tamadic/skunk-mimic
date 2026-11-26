"""rerun_viewer — 受け取った入力を何でも Rerun に流す dora ノード (表示と記録)。

    任意のノード ──<input>──▶ rerun_viewer ──▶ Rerun ビューア / .rrd ファイル

入力名がそのまま Rerun の entity 名になる。中身の解釈は入力ごとに自動で決まる:

  画像      metadata に encoding があるもの (lib/image_msg.py の形式。realsense_camera の image / depth)
            bgr8・rgb8・mono8 → 画像、z16 → 距離画像 (depth_scale で m に換算)
  構造体    src/data_format の構造体のバイト列 → フィールドごとの時系列グラフ <input>/<field>。
            複数個並んだもの (motor_status = 軸数 × AxisAct) は <input>/<番号>/<field>。
            どの構造体かは、入力名が構造体名と同じなら自動 (box_pose → BoxPose、tcp_state → TcpState)。
            違う名前なら RERUN_STRUCTS で指定する
  数値配列  float / int の Arrow 配列 → 要素ごとの時系列 <input>/<番号> (16 要素まで)
  その他    解釈できないものは、最初の 1 回だけ「受信したが解釈できない」と Rerun のログに出す

配線するだけで増やせる (このノードのコードは触らない):
  - id: rerun_viewer
    path: ../src/python/run_node.bash
    args: rerun_viewer/rerun_viewer.py
    env:
      RERUN_STRUCTS: "motor_status=AxisAct"
    inputs:
      image: {source: realsense_camera/image, queue_size: 1}
      box_pose: realsense_box/box_pose
      motor_status: device_control_manager/motor_status

設定 (env):
  RERUN_MODE     spawn (既定): このマシンの画面にビューアを開く
                 serve: ブラウザ用に配信する (画面の無いマシン向け。開く URL を起動時に表示)
                 none:  ビューア無し (RERUN_SAVE だけ使うとき)
  RERUN_SAVE     .rrd の保存先。指定すると記録もする (あとで `rerun <file>.rrd` で再生。serve とは併用不可)
  RERUN_STRUCTS  "入力名=構造体名" を空白区切りで (例 "motor_status=AxisAct status2=AxisAct")
  RERUN_MAX_HZ   構造体・数値配列を流す上限 [Hz] (入力ごと。既定 50。0 で無制限)。
                 画像は間引かない (配線側の queue_size: 1 で最新だけ受ける)
  RERUN_JPEG     カラー画像を JPEG にして流すときの品質 (1〜100)。既定 0 = 無圧縮。
                 記録するとき (1280x720 の無圧縮は毎秒 40 MB) や serve のときに指定する
  RERUN_APP      Rerun 上のアプリ名 (既定 skunk-mimic)
  RERUN_FLUSH_TICK_SECS  SDK がまとめて送る間隔 [s] (Rerun 自身の設定)。ビューアへ流すときの既定は 0.008

ビューアが開けない・接続が切れても止まらない (dataflow を道連れにしない)。

依存: rerun-sdk — pyproject には入れていない。
  cd src/python && uv pip install --python .venv/bin/python rerun-sdk
"""

import importlib
import os
import pkgutil
import re
import socket
import subprocess
import sys
import time

import numpy as np
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import lib
from lib.image_msg import decode_image

GRPC_PORT = 9876
WEB_PORT = 9090
MAX_ARRAY = 16   # 数値配列をグラフにする要素数の上限


def load_structs() -> dict:
    """lib/*_format.py (自動生成) から {構造体名の小文字・区切り無し: (size, fields, unpack)}。"""
    structs = {}
    for info in pkgutil.iter_modules(lib.__path__):
        if not info.name.endswith("_format"):
            continue
        mod = importlib.import_module(f"lib.{info.name}")
        for name in dir(mod):
            if not name.endswith("_FIELDS"):
                continue
            base = name[: -len("_FIELDS")]                      # 例 BOX_POSE
            unpack = getattr(mod, f"unpack_{base.lower()}", None)
            size = getattr(mod, f"{base}_SIZE", None)
            if unpack is not None and size is not None:
                structs[base.replace("_", "").lower()] = (size, list(getattr(mod, name)), unpack)
    return structs


def struct_key(name: str) -> str:
    return re.sub(r"[^a-z0-9]", "", name.lower())


def open_viewer():
    """このマシンの画面にビューアを開く (既に開いていればそれを使う)。

    rr.spawn() は使わない: ビューアがこのノードの標準出力を引き継ぐので、dora から見ると
    ノードが終わったあとも出力が閉じず、停止のたびに 15 秒待たされて強制終了になる。
    ビューアは dataflow を止めても残る (記録を見返せる。次の起動でもそのまま使う)。
    """
    with socket.socket() as s:
        s.settimeout(0.3)
        if s.connect_ex(("127.0.0.1", GRPC_PORT)) == 0:
            return
    # PATH 上の別の rerun (版が違うと表示が崩れる) ではなく、この venv の SDK と同じ版を使う
    own = os.path.join(os.path.dirname(sys.executable), "rerun")
    subprocess.Popen([own if os.path.isfile(own) else "rerun", "--port", str(GRPC_PORT)],
                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                     start_new_session=True)
    deadline = time.monotonic() + 10.0
    while time.monotonic() < deadline:          # 待ち受けを始めるまで待つ (それまでに流した分は捨てられる)
        with socket.socket() as s:
            s.settimeout(0.3)
            if s.connect_ex(("127.0.0.1", GRPC_PORT)) == 0:
                return
        time.sleep(0.2)
    print("[rerun_viewer] ビューアが 10 秒で立ち上がらない — 続行する")


def start_rerun(rr):
    """RERUN_MODE / RERUN_SAVE に従って出力先を決める。失敗しても例外は外に出さない。"""
    mode = os.environ.get("RERUN_MODE", "spawn")
    save = os.environ.get("RERUN_SAVE") or None
    if mode in ("spawn", "serve"):
        # SDK の既定は 200 ms ごとのまとめ送り。画像が 6 枚ずつ固まって届くので、表示が
        # 0.09〜0.35 s 遅れでカクつく (実測)。8 ms にすると 0.15 s 前後で一定になる
        os.environ.setdefault("RERUN_FLUSH_TICK_SECS", "0.008")
    rr.init(os.environ.get("RERUN_APP", "skunk-mimic"))
    try:
        if mode == "serve":
            if save:
                print("[rerun_viewer] serve では RERUN_SAVE は使えない — 記録しない")
            uri = rr.serve_grpc(grpc_port=GRPC_PORT)
            rr.serve_web_viewer(web_port=WEB_PORT, open_browser=False, connect_to=uri)
            host = socket.gethostname()
            print(f"[rerun_viewer] ブラウザで開く: http://{host}:{WEB_PORT}/"
                  f"?url=rerun%2Bhttp://{host}:{GRPC_PORT}/proxy  (名前で届かなければ IP に置き換える)")
            return
        sinks = []
        if mode == "spawn":
            open_viewer()
            sinks.append(rr.GrpcSink(f"rerun+http://127.0.0.1:{GRPC_PORT}/proxy"))
        elif mode != "none":
            print(f"[rerun_viewer] RERUN_MODE={mode} は不明 — ビューア無しで続行")
        if save:
            os.makedirs(os.path.dirname(os.path.abspath(save)), exist_ok=True)
            sinks.append(rr.FileSink(save))
            print(f"[rerun_viewer] 記録: {save}")
        if sinks:
            rr.set_sinks(*sinks)
        else:
            print("[rerun_viewer] 出力先が無い (RERUN_MODE=none かつ RERUN_SAVE 無し) — 受信するだけ")
    except Exception as e:
        print(f"[rerun_viewer] Rerun を開始できない ({e}) — 受信するだけで続行")


class Logger:
    def __init__(self, rr):
        self.rr = rr
        self.structs = load_structs()
        self.assigned = {}                       # 入力名 → 構造体キー (RERUN_STRUCTS)
        for pair in os.environ.get("RERUN_STRUCTS", "").split():
            name, _, struct_name = pair.partition("=")
            if struct_key(struct_name) in self.structs:
                self.assigned[name] = struct_key(struct_name)
            else:
                print(f"[rerun_viewer] RERUN_STRUCTS: 構造体 {struct_name} は無い "
                      f"(あるのは {sorted(self.structs)})")
        max_hz = float(os.environ.get("RERUN_MAX_HZ", "50"))
        self.min_dt = 1.0 / max_hz if max_hz > 0 else 0.0
        self.jpeg = int(os.environ.get("RERUN_JPEG", "0"))
        self.last = {}                           # 入力名 → 最後に流した時刻
        self.kind = {}                           # 入力名 → 解釈の説明 (初回にログへ出す)

    def _announce(self, name: str, kind: str):
        if self.kind.get(name) != kind:
            self.kind[name] = kind
            print(f"[rerun_viewer] {name}: {kind}")

    def _throttled(self, name: str) -> bool:
        now = time.monotonic()
        if now - self.last.get(name, -1e9) < self.min_dt:
            return True
        self.last[name] = now
        return False

    def handle(self, event):
        rr, name, meta = self.rr, event["id"], event["metadata"]
        if "encoding" in meta:
            img, _ = decode_image(event)
            enc = meta["encoding"]
            self._announce(name, f"画像 {enc} {meta['width']}x{meta['height']}")
            if enc == "z16":
                rr.log(name, rr.DepthImage(img, meter=1.0 / meta.get("depth_scale", 0.001)))
            elif self.jpeg > 0 and enc in ("bgr8", "rgb8"):
                import cv2
                bgr = img if enc == "bgr8" else img[:, :, ::-1]
                ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg])
                if ok:
                    rr.log(name, rr.EncodedImage(contents=buf.tobytes(), media_type="image/jpeg"))
            else:
                rr.log(name, rr.Image(img, color_model={"bgr8": "BGR", "rgb8": "RGB", "mono8": "L"}[enc]))
            return

        value = event["value"]
        key = self.assigned.get(name, struct_key(name))
        if key in self.structs and str(value.type) == "uint8":
            size, fields, unpack = self.structs[key]
            n, rest = divmod(len(value), size)
            if n > 0 and rest == 0:
                self._announce(name, f"構造体 {key} × {n} ({size} B)")
                if self._throttled(name):
                    return
                buf = value.to_numpy(zero_copy_only=False).tobytes()
                for i in range(n):
                    rec = unpack(buf, i * size)
                    prefix = name if n == 1 else f"{name}/{i}"
                    for field in fields:
                        v = getattr(rec, field, None)
                        if isinstance(v, (int, float, bool)) and field != "timestamp":
                            rr.log(f"{prefix}/{field}", rr.Scalars(float(v)))
                return
            self._announce(name, f"構造体 {key} ({size} B) と長さが合わない: {len(value)} B — 解釈しない")
            return

        arr = value.to_numpy(zero_copy_only=False)
        if arr.dtype.kind in "fiu" and str(value.type) != "uint8" and arr.size <= MAX_ARRAY:
            self._announce(name, f"数値配列 {value.type} × {arr.size}")
            if self._throttled(name):
                return
            for i, v in enumerate(arr):
                rr.log(f"{name}/{i}" if arr.size > 1 else name, rr.Scalars(float(v)))
            return

        if name not in self.kind:
            hint = " (構造体なら RERUN_STRUCTS で指定)" if str(value.type) == "uint8" else ""
            self._announce(name, f"解釈できない: {value.type} × {len(value)}{hint}")
            rr.log(name, rr.TextLog(f"受信したが解釈できない: {value.type} × {len(value)}{hint}",
                                    level="WARN"))


def main():
    import rerun as rr
    start_rerun(rr)
    logger = Logger(rr)
    node = Node()
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        try:
            logger.handle(event)
        except Exception as e:      # 1 つの入力の不具合で全体を止めない
            if logger.kind.get(event["id"]) != "error":
                logger.kind[event["id"]] = "error"
                print(f"[rerun_viewer] {event['id']}: 流せない ({type(e).__name__}: {e})")
    try:
        rr.disconnect()             # .rrd を閉じる
    except Exception:
        pass


if __name__ == "__main__":
    main()
