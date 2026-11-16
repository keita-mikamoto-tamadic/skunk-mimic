"""realsense_camera — RealSense の画像を配る dora ノード (用途を限らないカメラドライバ)。

    realsense_camera ──image (bgr8)──▶ realsense_box / 任意の購読者
                     └─depth (z16) ──▶ (REALSENSE_DEPTH=1 のときだけ)

画像の形式・metadata は lib/image_msg.py。受ける側は
    img, meta = decode_image(event);  K = intrinsics_of(meta)
だけでよく、pyrealsense2 は要らない (カメラを開くのはこのノードだけ。RealSense は同時に
1 プロセスからしか開けないので、画像が要るノードはここから受け取る)。

カメラが無くても止まらない: 未接続・切断中は何も送らず、RETRY_SEC ごとに繋ぎ直す
(dataflow を道連れにしない。購読側は「画像が来ない」で判断する)。

設定 (dataflow YAML の env):
  REALSENSE_WIDTH / REALSENSE_HEIGHT   既定 1280 x 720
  REALSENSE_FPS      上限。既定 30。その解像度で出せる最大に自動で下がる (USB 2 だと 720p は 15)
  REALSENSE_DEPTH    1 で depth も送る (カラーに位置合わせ済み。内部パラメータは image と共通)
  REALSENSE_SERIAL   複数台つないだときの指定

YAML 例:
  - id: realsense_camera
    path: ../src/python/run_node.bash
    args: realsense_camera/realsense_camera.py
    inputs:
      tick: dora/timer/millis/20      # 新フレームを見に行く周期 (送信はカメラの fps)
    outputs: [image, depth]
  受ける側は `image: {source: realsense_camera/image, queue_size: 1}` で最新だけ処理する。

依存: pyrealsense2 — pyproject には入れていない (Jetson では wheel が無いことがある)。
  cd src/python && uv pip install --python .venv/bin/python pyrealsense2
"""

import os
import sys
import threading
import time

from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.image_msg import send_image
from lib.realsense import RealSense

RETRY_SEC = 2.0     # 再接続の間隔
SILENT_SEC = 2.0    # これだけフレームが来なければ切断とみなして開き直す


class Opener:
    """カメラを別スレッドで開く (開くのに 0.1〜1 秒かかるので、イベントループを止めにくくする)。"""

    def __init__(self, opts: dict):
        self._opts = opts
        self._thread = None
        self._result = None
        self._last_try = -1e9
        self._fail_logged = False

    def _open(self):
        try:
            self._result = RealSense(**self._opts)
        except Exception as e:
            self._result = e

    def open_now(self):
        """その場で 1 回試す (結果は次の poll() が返す)。"""
        self._thread = threading.Thread(target=self._open, daemon=True)
        self._thread.start()
        self._thread.join()
        self._last_try = time.monotonic()

    def poll(self, now: float):
        """開けたら RealSense、まだなら None。RETRY_SEC ごとに試し直す。"""
        if self._thread is None:
            if now - self._last_try > RETRY_SEC:
                self._last_try = now
                self._thread = threading.Thread(target=self._open, daemon=True)
                self._thread.start()
            return None
        if self._thread.is_alive():
            return None
        self._thread, result, self._result = None, self._result, None
        if isinstance(result, Exception):
            if not self._fail_logged:
                print(f"[realsense_camera] カメラ無しで待機: {result}")
                self._fail_logged = True
            return None
        self._fail_logged = False
        return result


def main():
    opts = dict(width=int(os.environ.get("REALSENSE_WIDTH", "1280")),
                height=int(os.environ.get("REALSENSE_HEIGHT", "720")),
                fps=int(os.environ.get("REALSENSE_FPS", "30")),
                depth=os.environ.get("REALSENSE_DEPTH", "0") == "1",
                serial=os.environ.get("REALSENSE_SERIAL") or None)
    opener = Opener(opts)
    opener.open_now()   # 初回は tick が流れ始める前に済ませる (ライブラリ読み込み + 接続で約 1 秒)
    node = Node()
    camera = None
    last_frame = -1e9

    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT" or event["id"] != "tick":
            continue

        now = time.monotonic()
        if camera is None:
            camera = opener.poll(now)
            if camera is None:
                continue
            last_frame = now
            print(f"[realsense_camera] 接続: {camera.describe()}, "
                  f"{opts['width']}x{opts['height']}")
            if camera.fps < opts["fps"]:
                print(f"[realsense_camera] 注意: {opts['fps']} fps は出せず {camera.fps} fps "
                      f"(USB {camera.usb}。USB 3 のケーブル/ポートなら上がる)")

        try:
            frame = camera.poll()
            if frame is None and now - last_frame > SILENT_SEC:
                raise RuntimeError(f"{SILENT_SEC:.0f} 秒フレームが来ない")
        except Exception as e:
            print(f"[realsense_camera] 切断 ({e}) — 再接続を試みる")
            camera.close()
            camera = None
            continue
        if frame is None:
            continue
        last_frame = now
        send_image(node, "image", frame.color, "bgr8", camera.intrinsics)
        if frame.depth is not None:
            send_image(node, "depth", frame.depth, "z16", camera.intrinsics,
                       depth_scale=float(camera.depth_scale))

    if camera is not None:
        camera.close()


if __name__ == "__main__":
    main()
