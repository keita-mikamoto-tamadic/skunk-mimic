"""カメラ画像を方策の入力にする。デモの変換 (lerobot_ws/convert_demos.py) と実行ノード (rsarm_policy) が同じ関数を通る。

学習に使う画像は、収録ノードが保存した大きさ (source) に縮小して JPEG にしたものを、さらにデータセットの
大きさ (size) に縮小したもの。実行時はカメラの画像を source → size の順に縮小する (JPEG は通らない)。
"""

from __future__ import annotations

import numpy as np

from . import demo as demo_io


def scale_image(bgr, size, source=None):
    """カメラ画像 (BGR) → データセットの画像: (height, width, 3) uint8 RGB、大きさ ``size`` = (width, height)。
    ``source``: カメラから直接来た画像のとき、収録ノードがデモの画像を保存した大きさ。先にその大きさへ縮小する
    (収録と同じ手順)。"""
    import cv2

    for target in (source, size):
        if target and (bgr.shape[1], bgr.shape[0]) != tuple(target):
            bgr = cv2.resize(bgr, tuple(target), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def step_images(demo: dict, size):
    """デモ (demo.load_demo) の各ステップで収録ノードが持っていた画像: (N, height, width, 3) uint8 RGB と、
    画像が保存されていた大きさ (width, height)。そのステップの時刻までに保存された最新の画像を使う
    (画像は 30 Hz、ステップは 50 Hz なので同じ画像が続くことがある)。"""
    images = demo_io.DemoImages(demo_io.image_file(demo["path"]))
    index = np.clip(np.searchsorted(images.t, demo["t"], side="right") - 1, 0, len(images) - 1)
    decoded = {}
    for i in np.unique(index):
        decoded[i] = scale_image(images.bgr(i), size)
    return np.stack([decoded[i] for i in index]), images.size
