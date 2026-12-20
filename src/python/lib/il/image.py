"""カメラ画像を方策の入力にする。デモの変換 (lerobot_ws/convert_demos.py) と実行ノード (rsarm_policy) が同じ関数を通る。

学習に使う画像は、収録ノードが保存した大きさ (source) に縮小して JPEG にしたものを、(切り抜くなら切り抜いて)
データセットの大きさ (size) に縮小したもの。実行時はカメラの画像を同じ順に通す (JPEG は通らない)。切り抜きの決め方は lerobot_ws/README.md。
"""

from __future__ import annotations

import numpy as np

from . import demo as demo_io


def crop_box(crop, width: int, height: int) -> tuple:
    """切り抜く範囲 ``crop`` = (left, top, right, bottom) (画像の幅・高さに対する割合 0..1) → 画素 (x0, y0, x1, y1)。"""
    left, top, right, bottom = (float(v) for v in crop)
    if not (0.0 <= left < right <= 1.0 and 0.0 <= top < bottom <= 1.0):
        raise ValueError(f"crop {list(crop)}: 0 <= left < right <= 1、0 <= top < bottom <= 1 にする")
    x0, y0, x1, y1 = round(left * width), round(top * height), round(right * width), round(bottom * height)
    if x1 <= x0 or y1 <= y0:
        raise ValueError(f"crop {list(crop)}: {width}x{height} の画像では 1 画素も残らない")
    return x0, y0, x1, y1


def crop_image(image, crop):
    """画像 (height, width, ...) を ``crop`` (割合) で切り抜く。None ならそのまま。"""
    if crop is None:
        return image
    x0, y0, x1, y1 = crop_box(crop, image.shape[1], image.shape[0])
    return image[y0:y1, x0:x1]


def scale_image(bgr, size, source=None, crop=None):
    """カメラ画像 (BGR) → データセットの画像: (height, width, 3) uint8 RGB、大きさ ``size`` = (width, height)。
    ``source``: カメラから直接来た画像のとき、収録ノードがデモの画像を保存した大きさ。先にその大きさへ縮小する
    (収録と同じ手順)。``crop``: その大きさの画像から切り抜く範囲 (割合。crop_box)。"""
    import cv2

    def resize(image, target):
        if target and (image.shape[1], image.shape[0]) != tuple(target):
            image = cv2.resize(image, tuple(target), interpolation=cv2.INTER_AREA)
        return image

    bgr = resize(crop_image(resize(bgr, source), crop), size)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def step_images(demo: dict, size, crop=None):
    """デモ (demo.load_demo) の各ステップで収録ノードが持っていた画像: (N, height, width, 3) uint8 RGB と、
    画像が保存されていた大きさ (width, height)。``crop`` は scale_image と同じ。そのステップの時刻までに保存された最新の画像を使う
    (画像は 30 Hz、ステップは 50 Hz なので同じ画像が続くことがある)。"""
    images = demo_io.DemoImages(demo_io.image_file(demo["path"]))
    index = np.clip(np.searchsorted(images.t, demo["t"], side="right") - 1, 0, len(images) - 1)
    decoded = {}
    for i in np.unique(index):
        decoded[i] = scale_image(images.bgr(i), size, crop=crop)
    return np.stack([decoded[i] for i in index]), images.size
