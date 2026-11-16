"""カメラ画像を dora で受け渡すときの約束事 (カメラの種類によらない)。

画像は生の画素列を 1 次元の Arrow 配列で送り、形と内部パラメータは dora の metadata に載せる
(制御系の構造体と違って大きさが設定で変わるので、src/data_format の固定長構造体にはしない)。

    encoding    "bgr8" (H×W×3, uint8) / "z16" (H×W, uint16。depth_scale を掛けると m)
    width, height
    fx, fy, cx, cy, distortion   その画像の内部パラメータ (OpenCV 流儀。distortion は 5 係数)
    depth_scale                  z16 のときだけ。1 カウントあたりの m

送る側: send_image(node, "image", bgr, "bgr8", intrinsics)
受ける側: img, meta = decode_image(event);  K = intrinsics_of(meta)
"""

import numpy as np
import pyarrow as pa

_SHAPES = {"bgr8": (np.uint8, 3), "rgb8": (np.uint8, 3), "z16": (np.uint16, 1), "mono8": (np.uint8, 1)}


def send_image(node, output: str, img: np.ndarray, encoding: str, intrinsics: dict | None = None,
               **extra):
    """img を output に送る。intrinsics は {"fx","fy","cx","cy","dist"}。extra は metadata に足す。"""
    dtype, channels = _SHAPES[encoding]
    if img.dtype != dtype or (img.ndim == 3 and img.shape[2] != channels):
        raise ValueError(f"{encoding} と合わない画像: dtype={img.dtype}, shape={img.shape}")
    meta = {"encoding": encoding, "width": int(img.shape[1]), "height": int(img.shape[0])}
    if intrinsics is not None:
        meta.update(fx=float(intrinsics["fx"]), fy=float(intrinsics["fy"]),
                    cx=float(intrinsics["cx"]), cy=float(intrinsics["cy"]),
                    distortion=[float(v) for v in intrinsics.get("dist", [0.0] * 5)])
    meta.update(extra)
    node.send_output(output, pa.array(img.ravel()), meta)


def decode_image(event) -> tuple[np.ndarray, dict]:
    """INPUT イベント → (画像, metadata)。画像は受信バッファを直接指す読み取り専用の配列
    (書き込むなら .copy())。"""
    meta = event["metadata"]
    dtype, channels = _SHAPES[meta["encoding"]]
    flat = event["value"].to_numpy(zero_copy_only=False)
    if flat.dtype != dtype:
        raise ValueError(f"{meta['encoding']} なのに要素型が {flat.dtype}")
    shape = (meta["height"], meta["width"]) + ((channels,) if channels > 1 else ())
    return flat.reshape(shape), meta


def intrinsics_of(meta: dict) -> dict | None:
    """metadata → {"fx","fy","cx","cy","dist"} (送り手が内部パラメータを載せていなければ None)。"""
    if "fx" not in meta:
        return None
    return {"fx": meta["fx"], "fy": meta["fy"], "cx": meta["cx"], "cy": meta["cy"],
            "dist": list(meta.get("distortion", [0.0] * 5))}
