"""RealSense を開く薄いラッパ (realsense_camera ノードと、dataflow 無しで動く calibrate.py が共用)。

カラーは常に、depth は指定したときだけ開く。depth はカラー画像に位置合わせして返すので、
同じ画素 (u, v) がカラーと depth で同じ点を指し、内部パラメータもカラーのもの 1 組で済む。

フレームレートは「指定値以下で、その解像度で出せる最大」を選ぶ。USB 2 接続だと出せる組み合わせが
大きく減る (D435I: 1280x720 のカラーは 15 fps まで、depth は 6 fps まで) ので、固定値で開くと
ケーブルを替えただけで起動しなくなるため。

RealSense は同時に 1 プロセスからしか開けない。
"""

from collections import namedtuple

import numpy as np

Frame = namedtuple("Frame", ["color", "depth"])   # color: BGR (H,W,3) uint8 / depth: (H,W) uint16 か None


class RealSense:
    def __init__(self, width: int = 1280, height: int = 720, fps: int = 30,
                 depth: bool = False, serial: str | None = None):
        import pyrealsense2 as rs
        self._rs = rs
        # 未接続のまま pipeline.start() を呼ぶと 15 秒ブロックするので、先に有無を確認する
        devices = [d for d in rs.context().query_devices()
                   if serial is None or d.get_info(rs.camera_info.serial_number) == serial]
        if not devices:
            raise RuntimeError("RealSense が接続されていない" + (f" (serial {serial})" if serial else ""))
        dev = devices[0]
        self.name = dev.get_info(rs.camera_info.name)
        self.serial = dev.get_info(rs.camera_info.serial_number)
        self.usb = dev.get_info(rs.camera_info.usb_type_descriptor)

        wanted = [(rs.stream.color, rs.format.bgr8)] + ([(rs.stream.depth, rs.format.z16)] if depth else [])
        rates = [self._rates(dev, stream, fmt, width, height) for stream, fmt in wanted]
        common = sorted(set.intersection(*rates))
        usable = [r for r in common if r <= fps]
        if not usable:
            raise RuntimeError(
                f"{width}x{height} を {fps} fps 以下で出せない (USB {self.usb}): "
                + ", ".join(f"{s.name} {sorted(r)}" for (s, _), r in zip(wanted, rates)))
        self.fps = usable[-1]

        cfg = rs.config()
        cfg.enable_device(self.serial)
        for stream, fmt in wanted:
            cfg.enable_stream(stream, width, height, fmt, self.fps)
        self._pipeline = rs.pipeline()
        profile = self._pipeline.start(cfg)
        i = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.intrinsics = {"fx": i.fx, "fy": i.fy, "cx": i.ppx, "cy": i.ppy, "dist": list(i.coeffs)}
        self._align = rs.align(rs.stream.color) if depth else None
        self.depth_scale = (profile.get_device().first_depth_sensor().get_depth_scale()
                            if depth else None)                       # m / カウント

    def _rates(self, dev, stream, fmt, width, height) -> set:
        return {p.fps() for s in dev.query_sensors() for p in s.get_stream_profiles()
                if p.stream_type() == stream and p.format() == fmt and p.is_video_stream_profile()
                and (p.as_video_stream_profile().width(), p.as_video_stream_profile().height())
                == (width, height)}

    def describe(self) -> str:
        return (f"{self.name} (serial {self.serial}, USB {self.usb}) "
                f"{'color+depth' if self._align else 'color'} @ {self.fps} fps")

    def _unpack(self, frames):
        if self._align is not None:
            frames = self._align.process(frames)
        color = frames.get_color_frame()
        if not color:
            return None
        depth = frames.get_depth_frame() if self._align is not None else None
        if self._align is not None and not depth:
            return None
        return Frame(np.asanyarray(color.get_data()).copy(),
                     np.asanyarray(depth.get_data()).copy() if depth else None)

    def poll(self):
        """新しいフレームがあれば Frame、無ければ None (ブロックしない)。"""
        ok, frames = self._pipeline.try_wait_for_frames(0)
        return self._unpack(frames) if ok else None

    def wait(self, timeout_ms: int = 2000) -> Frame:
        frame = self._unpack(self._pipeline.wait_for_frames(timeout_ms))
        if frame is None:
            raise RuntimeError("RealSense: フレームが欠けている")
        return frame

    def close(self):
        try:
            self._pipeline.stop()
        except Exception:
            pass
