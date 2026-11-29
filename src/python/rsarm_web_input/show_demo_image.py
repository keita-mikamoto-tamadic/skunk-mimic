"""show_demo_image — デモ記録の画像 (demo_NNN_image.npz) を確認する。dora は不要。

    cd src/python
    .venv/bin/python rsarm_web_input/show_demo_image.py                  # 最新のデモを再生
    .venv/bin/python rsarm_web_input/show_demo_image.py <demo_NNN_image.npz>
    .venv/bin/python rsarm_web_input/show_demo_image.py --mp4 out.mp4    # 動画に書き出すだけ (窓を開かない)

再生中のキー: Space = 一時停止 / 再開、← → (または a / d) = 1 枚戻る / 進む、q か Esc = 終了。
左上に 番号・時刻 [s] を重ねる。同じ名前の demo_NNN.npz があれば、その時刻の箱位置も出す。
"""

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lib.il import demo as demo_io  # デモのファイルの形式

DEMO_ROOT = demo_io.demo_root()


def latest() -> Path:
    files = sorted(DEMO_ROOT.glob("run_*/demo_*_image.npz"), key=lambda p: p.stat().st_mtime)
    if not files:
        sys.exit(f"画像つきのデモが無い: {DEMO_ROOT}/run_*/demo_*_image.npz")
    return files[-1]


def main():
    ap = argparse.ArgumentParser(description="デモ記録の画像を再生 / 動画に書き出す")
    ap.add_argument("file", nargs="?", help="demo_NNN_image.npz (省略で最新)")
    ap.add_argument("--mp4", help="この名前の動画に書き出して終了")
    args = ap.parse_args()

    path = Path(args.file) if args.file else latest()
    images = demo_io.DemoImages(path)
    im, t, jpeg = images.fields, images.t, images.fields["jpeg"]
    n = len(t)
    fps = (n - 1) / (t[-1] - t[0]) if n > 1 else 30.0
    print(f"{path}\n  {n} 枚, {im['width']}x{im['height']}, JPEG 品質 {im['quality']}, "
          f"{jpeg.size / 1e6:.1f} MB, {t[0]:.2f}〜{t[-1]:.2f} s ({fps:.1f} fps)"
          + (", 上限で打ち切り" if int(im["truncated"]) else ""))
    if n > 1:
        dt = np.diff(t) * 1e3
        print(f"  画像の間隔: 平均 {dt.mean():.1f} ms, 最大 {dt.max():.1f} ms, "
              f"50 ms 超 {int((dt > 50).sum())} 回")

    # 対になる関節側の記録 (あれば箱位置を重ねる)
    demo = path.with_name(path.name.replace("_image.npz", ".npz"))
    rec = demo_io.read_demo(demo) if demo.is_file() else None
    if rec is not None:
        print(f"  {demo.name}: {len(rec['t'])} サンプル, {rec['t'][0]:.2f}〜{rec['t'][-1]:.2f} s")

    def frame(i: int) -> np.ndarray:
        img = images.bgr(i)
        text = f"{i + 1}/{n}  t={t[i]:.2f}s"
        if rec is not None:
            k = min(int(np.searchsorted(rec["t"], t[i])), len(rec["t"]) - 1)
            b = rec["box"][k]
            text += (f"  box=({b[0]:.3f},{b[1]:.3f}) yaw={np.degrees(b[3]):.0f}deg"
                     if rec["box_valid"][k] else "  box=--")
        cv2.putText(img, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 3)
        cv2.putText(img, text, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255), 1)
        return img

    if args.mp4:
        out = cv2.VideoWriter(args.mp4, cv2.VideoWriter_fourcc(*"mp4v"), fps,
                              (int(im["width"]), int(im["height"])))
        for i in range(n):
            out.write(frame(i))
        out.release()
        print(f"  書き出し: {args.mp4}")
        return

    i, playing = 0, True
    while True:
        cv2.imshow(path.name, frame(i))
        wait = max(1, int((t[i + 1] - t[i]) * 1e3)) if playing and i + 1 < n else 30
        key = cv2.waitKeyEx(wait)
        if key in (ord("q"), 27):
            break
        if key == ord(" "):
            playing = not playing
        elif key in (ord("a"), 65361, 2424832):     # ←
            playing, i = False, max(i - 1, 0)
        elif key in (ord("d"), 65363, 2555904):     # →
            playing, i = False, min(i + 1, n - 1)
        elif playing and i + 1 < n:
            i += 1
        try:
            if cv2.getWindowProperty(path.name, cv2.WND_PROP_VISIBLE) < 1:   # 窓を × で閉じた
                break
        except cv2.error:       # Qt 版の OpenCV は、閉じた窓を調べると例外になる
            break
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
