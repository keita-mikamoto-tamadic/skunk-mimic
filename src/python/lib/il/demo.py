"""デモのファイルの形式と、方策の周期のサンプルへの変換。書く側 (収録) と読む側 (変換・評価・シム) の両方がここを使う。

1 デモ = 2 ファイル。どちらも収録ノード (src/python/rsarm_web_input) が書く。タスクは知らない (ロボットの生の信号)。

    demo_NNN.npz        motor_status ごと (500 Hz) に 1 サンプル
        t            (N,)     記録開始からの時刻 [s]
        joint_pos    (N, 4)   実測の関節角 [rad]
        joint_vel    (N, 4)   実測の関節速度 [rad/s]
        joint_cmd    (N, 4)   モータが保持している関節指令角 [rad] (古いデモには無い)
        tcp          (N, 3)   指令角から求めた TCP 位置 [m]
        goal         (N, 3)   コントローラの TCP ゴール [m]
        drive        (N, 3)   キー操作の入力 -1..1
        box          (N, 4)   箱の x, y, z, yaw (検出できていない間は最後の値。一度も検出できていなければ nan)
        box_valid    (N,)     1 = その時点で検出できている
        joint_names  (4,)     関節の並び
    demo_NNN_image.npz  記録中に届いたカメラ画像 (縮小して JPEG)
        t            (M,)     各画像の時刻 [s] (demo_NNN.npz の t と同じ原点)
        jpeg         (B,)     全画像の JPEG バイト列を連結したもの
        offset       (M + 1,) i 枚目 = jpeg[offset[i]:offset[i + 1]]
        width, height, quality, truncated (1 = 上限に達して途中で画像の保存を打ち切った)
        fx, fy, cx, cy, distortion   保存した大きさに換算した内部パラメータ (分かっているときだけ)

デモの参照 (demos.json の "demo") は rsarm_sim のフォルダからの相対パス (data/demos/run_X/demo_NNN.npz)。
"""

from __future__ import annotations

import os
from pathlib import Path

import numpy as np

from . import rsarm

VEL_WINDOW = 10     # 関節速度を平均するサンプル数 = 500 Hz の記録 × 方策の 1 周期 (20 ms)。実行ノードも同じ数を平均する


# ---- 書く (収録ノード) ---------------------------------------------------------------------------------------------


def write_demo(path, *, t, joint_pos, joint_vel, joint_cmd, tcp, goal, drive, box, box_valid, joint_names) -> None:
    """記録した 1 エピソード (サンプルごとのリスト) を demo_NNN.npz に書く。"""
    np.savez(path, t=np.array(t),
             joint_pos=np.array(joint_pos), joint_vel=np.array(joint_vel),
             joint_cmd=np.array(joint_cmd),
             tcp=np.array(tcp), goal=np.array(goal),
             drive=np.array(drive), box=np.array(box),
             box_valid=np.array(box_valid, dtype=np.uint8),
             joint_names=np.array(joint_names))


def write_demo_images(path, *, t, jpegs, size, quality, truncated, intrinsics=None) -> None:
    """記録した画像 (JPEG のバイト列のリスト) を demo_NNN_image.npz に書く。size = (width, height)。
    intrinsics: その大きさに換算した {"fx", "fy", "cx", "cy", "dist"} (分からなければ None)。"""
    extra = {}
    if intrinsics:
        extra = dict(fx=intrinsics["fx"], fy=intrinsics["fy"], cx=intrinsics["cx"], cy=intrinsics["cy"],
                     distortion=np.array(intrinsics["dist"]))
    np.savez(path, t=np.array(t),
             jpeg=np.frombuffer(b"".join(jpegs), dtype=np.uint8),
             offset=np.cumsum([0] + [len(b) for b in jpegs]),
             width=size[0], height=size[1], quality=quality,
             truncated=np.uint8(truncated), **extra)


# ---- 読む ----------------------------------------------------------------------------------------------------------


def image_file(path) -> Path:
    """demo_NNN.npz → その画像のファイル demo_NNN_image.npz。"""
    path = Path(path)
    return path.with_name(path.stem + "_image.npz")


def read_demo(path) -> dict:
    """demo_NNN.npz の中身 (キー → 配列)。"""
    with np.load(path) as file:
        return {key: file[key] for key in file.files}


class DemoImages:
    """demo_NNN_image.npz。``t`` 各画像の時刻、``size`` = (width, height)、``bgr(i)`` i 枚目の画像。"""

    def __init__(self, path):
        with np.load(path) as file:
            self.fields = {key: file[key] for key in file.files}
        self.t = self.fields["t"]
        self.size = (int(self.fields["width"]), int(self.fields["height"]))

    def __len__(self) -> int:
        return len(self.t)

    def bgr(self, i: int) -> np.ndarray:
        import cv2

        jpeg, offset = self.fields["jpeg"], self.fields["offset"]
        return cv2.imdecode(jpeg[offset[i]:offset[i + 1]], cv2.IMREAD_COLOR)


def find_demos(paths) -> list:
    """ファイル / run フォルダの並び → demo_NNN.npz の並び (隣の画像のファイルは含めない)。"""
    found = []
    for p in map(Path, paths):
        files = sorted(p.glob("demo_[0-9][0-9][0-9].npz")) if p.is_dir() else [p]
        found += files
    return found


# ---- 置き場所と参照 ------------------------------------------------------------------------------------------------


def host_base() -> Path:
    """デモの参照の基準 (rsarm_sim のフォルダ) の、ホスト側での場所。コンテナの中では使えない
    (このファイルの置き場所から求めているため。コンテナ側は自分の場所を base として渡す)。"""
    return Path(__file__).resolve().parents[4] / "docker_ws" / "docker_isaaclab" / "src" / "rsarm_sim"


def demo_root() -> Path:
    """収録の保存先: 環境変数 RSARM_DEMO_DIR、無ければ rsarm_sim/data/demos。この下に run_YYYYmmdd_HHMMSS/ ができる。"""
    return Path(os.environ.get("RSARM_DEMO_DIR") or host_base() / "data" / "demos")


def resolve(ref, base=None) -> Path:
    """デモ / run フォルダの指定 → パス。そのまま在ればそれ、無ければ base (既定 host_base()) からの相対とみなす。"""
    path = Path(ref)
    return path if path.exists() else (Path(base) if base is not None else host_base()) / ref


def reference(path, base=None) -> str:
    """デモのパス → 参照 (base からの相対パス。base の外にあるデモはパスそのまま)。"""
    try:
        return str(Path(path).resolve().relative_to(Path(base) if base is not None else host_base()))
    except ValueError:
        return str(path)


# ---- 方策の周期のサンプルにする -------------------------------------------------------------------------------------


def load_demo(task, path, horizon: int = 0) -> dict:
    """1 デモを task の周期のサンプルにしたもの (押している区間だけ)。

        obs     (N, obs_dim)       観測 (task.observe)
        action  (N, A)             各ステップでコントローラが持っていた行動 (方策が出すのは次のステップのぶん)
        chunk   (N, horizon, A)    行動のこの先 horizon ステップの動き: chunk[k - 1] = action(t + k) - action(t)
        goal    (N, 3)、box (N, 4)
        tail    (N,) bool          行動が最後に動いた後のステップ (押し終わり)
        t       (N,)               各サンプルの記録内の時刻 [s] (画像のファイルと同じ時計)
        steps                      観測の元にした信号 (task.observe に渡したもの)
        path

    joint_cmd の無いデモ (追加前に記録したもの) は、それを使う観測の項が nan になる。
    """
    raw = read_demo(path)
    if list(raw["joint_names"]) != rsarm.JOINT_NAMES:
        raise ValueError(f"{path}: joint order {list(raw['joint_names'])}")
    t = raw["t"]
    index = np.searchsorted(t, np.arange(t[0], t[-1], 1.0 / task.hz))
    index = index[index < len(t)]

    # 押す前と後の待ち時間を落とす
    signals = [key for key in raw if key not in ("t", "joint_names", "joint_vel")]
    moving = task.columns({key: raw[key][index] for key in {s for s, _ in task.trim_source}}, task.trim_source)
    moved = np.flatnonzero(np.linalg.norm(moving - moving[0], axis=1) > task.move_eps)
    if len(moved) == 0:
        raise ValueError(f"{path}: the tcp goal never moves")
    last = np.flatnonzero(np.linalg.norm(moving - moving[-1], axis=1) > task.move_eps)[-1]
    keep = slice(max(moved[0] - task.lead_steps, 0), min(last + task.tail_steps, len(index)))
    index = index[keep]
    tail = np.arange(len(index)) > last - keep.start

    steps = {key: raw[key][index] for key in signals}
    # 速度: 1 周期ぶんの平均 (500 Hz の生の値はノイズが大きい)。記録全体の累積和の差で求める
    width = raw["joint_vel"].shape[1]
    cumsum = np.cumsum(np.vstack([np.zeros((1, width)), raw["joint_vel"]]), axis=0)
    first = np.maximum(index - (VEL_WINDOW - 1), 0)
    steps["joint_vel"] = (cumsum[index + 1] - cumsum[first]) / (index + 1 - first)[:, None]
    if "joint_cmd" not in steps:
        steps["joint_cmd"] = np.full((len(index), width), np.nan)
    obs = task.observe(steps)

    # デモが終わった後、行動は最後の値のまま
    action = task.actions(steps)
    padded = np.vstack([action, np.repeat(action[-1:], horizon, axis=0)])
    ahead = np.arange(len(action))[:, None] + np.arange(1, horizon + 1)[None, :]
    chunk = padded[ahead] - action[:, None, :]
    return {"obs": obs, "action": action, "chunk": chunk, "goal": steps["goal"], "box": steps["box"], "tail": tail,
            "t": t[index], "steps": steps, "path": str(path)}
