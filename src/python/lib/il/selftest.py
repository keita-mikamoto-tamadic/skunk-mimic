"""lib.il の自己テスト。データも dora も要らない (合成したデモを使う)。

    cd src/python && .venv/bin/python -m lib.il.selftest

確かめる項目は il.md「自己テスト」。
"""

from __future__ import annotations

import json
import socket
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from . import demo as demo_io
from . import image as image_io
from . import protocol, rsarm, tasks

RATE = 500      # 合成デモの記録の周期 [Hz]


def synthetic_demo(rng, seconds=6.0, joint_cmd=True, box_from=1.5, lift=False):
    """収録ノードが溜めるのと同じ形 (サンプルごとのリスト) の合成デモ。値は丸めの無い float64。
    TCP ゴールは 1.0 s〜4.0 s の間だけ動く。箱は box_from 秒までは未検出 (nan)。
    lift: ゴールの高さが 0.5 s〜1.0 s に上がり、4.0 s〜4.5 s に下がる (高さも動かすデモ)。"""
    n = int(seconds * RATE)
    t = np.arange(n) / RATE + rng.uniform(0, 1e-4, n)
    joint_pos = rsarm.DEFAULT_JOINT_POS + 0.3 * np.sin(np.outer(t, [0.7, 1.1, 1.3, 0.9]) + rng.uniform(0, 1, 4))
    joint_vel = rng.normal(0, 0.5, (n, 4))
    ramp = np.clip((t - 1.0) / 3.0, 0.0, 1.0)
    goal = np.stack([0.20 + 0.08 * ramp, -0.05 - 0.10 * ramp**2, np.full(n, -0.265)], axis=1)
    if lift:
        goal[:, 2] += 0.06 * (np.clip((t - 0.5) / 0.5, 0.0, 1.0) - np.clip((t - 4.0) / 0.5, 0.0, 1.0))
    box = np.stack([0.15 + 0.1 * ramp, -0.02 - 0.1 * ramp, np.full(n, -0.2633), 0.3 * np.sin(t)], axis=1)
    box[t < box_from] = np.nan
    lists = dict(t=t.tolist(), joint_pos=joint_pos.tolist(), joint_vel=joint_vel.tolist(),
                 joint_cmd=(joint_pos + 0.002).tolist(), tcp=goal.tolist(), goal=goal.tolist(),
                 drive=np.zeros((n, 3)).tolist(), box=box.tolist(), box_valid=(t >= box_from).astype(int).tolist())
    if not joint_cmd:
        lists["joint_cmd"] = np.full((n, 4), np.nan).tolist()
    return lists


def check_task(task):
    assert task.obs_dim == sum(task.obs_terms.values())
    at = 0
    for term, size in task.obs_terms.items():
        assert task.obs_slice(term) == slice(at, at + size), term
        at += size
    fields = task.command_of(task.action)
    assert set(fields) == set(task.command), fields
    print(f"  task {task.name}: 観測 {task.obs_dim} 次元 {list(task.obs_terms)}、行動 {list(task.action)}、"
          f"policy_command {fields}")


def check_push_reference():
    """push の観測の定義 (項の順序・既定姿勢・TCP の鎖・箱の向きの表し方) が変わっていないこと。
    基準値は、学習済みの方策 (champ ほか) が学習したときの定義で計算したもの。ここが落ちるなら、定義を元に戻すか、
    意図した変更なら方策を学習し直して基準値を更新する。"""
    task = tasks.get("push")
    step = {"joint_pos": np.array([[0.10, -0.20, 0.30, -1.00]]), "joint_vel": np.array([[0.5, -0.4, 0.3, -0.2]]),
            "joint_cmd": np.array([[0.11, -0.19, 0.31, -0.99]]), "goal": np.array([[0.21, -0.06, -0.265]]),
            "box": np.array([[0.20, -0.10, -0.2633, 0.40]])}
    expected = [-0.615, -0.067, 0.479, 0.637, 0.5, -0.4, 0.3, -0.2, -0.605, -0.057, 0.489, 0.647,
                0.12884626485938971, -0.05745920531239477, -0.3262937215212987,
                0.08115373514061028, -0.0025407946876052287, 0.061293721521298694,
                0.2, -0.1, -0.029199522301288815, 0.9995736030415051]
    obs = task.observe(step)[0]
    assert list(task.obs_terms) == ["joint_pos", "joint_vel", "arm_target", "tcp_pos", "tcp_goal", "box_xy", "box_yaw4"]
    assert np.allclose(obs, expected, rtol=0, atol=1e-12), np.abs(obs - expected).max()
    assert list(task.action) == ["goal_x", "goal_y"] and task.command_of(task.action) == {"x": 0, "y": 1, "z": -0.265}
    assert task.action_of(2) == task.action and task.trim_of(2) == task.trim_source
    assert list(task.action_of(3)) == ["goal_x", "goal_y", "goal_z"]
    assert task.command_of(task.action_of(3)) == {"x": 0, "y": 1, "z": 2}
    assert (task.hz, task.lead_steps, task.tail_steps, task.move_eps) == (50, 10, 25, 0.001)
    print("  push の観測・行動: 基準値と一致")


def check_demo(task, tmp: Path, rng):
    for name, kwargs in (("demo_001", {}), ("demo_002", {"joint_cmd": False}), ("demo_003", {"box_from": 0.0})):
        lists = synthetic_demo(rng, **kwargs)
        path = tmp / f"{name}.npz"
        demo_io.write_demo(path, joint_names=rsarm.JOINT_NAMES, tcp_dims=2, **lists)
        raw = demo_io.read_demo(path)
        assert list(raw) == ["t", "joint_pos", "joint_vel", "joint_cmd", "tcp", "goal", "drive", "box", "box_valid",
                             "joint_names", "tcp_dims"], list(raw)
        assert demo_io.demo_dims(path) == 2
        assert raw["box_valid"].dtype == np.uint8 and raw["joint_pos"].dtype == np.float64
        demo = demo_io.load_demo(task, path, horizon=20)
        n = len(demo["obs"])
        assert demo["dims"] == 2
        # tcp_dims を書く前に記録したデモ (そのキーが無い) は、高さ一定のデモと 1 ビットも違わない
        old = tmp / "old" / f"{name}.npz"
        old.parent.mkdir(exist_ok=True)
        np.savez(old, **{key: value for key, value in raw.items() if key != "tcp_dims"})
        before = demo_io.load_demo(task, old, horizon=20)
        assert demo_io.demo_dims(old) == 2 and before["dims"] == 2
        for key in ("obs", "action", "chunk", "t", "tail"):
            assert before[key].tobytes() == demo[key].tobytes(), (name, key)
        assert demo["obs"].shape == (n, task.obs_dim) and demo["obs"].dtype == np.float64
        assert demo["action"].shape == (n, len(task.action)) and demo["chunk"].shape == (n, 20, len(task.action))
        # 区間: ゴールが動く 1.0 s〜4.0 s の前後に lead / tail ぶん
        assert abs(demo["t"][0] - (1.0 - task.lead_steps / task.hz)) < 0.05, demo["t"][0]
        assert abs(demo["t"][-1] - (4.0 + task.tail_steps / task.hz)) < 0.05, demo["t"][-1]
        assert demo["tail"].sum() > 0 and not demo["tail"][0]
        # chunk: この先の行動との差。最後は動かない
        assert np.array_equal(demo["chunk"][:-1, 0], demo["action"][1:] - demo["action"][:-1])
        assert np.all(demo["chunk"][-1] == 0)

        # 実行ノードの経路: 各ステップの時点までに届いた生のサンプルから 1 ステップずつ観測を作る
        index = np.searchsorted(raw["t"], demo["t"])
        assert np.array_equal(raw["t"][index], demo["t"])
        for k in (0, n // 3, n - 1):
            i = index[k]
            live = {"joint_pos": raw["joint_pos"][i][None],
                    "joint_vel": np.mean(raw["joint_vel"][max(i - demo_io.VEL_WINDOW + 1, 0):i + 1], axis=0)[None],
                    "joint_cmd": raw["joint_cmd"][i][None], "goal": raw["goal"][i][None], "box": raw["box"][i][None]}
            one = task.observe(live)[0]
            vel = task.obs_slice("joint_vel")
            same = np.ones(task.obs_dim, dtype=bool)
            same[vel] = False
            # 速度の平均だけは求め方が違う (累積和の差 と 窓の平均)。ほかは 1 ビットも違わない
            assert one[same].tobytes() == demo["obs"][k][same].tobytes(), (name, k)
            assert np.allclose(one[vel], demo["obs"][k][vel], rtol=0, atol=1e-12), (name, k)
        nan_terms = [term for term in task.obs_terms if np.isnan(demo["obs"][:, task.obs_slice(term)]).any()]
        print(f"  {name}: {n} ステップ、nan のある項 {nan_terms}")
    assert demo_io.find_demos([tmp]) == [tmp / f"demo_00{i}.npz" for i in (1, 2, 3)]


def check_demo_3d(task, tmp: Path, rng):
    """高さも動かすデモ (tcp_dims 3): 行動に goal_z が入り、高さだけが動く区間も使う。"""
    lists = synthetic_demo(rng, lift=True)
    (tmp / "3d").mkdir()
    flat, lifted = tmp / "3d" / "demo_001.npz", tmp / "3d" / "demo_002.npz"
    demo_io.write_demo(flat, joint_names=rsarm.JOINT_NAMES, tcp_dims=2, **lists)
    demo_io.write_demo(lifted, joint_names=rsarm.JOINT_NAMES, tcp_dims=3, **lists)
    assert (demo_io.demo_dims(flat), demo_io.demo_dims(lifted)) == (2, 3)
    d2, d3 = demo_io.load_demo(task, flat, horizon=20), demo_io.load_demo(task, lifted, horizon=20)
    assert d2["action"].shape[1] == 2 and d3["action"].shape[1] == 3 and d3["chunk"].shape[1:] == (20, 3)
    assert np.array_equal(d3["action"], d3["goal"]) and d3["dims"] == 3
    # 区間: 高さ一定として読むと xy が動く 1.0 s〜4.0 s、高さも動かすデモとして読むと 0.5 s〜4.5 s
    assert abs(d2["t"][0] - (1.0 - task.lead_steps / task.hz)) < 0.05, d2["t"][0]
    assert abs(d3["t"][0] - (0.5 - task.lead_steps / task.hz)) < 0.05, d3["t"][0]
    assert abs(d3["t"][-1] - (4.5 + task.tail_steps / task.hz)) < 0.05, d3["t"][-1]
    # 同じ時刻のステップは、観測も xy の行動も同じ
    common = np.isin(d3["t"], d2["t"])
    assert common.sum() == len(d2["t"])
    assert d3["obs"][common].tobytes() == d2["obs"].tobytes()
    assert d3["action"][common][:, :2].tobytes() == d2["action"].tobytes()
    print(f"  高さも動かすデモ: {len(d3['obs'])} ステップ (高さ一定として読むと {len(d2['obs'])} ステップ)")


def check_images(task, tmp: Path, rng):
    try:
        import cv2
    except ImportError:
        print("  画像: cv2 が無いので省略")
        return
    path = tmp / "demo_001.npz"
    demo = demo_io.load_demo(task, path)
    times = np.arange(0.0, 6.0, 1 / 30)
    frames = [np.full((36, 64, 3), 10 + i % 200, dtype=np.uint8) for i in range(len(times))]
    jpegs = [cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes() for f in frames]
    demo_io.write_demo_images(demo_io.image_file(path), t=times.tolist(), jpegs=jpegs, size=(64, 36), quality=85,
                              truncated=False, intrinsics={"fx": 50.0, "fy": 50.0, "cx": 31.5, "cy": 17.5,
                                                           "dist": [0.0] * 5})
    stored = demo_io.DemoImages(demo_io.image_file(path))
    assert len(stored) == len(times) and stored.size == (64, 36) and stored.bgr(3).shape == (36, 64, 3)
    images, source = image_io.step_images(demo, (32, 18))
    assert images.shape == (len(demo["t"]), 18, 32, 3) and images.dtype == np.uint8 and source == (64, 36)
    # 各ステップ = その時刻までの最新の画像
    newest = np.searchsorted(times, demo["t"], side="right") - 1
    assert np.array_equal(images[:, 0, 0, 0], np.array([image_io.scale_image(stored.bgr(i), (32, 18))[0, 0, 0]
                                                        for i in newest]))
    # カメラから直接来た画像は、保存の大きさを経由して縮小する
    camera = rng.integers(0, 255, (72, 128, 3), dtype=np.uint8)
    two_step = image_io.scale_image(cv2.resize(camera, (64, 36), interpolation=cv2.INTER_AREA), (32, 18))
    assert np.array_equal(image_io.scale_image(camera, (32, 18), (64, 36)), two_step)
    # 切り抜き: 保存の大きさの画像から切り抜いてから縮小する。変換の経路と実行の経路で同じ画像になる
    crop = (0.25, 0.0, 1.0, 1.0)
    assert image_io.crop_box(crop, 64, 36) == (16, 0, 64, 36)
    saved = cv2.resize(camera, (64, 36), interpolation=cv2.INTER_AREA)
    by_hand = image_io.scale_image(np.ascontiguousarray(saved[:, 16:]), (24, 18))
    assert np.array_equal(image_io.scale_image(saved, (24, 18), crop=crop), by_hand)          # 変換 (保存した画像から)
    assert np.array_equal(image_io.scale_image(camera, (24, 18), (64, 36), crop), by_hand)    # 実行 (カメラの画像から)
    cropped, _ = image_io.step_images(demo, (24, 18), crop)
    assert cropped.shape == (len(demo["t"]), 18, 24, 3)
    for bad in ((0.5, 0.0, 0.5, 1.0), (-0.1, 0.0, 1.0, 1.0), (0.0, 0.0, 1.0, 1.2)):
        try:
            image_io.crop_box(bad, 64, 36)
        except ValueError:
            continue
        raise AssertionError(f"crop {bad} が通った")
    print(f"  画像: {len(stored)} 枚 → {images.shape}")


def check_protocol(rng):
    a, b = socket.socketpair()
    obs = rng.normal(size=(1, 2, 22))
    image = rng.integers(0, 255, (1, 2, 18, 32, 3), dtype=np.uint8)
    protocol.send(a, {"steps": 14}, obs, image)
    header, array = protocol.recv(b)
    assert header["steps"] == 14 and array.dtype == np.float32 and np.array_equal(array, obs.astype(np.float32))
    assert np.array_equal(header["image"], image)
    protocol.send(b, {"name": "x"})
    assert protocol.recv(a) == ({"name": "x"}, None)
    a.close()
    b.close()
    assert protocol.address("host:1") == ("host", 1) and protocol.address("8800") == ("127.0.0.1", 8800)
    assert protocol.address("host") == ("host", protocol.DEFAULT_PORT)
    print("  通信形式: 往復 OK")


def check_references(tmp: Path):
    base = tmp / "rsarm_sim"
    (base / "data" / "demos" / "run_X").mkdir(parents=True)
    file = base / "data" / "demos" / "run_X" / "demo_001.npz"
    file.write_bytes(b"")
    ref = demo_io.reference(file, base)
    assert ref == "data/demos/run_X/demo_001.npz", ref
    assert demo_io.resolve(ref, base) == file and demo_io.resolve(str(file), base) == file
    assert demo_io.reference(tmp / "elsewhere.npz", base) == str(tmp / "elsewhere.npz")
    print("  デモの参照: OK")


def check_robot_files() -> list:
    """観測の定義に入っている定数と、いまの robot_config / URDF の照合。食い違いの説明を返す。"""
    warnings = []
    for root in (Path(__file__).resolve().parents[4], Path("/workspace")):
        config = root / "robot_config" / "rsarm_v0.json"
        if config.is_file():
            axes = json.loads(config.read_text())["device"]["motor"]["axes"]
            if [a["name"] for a in axes] != rsarm.JOINT_NAMES:
                warnings.append(f"{config}: 軸の並び {[a['name'] for a in axes]} != {rsarm.JOINT_NAMES}")
            pose = [a["initial_position"] for a in axes]
            if not np.array_equal(pose, rsarm.DEFAULT_JOINT_POS):
                warnings.append(f"{config}: initial_position {pose} != 既定姿勢 {rsarm.DEFAULT_JOINT_POS.tolist()}")
            print(f"  {config}: 照合した")
        urdf = root / "robot_file" / "rsarm_v0" / "rsarm.urdf"
        if urdf.is_file():
            joints = {j.get("name"): j for j in ET.parse(urdf).getroot().iter("joint")}
            # URDF の鎖で TCP を求め、tcp_fk と比べる (rpy はすべて 0 の前提。違えば食い違いとして出る)
            q = np.random.default_rng(0).uniform(-1.0, 1.0, (50, 4))
            rot = np.broadcast_to(np.eye(3), (50, 3, 3))
            pos = np.zeros((50, 3))
            for name in (*rsarm.JOINT_NAMES, "tcp_fixed"):
                origin = joints[name].find("origin")
                if any(float(v) for v in origin.get("rpy", "0 0 0").split()):
                    warnings.append(f"{urdf}: {name} の rpy が 0 でない")
                pos = pos + rot @ np.array([float(v) for v in origin.get("xyz").split()])
                if name in rsarm.JOINT_NAMES:
                    axis = [float(v) for v in joints[name].find("axis").get("xyz").split()]
                    rot = rot @ rsarm._rot(int(np.argmax(np.abs(axis))), q[:, rsarm.JOINT_NAMES.index(name)]
                                           * np.sign(axis[int(np.argmax(np.abs(axis)))]))
            error = np.abs(pos - rsarm.tcp_fk(q)).max()
            if error > 1e-9:
                warnings.append(f"{urdf}: tcp_fk と URDF の鎖が {error * 1e3:.3f} mm 違う")
            print(f"  {urdf}: 照合した (tcp_fk との差 {error:.1e} m)")
    return warnings


def main() -> int:
    rng = np.random.default_rng(0)
    print("[lib.il selftest]")
    for name in tasks.names():
        check_task(tasks.get(name))
    check_push_reference()
    task = tasks.get("push")
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        check_demo(task, tmp, rng)
        check_images(task, tmp, rng)
        check_demo_3d(task, tmp, rng)
        check_references(tmp)
    check_protocol(rng)
    warnings = check_robot_files()
    for w in warnings:
        print(f"  警告: {w}")
    print("[lib.il selftest] OK" + (f" (警告 {len(warnings)} 件)" if warnings else ""))
    return 0


if __name__ == "__main__":
    sys.exit(main())
