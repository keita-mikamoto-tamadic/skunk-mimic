"""rsarm_policy — 学習した方策を RSARM で実行する (dora ノード)。

20 ms の tick ごとにデモと同じ観測を組み立て、方策サーバー (lerobot_ws/policy_server.py) が出した TCP ゴールを
policy_command で rsarm_controller へ送る。動作・止まる条件・環境変数は rsarm_policy.md。
"""

import json
import os
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np
import pyarrow as pa
from dora import Node

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from client import PolicyClient  # 同じフォルダ
from weight_blender import WeightBlender  # 同じフォルダ
from lib.axis_data_format import AXIS_ACT_SIZE, AXIS_REF_SIZE, unpack_axis_act, unpack_axis_ref  # 自動生成
from lib.command_data_format import TcpCommand, pack_tcp_command  # 自動生成
from lib.il import demo as demo_io
from lib.il import image as image_io
from lib import robot_config_file
from lib.il import protocol, rsarm, tasks
from lib.image_msg import decode_image
from lib.sensor_data_format import unpack_box_pose, unpack_tcp_state  # 自動生成
from lib.webgui import GuiHandler, serve

STALE = 0.3          # [s] tcp_state / motor_status がこれだけ途絶えたら止まる
EXTRA_STEPS = 6      # 作り直しの間隔に加えて貰っておくステップ数 (推論の遅れ 120 ms ぶんまで持つ)。混ぜるぶんは別に足す
# サーバーがタスク・行動を言わないとき (それらを言うようになる前の policy_server.py) の値。
# まだ一度も方策に繋いでいない間の待機中の指令 (engaged = 0) の中身にも使う
LEGACY_TASK = "push"
LEGACY_ACTION = ["goal_x", "goal_y"]

state_lock = threading.Lock()
pending: list[str] = []       # ページのボタン → dora スレッドで処理
state_json = b"{}"


class Handler(GuiHandler):
    page = str(Path(__file__).parent / "rsarm_policy.html")
    # 緊急サーボ OFF を出すのは foctive_robot_gui だけ。ページの停止ボタンはそこへ頼む
    page_vars = {"ROBOT_GUI_PORT": os.environ.get("FOCTIVE_ROBOT_GUI_PORT", "8790")}

    def get(self, path):
        if path == "/state":
            self.send_bytes(200, "application/json", state_json)   # dora スレッドが作った JSON
            return True
        return None

    def post(self, path, body):
        if path not in ("/start", "/stop"):
            return None
        with state_lock:
            pending.append(path)
        return {"ok": True}


def main():
    global state_json
    joint_names = [axis["name"] for axis in robot_config_file.load()["device"]["motor"]["axes"]]
    if joint_names != rsarm.JOINT_NAMES:
        sys.exit(f"[rsarm_policy] 軸の並び {joint_names} がデモ ({rsarm.JOINT_NAMES}) と違う")
    n_axes = len(joint_names)
    execute_env = int(os.environ.get("RSARM_POLICY_EXECUTE", "0"))
    blend_env = max(0, int(os.environ.get("RSARM_POLICY_BLEND", "0")))
    prefix_env = max(0, int(os.environ.get("RSARM_POLICY_PREFIX", "0")))
    z_env = os.environ.get("RSARM_POLICY_Z")
    box_timeout = float(os.environ.get("RSARM_POLICY_BOX_TIMEOUT", "2.0"))
    client = PolicyClient(os.environ.get("RSARM_POLICY_SERVER", f"127.0.0.1:{protocol.DEFAULT_PORT}"))

    port = serve(Handler, int(os.environ.get("RSARM_POLICY_PORT", "8798")), "rsarm_policy")
    node = Node("rsarm_policy")
    print(f"[rsarm_policy] 操作ページ: http://localhost:{port}/ (方策サーバー {client.address})")

    def command_fields(task, action):
        """policy_command の欄 → 行動の何番目か (int)、または固定値 (float)。z が固定値なら RSARM_POLICY_Z で上書きできる。"""
        fields = task.command_of(action)
        if z_env is not None and isinstance(fields["z"], float):
            fields["z"] = float(z_env)
        return fields

    # 実行中の方策のタスクと、その行動 → policy_command の対応 (繋ぐたびにサーバーの言う内容で入れ替える)
    task = tasks.get(LEGACY_TASK)
    fields = command_fields(task, LEGACY_ACTION)

    # 最新の入力 (受信時刻は time.monotonic)
    joint_pos = np.zeros(n_axes)
    joint_vels: deque = deque(maxlen=demo_io.VEL_WINDOW)   # 1 周期ぶん (500 Hz × 20 ms) の平均を観測にする (デモの変換と同じ数)
    joint_cmd = np.full(n_axes, np.nan)
    status_rx = tcp_rx = box_rx = cmd_rx = -1e9
    goal = np.zeros(3)
    tcp_dims = None                           # コントローラの設定: 高さ一定 (2) か、高さも動かす (3) か (tcp_state)
    box = None                                # 最後に検出できた箱 (x, y, z, yaw)
    frame, frame_rx, frame_new = None, -1e9, False   # 最新のカメラ画像 (BGR、カメラの大きさ)
    image = images = None                     # 方策用に縮小した最新の画像と、その直近 n_obs_steps 枚
    camera = None                             # 実行中の方策が画像を使うなら、その大きさ (サーバーの info["image"])
    needs: set = set()                        # 実行中の方策が読む項に要る信号 (lib.il の Task.signals)

    phase, message = "停止中", ""
    history = None
    plan = WeightBlender()                    # いまの計画 (作り直しのつなぎ目を混ぜる)
    tick = request_tick = execute = steps = 0
    prefix = 0                                # 新しい計画の出だしを、いまの計画の残りに固定するステップ数 (0 = しない)
    late = 0                                  # 計画の先頭を捨てたステップ数の最大 (表示用)

    def stop(why: str = ""):
        nonlocal phase, message, camera
        if phase != "停止中":
            client.close()
            camera = None
            print(f"[rsarm_policy] 停止{': ' + why if why else ''} ({tick} ステップ, 遅れ最大 {late} ステップ)")
        phase, message = "停止中", why

    def not_ready(now: float, policy_known: bool = True) -> str:
        """動かせない理由 (動かせるなら空)。policy_known=False: サーバーに繋ぐ前で、方策が何を読むか
        まだ分からないので、どの方策にも要るものだけを見る。"""
        if now - status_rx > STALE:
            return "motor_status が来ていない"
        if now - tcp_rx > STALE:
            return "rsarm_controller が RUN (run mode) でない"
        if not policy_known:
            return ""
        if camera and now - frame_rx > STALE:
            return "カメラ画像が来ていない"
        if "joint_cmd" in needs and now - cmd_rx > STALE:
            return "motor_commands が来ていない (この方策は関節の指令角を読む)"
        if "box" in needs:
            if box is None:
                return "箱がまだ一度も検出できていない"
            if now - box_rx > box_timeout:
                return f"箱を {box_timeout:.0f} 秒見失った"
        return ""

    def send(engaged: int, action=None):
        """action (方策の行動 1 つ) を policy_command にして送る。None: 動かさない (engaged = 0。中身は使われない)。"""
        value = {name: (0.0 if action is None else float(action[source])) if isinstance(source, int) else source
                 for name, source in fields.items()}
        tc = TcpCommand(timestamp=time.monotonic(), x=value["x"], y=value["y"], z=value["z"], engaged=engaged)
        node.send_output("policy_command", pa.array(np.frombuffer(pack_tcp_command(tc), dtype=np.uint8)))

    while True:
        event = node.next()
        if event is None or event["type"] == "STOP":
            break
        if event["type"] != "INPUT":
            continue
        now = time.monotonic()

        if event["id"] == "motor_status":
            buf = event["value"].to_numpy(zero_copy_only=False).tobytes()
            vel = np.zeros(n_axes)
            for i in range(min(n_axes, len(buf) // AXIS_ACT_SIZE)):
                act = unpack_axis_act(buf, i * AXIS_ACT_SIZE)
                joint_pos[i], vel[i] = act.position, act.velocity
            joint_vels.append(vel)
            status_rx = now

        elif event["id"] == "motor_commands":
            buf = event["value"].to_numpy(zero_copy_only=False).tobytes()
            for i in range(min(n_axes, len(buf) // AXIS_REF_SIZE)):
                joint_cmd[i] = unpack_axis_ref(buf, i * AXIS_REF_SIZE).ref_val
            cmd_rx = now

        elif event["id"] == "tcp_state":
            ts = unpack_tcp_state(event["value"].to_numpy(zero_copy_only=False).tobytes())
            goal[:] = ts.goal_x, ts.goal_y, ts.goal_z
            tcp_dims = ts.tcp_dims
            tcp_rx = now

        elif event["id"] == "box_pose":
            bp = unpack_box_pose(event["value"].to_numpy(zero_copy_only=False).tobytes())
            if bp.valid:
                box = (bp.x, bp.y, bp.z, bp.yaw)
                box_rx = now

        elif event["id"] == "image":
            img, meta = decode_image(event)
            if meta["encoding"] == "bgr8":
                frame, frame_rx, frame_new = img.copy(), now, True   # 受信バッファは次のイベントで無効になる

        elif event["id"] == "tick":
            with state_lock:
                buttons, pending[:] = list(pending), []
            for b in buttons:
                if b == "/stop":
                    stop()
                elif phase == "停止中":
                    message = not_ready(now, policy_known=False)
                    if not message:
                        client.connect()
                        phase = "接続中"

            if phase == "接続中" and not client.busy:
                if client.info is None:
                    stop(client.error)
                else:
                    info = client.info
                    try:
                        task = tasks.get(info.get("task", LEGACY_TASK))
                        fields = command_fields(task, info.get("action", LEGACY_ACTION))
                        if info["obs_dim"] != task.obs_dim:
                            raise ValueError(f"観測が {info['obs_dim']} 次元 (タスク {task.name} は {task.obs_dim} 次元)")
                        # 高さを出す方策は tcp_dims 3、出さない方策は 2 のときだけ動かす (rsarm_policy.md「高さ」)
                        policy_dims = 3 if isinstance(fields["z"], int) else 2
                        if policy_dims != tcp_dims:
                            raise ValueError(f"高さ{'も出す' if policy_dims == 3 else 'を出さない'}方策 (tcp_dims "
                                             f"{policy_dims} のデモで学習)。robot_config の motion_task.tcp_dims は {tcp_dims}")
                    except ValueError as e:
                        stop(f"方策サーバーの方策を動かせない: {e}")
                    else:
                        execute = execute_env or info["n_action_steps"]
                        # 混ぜるぶんも貰う。方策が出せる長さを超えるなら、混ぜるステップ数のほうを縮める
                        blend = max(0, min(blend_env, info["max_steps"] - execute - EXTRA_STEPS))
                        steps = min(execute + EXTRA_STEPS + blend, info["max_steps"])
                        plan = WeightBlender(blend)
                        # 出だしを固定できるのは、そう学習した方策だけ。次の問い合わせに渡す残りが計画にある長さまで
                        prefix = max(0, min(prefix_env, info.get("prefix", 0), steps - execute))
                        camera = info.get("image")
                        if "state_terms" in info:
                            needs = task.signals([*info["state_terms"], *info.get("env_terms", [])])
                        else:       # 読む項を言わないサーバー (古い policy_server.py): 画像の方策でなければ箱を読む
                            needs = set() if camera else {"box"}
                        history = images = None
                        frame_new = True
                        tick = late = 0
                        phase, message = "実行中", info["name"]
                        print(f"[rsarm_policy] 開始: {info['name']} (タスク {task.name}、{execute} ステップごとに作り直す"
                              f"{'、高さも出す' if policy_dims == 3 else ''}"
                              f"{f'、つなぎ目を {blend} ステップ混ぜる' if blend else ''}"
                              f"{f' (RSARM_POLICY_BLEND = {blend_env} は長すぎる)' if blend != blend_env else ''}"
                              f"{f'、計画の出だし {prefix} ステップを固定する' if prefix else ''}"
                              f"{' (この方策は計画の出だしを固定できない)' if prefix_env and not info.get('prefix') else ''}"
                              f"{', カメラ画像を使う' if camera else ''}"
                              + (f" (切り抜き {camera['crop']})" if camera and camera.get("crop") else "") + ")")

            if phase == "実行中":
                why = not_ready(now) or client.error
                if why:
                    stop(why)

            if phase != "実行中":
                send(0)
            else:
                # デモと同じ観測 (lib.il の task.observe): 実測の関節角・その FK の TCP・コントローラのゴール・箱。
                # 箱を一度も見ていなければ 0 (画像の方策は箱の項を読まない)
                obs = task.observe({
                    "joint_pos": joint_pos[None], "joint_vel": np.mean(joint_vels, axis=0)[None],
                    "joint_cmd": joint_cmd[None], "goal": goal[None],
                    "box": np.array([box or (0.0, 0.0, 0.0, 0.0)])})[0].astype(np.float32)
                # 方策に渡すのは直近 n_obs_steps 回の観測。最初はデモの始まりと同じく同じ観測を並べる
                history = (np.repeat(obs[None], client.info["n_obs_steps"], axis=0) if history is None
                           else np.concatenate([history[1:], obs[None]]))
                if camera:
                    # デモの記録と同じ縮小: カメラ → 記録の大きさ → (切り抜き) → データセットの大きさ。画像は 30 Hz なので
                    # 新しいのが来ていない tick は前のを並べる (デモの変換と同じ)
                    if frame_new:
                        image = image_io.scale_image(frame, (camera["width"], camera["height"]), camera["source"],
                                                     camera.get("crop"))
                        frame_new = False
                    images = (np.repeat(image[None], client.info["n_obs_steps"], axis=0) if images is None
                              else np.concatenate([images[1:], image[None]]))
                new = client.take()
                if new is not None:
                    late = max(late, tick - new[0])
                    plan.update(tick, *new)
                if not client.busy and (not plan.started or tick - request_tick >= execute):
                    # 出だしにする行動: 直前の tick に送ったものと、この先 prefix ステップぶん (足りなければ付けない)
                    known = plan.ahead(tick - 1, prefix + 1) if prefix else None
                    client.request(tick, history.copy(), steps, images.copy() if camera else None, known)
                    request_tick = tick
                action = plan.action(tick)
                if not plan.started:              # 最初の計画を待っている
                    send(0)
                elif action is None:
                    stop(f"方策サーバーの応答が遅い ({client.latency * 1e3:.0f} ms)")
                    send(0)
                else:
                    send(1, action)
                tick += 1

            detail = (f"{tick / task.hz:.1f} s, 推論 {client.latency * 1e3:.0f} ms, 遅れ最大 {late} ステップ"
                      if phase == "実行中" else "")
            if box is not None and (phase != "実行中" or "box" in needs) and now - box_rx > 0.2:
                detail += f" 箱を見失っている ({now - box_rx:.1f} s)"
            state_json = json.dumps({"phase": phase, "message": message, "detail": detail}).encode()

    client.close()


if __name__ == "__main__":
    main()
