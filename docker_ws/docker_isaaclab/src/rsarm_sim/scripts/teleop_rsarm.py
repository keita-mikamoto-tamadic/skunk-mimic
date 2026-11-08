"""Drive RSARM's tcp over the table with the arrow keys, height held 25 mm above the top.

Reuses the push task's IK action (position-only Newton/PhysX IK): the arrows command x/y
deltas of the tcp goal, a small P loop on the measured tcp height commands z so the tip
stays at ``TABLE_TOP_Z + --height``. The arm's 4th joint (redundancy against a 3D position
target) is resolved by the IK solver's damped least squares — no explicit elbow schedule.

    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/teleop_rsarm.py --viz kit
    # PhysX + Kit (Isaac Sim as-is):
    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/teleop_rsarm.py \
        --task Rsarm-Push-Box-PhysX --viz kit

Keys (sim window focused): I/K = +x/-x, J/L = +y/-y (robot frame) — arrows and WASD are
camera keys in the Newton viewer, so the teleop uses keys neither viewer binds.
The blue box stays in the scene to push around; episodes never reset.
"""

import argparse

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg  # placeholder: 実体の physics は env cfg が持つ


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--task", default="Rsarm-Push-Box",
                        help="Rsarm-Push-Box (Newton IK) or Rsarm-Push-Box-PhysX (PhysX + diff IK)")
    parser.add_argument("--height", type=float, default=0.025, help="tcp height above the table top [m]")
    parser.add_argument("--kz", type=float, default=3.0,
                        help="高さ保持の閉ループ帯域 [1/s]。アーム共振 (~34 rad/s) の 1/10 以下にする "
                             "— 大きくすると停止時に構造共振を叩いてグワングワン振動する")
    parser.add_argument("--elbow-min", type=float, default=-0.01,
                        help="許容する肘の最伸展角 [rad] (0 = 伸び切り。到達半径 r_max の計算に使用)")
    parser.add_argument("--smoke", type=int, default=0,
                        help="N ステップで終了する動作確認モード (0 = 無限)")
    parser.add_argument("--web", type=int, default=8790,
                        help="記録 GUI の HTTP ポート (0 = 無効)。http://<host>:PORT/")
    parser.add_argument("--demo-dir", default=None,
                        help="エピソード npz の保存先 (既定: rsarm_sim/data/demos)")
    add_launcher_args(parser)
    args = parser.parse_args()

    with launch_simulation(PhysicsCfg(), args):
        import gymnasium as gym
        import torch

        import rsarm_sim.tasks  # noqa: F401  (registers the tasks)
        from isaaclab_tasks.utils import parse_env_cfg
        from rsarm_sim.robots import TABLE_TOP_Z
        from rsarm_sim.tasks.push import mdp

        env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=1)
        # teleop: no resets, no reward bookkeeping needed
        env_cfg.episode_length_s = 1.0e6
        env_cfg.terminations = None
        env_cfg.rewards = None
        # IK ゴールの先行幅を絞る: 到達半径から lead+5mm を差し引くため、既定の
        # 30 mm では伸び切り近傍の感度 (~0.035 m/rad) と相まって作業半径を大きく
        # 失う。保持剛性はこの軽量アームなら 10 mm で十分
        env_cfg.actions.arm_action.max_goal_lead = 0.01

        env = gym.make(args.task, cfg=env_cfg).unwrapped
        env.reset()

        # --- keyboard: I/K = ±x, J/L = ±y (矢印/WASD は viewer のカメラが使うので避ける) ----
        pressed: set[str] = set()
        try:
            # Kit ランタイム: carb のキーイベント
            import carb.input
            import omni.appwindow

            keymap = {
                carb.input.KeyboardInput.I: "+x",
                carb.input.KeyboardInput.K: "-x",
                carb.input.KeyboardInput.J: "+y",
                carb.input.KeyboardInput.L: "-y",
            }

            def on_key(event, *_):
                key = keymap.get(event.input)
                if key is None:
                    return True
                if event.type == carb.input.KeyboardEventType.KEY_PRESS:
                    pressed.add(key)
                elif event.type == carb.input.KeyboardEventType.KEY_RELEASE:
                    pressed.discard(key)
                return True

            app_window = omni.appwindow.get_default_app_window()
            kb = app_window.get_keyboard()
            carb.input.acquire_input_interface().subscribe_to_keyboard_events(kb, on_key)
            print("[teleop_rsarm] keys: I/K = ±x, J/L = ±y (Kit ウィンドウにフォーカス)")
        except ImportError:
            # kitless (newton_gl): viewer の imgui を毎 UI フレームでポーリング
            registered = False
            for viz in env.sim.visualizers:
                if not hasattr(viz, "register_ui_callback"):
                    continue

                def ui_poll(imgui):
                    for key, name in ((imgui.Key.i, "+x"), (imgui.Key.k, "-x"),
                                      (imgui.Key.j, "+y"), (imgui.Key.l, "-y")):
                        if imgui.is_key_down(key):
                            pressed.add(name)
                        else:
                            pressed.discard(name)

                viz.register_ui_callback(ui_poll, position="free")
                registered = True
            if registered:
                print("[teleop_rsarm] keys: I/K = ±x, J/L = ±y (viewer ウィンドウにフォーカス)")
            else:
                print("[teleop_rsarm] viewer なし: キー入力は無効 (高さ保持のみ動作)")

        z_ref = TABLE_TOP_Z + args.height
        action = torch.zeros(1, 3, device=env.device)
        robot = env.scene["robot"]
        elbow_idx = robot.joint_names.index("elbow_pitch")

        # 到達半径: 肩3軸 (pitch@A100, roll@A200, yaw@A300) の軸は全て 1 点 P で交わる
        # 球面肩 (実測: P = (A100.x, A300.y, A100.z)) なので、|tcp - P| は厳密に
        # 肘角だけの関数。「肘を elbow_min 以上曲げておく」は余弦定理で
        # |tcp - P| <= sqrt(L1^2 + L2^2 + 2 L1 L2 cos(elbow_min)) と等価。
        import math
        body = {n: robot.data.body_pos_w.torch[0, i].clone()
                for i, n in enumerate(robot.body_names)}
        P = torch.tensor([float(body["A100"][0]), float(body["A300"][1]),
                          float(body["A100"][2])], device=env.device)
        tcp0 = mdp.tcp_pos_w(env)[0]
        L1 = float(torch.linalg.norm(body["A400"] - P))
        L2 = float(torch.linalg.norm(tcp0 - body["A400"]))
        # IK アクションの内部ゴールは測定 tcp の max_goal_lead 分先まで先行する。
        # 伸び切り近傍では d|tcp-P|/d肘 が ~0.035 m/rad しかなく、ゴール先行の
        # 数 cm がそのまま肘の大きな伸びになるため、境界は lead + 5 mm 内側に置く
        term = env.action_manager.get_term("arm_action")
        lead = float(getattr(term.cfg, "max_goal_lead", 0.02))
        r_max = (math.sqrt(L1**2 + L2**2 + 2 * L1 * L2 * math.cos(args.elbow_min))
                 - lead - 0.005)
        print(f"[teleop_rsarm] tcp 高さ目標 z = {z_ref:.3f} m (テーブル上 {args.height * 1e3:.0f} mm)")
        print(f"[teleop_rsarm] 肩中心 P = ({P[0]:+.3f}, {P[1]:+.3f}, {P[2]:+.3f}), "
              f"L1 = {L1:.4f}, L2 = {L2:.4f} → 到達半径 r_max = {r_max:.4f} m "
              f"(肘 {args.elbow_min:+.2f} rad 相当, マージン 5 mm)")

        # --- Web 記録 GUI (学習デモ収集): スタート/ゴール/初期姿勢 + TCP XY プロット ----
        import json
        import threading
        from datetime import datetime
        from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
        from pathlib import Path

        import numpy as np

        demo_dir = Path(args.demo_dir) if args.demo_dir else (
            Path(__file__).resolve().parents[1] / "data" / "demos")
        # 作業面での xy 作業半径 (球クランプと z 固定面の交円) — GUI の白円
        r_xy = math.sqrt(max(r_max**2 - (float(P[2]) - z_ref) ** 2, 0.0))
        plate = mdp.SIMPLE_TABLE[0]  # ("table_plate", center, size)
        web = {"lock": threading.Lock(), "cmds": [], "state": b"{}",
               "recording": False, "episodes": 0}
        rec: dict = {}

        if args.web:
            html = (Path(__file__).parent / "teleop_web.html").read_bytes()

            class Handler(BaseHTTPRequestHandler):
                def log_message(self, *_):
                    pass

                def do_GET(self):
                    body, ctype = ((web["state"], "application/json")
                                   if self.path == "/state" else (html, "text/html"))
                    self.send_response(200)
                    self.send_header("Content-Type", f"{ctype}; charset=utf-8")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)

                def do_POST(self):
                    with web["lock"]:
                        web["cmds"].append(self.path)
                    self.send_response(204)
                    self.end_headers()

            # 前回プロセスの残骸などでポートが塞がっていたら +1 ずつ最大 10 個試す
            server = None
            for port in range(args.web, args.web + 10):
                try:
                    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
                    break
                except OSError:
                    print(f"[teleop_rsarm] port {port} 使用中 (前回の残骸? "
                          f"`pkill -f teleop_rsarm.py`) — 次を試す")
            if server is None:
                raise RuntimeError(f"ports {args.web}..{args.web + 9} が全て使用中")
            threading.Thread(target=server.serve_forever, daemon=True).start()
            print(f"[teleop_rsarm] 記録 GUI: http://localhost:{port}/ "
                  f"(保存先 {demo_dir})")

        def rec_start():
            rec.update(t=[], qpos=[], qvel=[], tcp=[], act=[], box=[])
            web["recording"] = True
            print("[teleop_rsarm] ● 記録開始")

        def rec_save():
            web["recording"] = False
            n = len(rec.get("t", []))
            if n == 0:
                return
            demo_dir.mkdir(parents=True, exist_ok=True)
            path = demo_dir / f"demo_{datetime.now().strftime('%Y%m%d_%H%M%S')}.npz"
            np.savez(path, t=np.array(rec["t"]), joint_pos=np.array(rec["qpos"]),
                     joint_vel=np.array(rec["qvel"]), tcp=np.array(rec["tcp"]),
                     action=np.array(rec["act"]), box=np.array(rec["box"]),
                     joint_names=np.array(robot.joint_names))
            web["episodes"] += 1
            print(f"[teleop_rsarm] ■ 保存: {path.name} ({n} サンプル)")

        steps = 0
        elbow_peak = -10.0
        while env.sim.is_running():
            if args.smoke:
                pressed.clear()
                pressed.add("+x")  # smoke: 外向きに押し続けて肘ゲートを検証
            action[0, 0] = (1.0 if "+x" in pressed else 0.0) - (1.0 if "-x" in pressed else 0.0)
            action[0, 1] = (1.0 if "+y" in pressed else 0.0) - (1.0 if "-y" in pressed else 0.0)
            tcp = mdp.tcp_pos_w(env)[0]
            elbow = float(robot.data.joint_pos.torch[0, elbow_idx])
            elbow_peak = max(elbow_peak, elbow)
            # 球面クランプ (TCP 側・予防的): P からの距離が r_max に近づいたら指令の
            # 外向き成分 (3D、z 保持分も含む) を減衰させ、境界で零にする。境界到達前に
            # 指令が止まるので、IK 内部ゴールが外側に駐車するラチェットも起きない。
            # はみ出した分だけは内向きに引き戻す
            d = tcp - P
            dist = float(torch.linalg.norm(d))
            soft = 0.02  # [m] 境界手前の減衰帯
            if dist > r_max - soft:
                u = d / dist
                outward = float(action[0, 0] * u[0] + action[0, 1] * u[1]
                                + action[0, 2] * u[2])
                if outward > 0.0:
                    allow = max(0.0, (r_max - dist) / soft)
                    action[0] -= outward * (1.0 - allow) * u
                if dist > r_max:
                    action[0] -= min(1.0, (dist - r_max) / 0.01) * u
                action[0].clamp_(-1.0, 1.0)
            # 高さは測定 tcp への P 制御。action→ゴール速度は scale(0.01m)×50Hz = 0.5 m/s なので
            # action = kz·err/0.5 で閉ループ帯域 ≈ kz [1/s] になる (kz=200 相当だった旧式は
            # アーム共振 34 rad/s を超えており、停止時のリミットサイクルの原因だった)
            z = float(tcp[2])
            action[0, 2] = max(-1.0, min(1.0, args.kz * (z_ref - z) / 0.5))

            # --- GUI トリガ処理 ---
            with web["lock"]:
                cmds, web["cmds"] = web["cmds"], []
            for c in cmds:
                if c == "/start" and not web["recording"]:
                    rec_start()
                elif c == "/goal" and web["recording"]:
                    rec_save()
                elif c == "/abort" and web["recording"]:
                    web["recording"] = False
                    n = len(rec.get("t", []))
                    rec.clear()
                    print(f"[teleop_rsarm] ✕ 中断: {n} サンプル破棄")
                elif c == "/home":
                    if web["recording"]:
                        web["recording"] = False
                        print("[teleop_rsarm] 記録を破棄して初期姿勢へ")
                    env.reset()
                    continue
            box_p = env.scene["blue_box"].data.root_pos_w.torch[0]
            # 記録は (状態, これから適用する action) の組 — record-then-apply
            if web["recording"]:
                rec["t"].append(steps / 50.0)
                rec["qpos"].append(robot.data.joint_pos.torch[0].cpu().numpy().copy())
                rec["qvel"].append(robot.data.joint_vel.torch[0].cpu().numpy().copy())
                rec["tcp"].append(tcp.cpu().numpy().copy())
                rec["act"].append(action[0].cpu().numpy().copy())
                rec["box"].append(box_p.cpu().numpy().copy())
            web["state"] = json.dumps({
                "tcp": [float(tcp[0]), float(tcp[1]), float(tcp[2])],
                "box": [float(box_p[0]), float(box_p[1])],
                "P": [float(P[0]), float(P[1])], "r_xy": r_xy,
                "table": [plate[1][0], plate[1][1], plate[2][0], plate[2][1]],
                "recording": web["recording"],
                "n_samples": len(rec.get("t", [])) if web["recording"] else 0,
                "episodes": web["episodes"],
            }).encode()

            env.step(action)
            steps += 1
            if args.smoke and steps >= args.smoke:
                print(f"[teleop_rsarm] smoke: {steps} steps OK, 最終 tcp z = {z:+.4f} m "
                      f"(目標 {z_ref:+.4f}), 肘最大 {elbow_peak:+.3f} rad "
                      f"(ゲート {args.elbow_min:+.2f})")
                break

        env.close()


if __name__ == "__main__":
    main()
