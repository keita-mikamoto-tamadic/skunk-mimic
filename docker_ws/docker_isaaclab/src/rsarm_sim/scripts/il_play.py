"""Run a policy cloned from the real demos in the simulated push task, or replay a real demo there.

    # a LeRobot policy (diffusion), served from its own environment by lerobot_ws/policy_server.py:
    # closed loop, success rate over random box starts
    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --remote 127.0.0.1 --starts area
    # watch it
    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --remote 127.0.0.1 --num_envs 4 --viz newton_gl
    # replay a real demo's commands from its box start (how far the sim is from the real robot)
    isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/il_play.py --replay data/demos/run_X/demo_011.npz

The task (observation, action, how an action becomes a tcp goal) is the repo's shared definition, lib.il: the
server says which task its policy is for and what its action's components are. The box starts and the scoring
below are the push task's. ``--save`` writes the tcp / goal / box paths (robot frame) of every env to an npz.
"""

import argparse
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation
from isaaclab.physics import PhysicsCfg  # placeholder: the env cfg holds the physics

RSARM_SIM = Path(__file__).resolve().parents[1]  # what a demo's reference (demos.json) is relative to


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--remote", metavar="HOST[:PORT]",
                        help="run the policy lerobot_ws/policy_server.py serves (tasks/il_push/runner.py)")
    parser.add_argument("--replay", help="a real demo_NNN.npz to replay instead of running a policy")
    parser.add_argument("--task", default="Rsarm-Push-Box-IL")
    parser.add_argument("--num_envs", type=int, default=64)
    parser.add_argument("--episodes", type=int, default=128,
                        help="episodes to count, the same number in every env (0: run until closed)")
    parser.add_argument("--execute", type=int, default=0,
                        help="follow each predicted chunk for this many steps before predicting again "
                             "(0: as many steps as the policy was trained to execute)")
    parser.add_argument("--starts", choices=["demos", "area"], default="demos",
                        help="box starts: within 2 cm of where the policy's demos start, or anywhere in their area")
    parser.add_argument("--save", help="npz to write the paths to")
    parser.add_argument("--seed", type=int, default=0)
    add_launcher_args(parser)
    args = parser.parse_args()
    if bool(args.replay) + bool(args.remote) != 1:
        parser.error("give --remote or --replay")

    with launch_simulation(PhysicsCfg(), args):
        import gymnasium as gym
        import numpy as np
        import torch

        import rsarm_sim.tasks  # noqa: F401  (registers the tasks)
        from isaaclab_tasks.utils import parse_env_cfg
        from rsarm_sim.robots import BLUE_BOX_SIZE, TABLE_TOP_Z
        from rsarm_sim.tasks.il_push import mdp as il  # also puts lib.il on the path
        from rsarm_sim.tasks.il_push.runner import RemoteRunner

        from lib.il import demo as demo_io
        from lib.il import protocol
        from lib.il.tasks import push

        task = push.TASK  # the env is the push task's; a server with another task's policy is refused below
        action_names = list(task.action)
        env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=1 if args.replay else args.num_envs)
        env_cfg.seed = args.seed
        server, demo_files = None, []
        if args.remote:
            server = protocol.connect(args.remote)  # (socket, what the server says about its policy)
            info = server[1]
            if info.get("task", task.name) != task.name:
                raise SystemExit(f"[il_play] the server's policy is for the task {info['task']}, this is {task.name}")
            action_names = info.get("action", action_names)
            demo_files = info["demos"]
        if demo_files and args.starts == "demos":
            starts = [tuple(float(v) for v in demo_io.load_demo(task, demo_io.resolve(p, RSARM_SIM))["box"][0, :2])
                      for p in demo_files]
            env_cfg.events.reset_box.params = {"starts": starts}
            print(f"[il_play] box starts: within 2 cm of the {len(starts)} demos' starts")
        if args.replay:
            env_cfg.terminations = None  # the demo runs to its end
            env_cfg.episode_length_s = 1.0e6
        env = gym.make(args.task, cfg=env_cfg).unwrapped
        obs, _ = env.reset()
        n, device = env.num_envs, env.device
        if obs["policy"].shape[1] != task.obs_dim:
            raise SystemExit(f"[il_play] {args.task} gives {obs['policy'].shape[1]} observations, the task {task.obs_dim}")
        scale = float(env.action_manager.get_term("arm_action").cfg.objectives[0].scale)
        tcp_s, goal_s, box_s = task.obs_slice("tcp_pos"), task.obs_slice("tcp_goal"), task.obs_slice("box_xy")
        paths = []

        def goal_of(o):
            """The tcp goal the action holds, robot frame (the measured tcp until the first step sets one)."""
            return o[:, tcp_s] + o[:, goal_s]

        def action_to(o, act, names):
            """A policy's action (n, len(names)) -> the env's action: where the tcp goal goes, relative to the goal
            it holds, in the action's scale. The task says which component is which coordinate; a coordinate the
            policy does not put out (z) stays at the task's default (the demos' working height)."""
            fields = task.command_of(names)
            target = torch.stack([act[:, f] if isinstance(f, int) else torch.full((n,), f, device=device)
                                  for f in (fields["x"], fields["y"], fields["z"])], dim=1)
            return ((target - goal_of(o)) / scale).clamp(-1.0, 1.0)

        def log(o):
            if args.save:
                paths.append(torch.cat([o[:, tcp_s][:, :2], goal_of(o)[:, :2], o[:, box_s]], dim=1).cpu().numpy())

        if args.replay:
            demo = demo_io.load_demo(task, args.replay)
            start = demo["box"][0]
            pose = torch.zeros(1, 7, device=device)
            pose[0, :2] = torch.tensor(start[:2], device=device)
            pose[0, 2] = TABLE_TOP_Z + BLUE_BOX_SIZE / 2
            pose[0, :3] += env.scene.env_origins[0]
            pose[0, 5], pose[0, 6] = float(np.sin(start[3] / 2)), float(np.cos(start[3] / 2))
            box = env.scene["blue_box"]
            box.write_root_pose_to_sim_index(root_pose=pose, env_ids=torch.tensor([0], device=device))
            box.write_root_velocity_to_sim_index(root_velocity=torch.zeros(1, 6, device=device), env_ids=torch.tensor([0], device=device))
            # the demo's actions (the goals the controller held), as the task's action components
            goal = torch.tensor(demo["action"], dtype=torch.float32, device=device)
            sim_box, sim_tcp = [], []
            obs = obs["policy"]
            # the demo's goals, shifted to where the sim's goal starts (the real arm starts a few mm off its goal)
            coordinate = {component: "xyz".index(field) for field, component in task.command.items()}
            offset = torch.stack([goal_of(obs)[0, coordinate[name]] for name in task.action]) - goal[0]
            for k in range(len(goal) - 1):
                obs = env.step(action_to(obs, (goal[k + 1] + offset).unsqueeze(0), task.action))[0]["policy"]
                log(obs)
                sim_box.append(obs[0, box_s].cpu().numpy())
                sim_tcp.append(obs[0, tcp_s].cpu().numpy())
            sim_box, sim_tcp = np.array(sim_box), np.array(sim_tcp)
            real_box, real_tcp = demo["box"][1:, :2], demo["obs"][1:, tcp_s]
            d_box = np.linalg.norm(sim_box - real_box, axis=1) * 1e3
            d_tcp = np.linalg.norm(sim_tcp[:, :2] - real_tcp[:, :2], axis=1) * 1e3
            moved_real = np.linalg.norm(real_box[-1] - real_box[0]) * 1e3
            moved_sim = np.linalg.norm(sim_box[-1] - sim_box[0]) * 1e3
            print(f"[il_play] replay {args.replay}: {len(goal)} steps ({len(goal) / task.hz:.1f} s)")
            print(f"[il_play]   tcp sim vs real [mm]: mean {d_tcp.mean():.1f}, max {d_tcp.max():.1f}")
            print(f"[il_play]   box moved [mm]: real {moved_real:.0f}, sim {moved_sim:.0f};  "
                  f"box sim vs real [mm]: mean {d_box.mean():.1f}, final {d_box[-1]:.1f}")
            print(f"[il_play]   final box to goal [mm]: real {np.linalg.norm(real_box[-1] - push.GOAL_XY) * 1e3:.0f}, "
                  f"sim {np.linalg.norm(sim_box[-1] - push.GOAL_XY) * 1e3:.0f}")
        else:
            runner = RemoteRunner(*server, n, device, args.execute)
            print(f"[il_play] {args.remote}: {server[1]['name']}, {runner.execute} of "
                  f"{server[1]['n_action_steps']} steps of a chunk followed")
            obs = obs["policy"]
            reasons = {name: 0 for name in env.termination_manager.active_terms}
            finished, final_mm, lengths, moved_mm = 0, [], [], []
            start_box = obs[:, box_s].clone()
            steps = torch.zeros(n, dtype=torch.long, device=device)
            # the same number of episodes from every env: counting whatever finishes first would favor the short
            # ones (an env that succeeds in 10 s finishes four while another runs into the 40 s time-out once)
            quota = -(-args.episodes // n)
            left = torch.full((n,), quota, dtype=torch.long, device=device)
            while env.sim.is_running() and (args.episodes == 0 or (left > 0).any()):
                log(obs)
                action = action_to(obs, runner.step(obs), action_names)
                before = il.box_to_goal(env)  # the envs that end are reset inside step()
                box_before = obs[:, box_s].clone()
                obs, _, terminated, truncated, _ = env.step(action)
                obs = obs["policy"]
                steps += 1
                done = (terminated | truncated).nonzero(as_tuple=False).flatten()
                if len(done):
                    count = done[left[done] > 0] if args.episodes else done
                    left[done] -= 1
                    for name in reasons:
                        reasons[name] += int(env.termination_manager.get_term(name)[count].sum())
                    final_mm += (before[count] * 1e3).tolist()
                    moved_mm += (torch.norm(box_before[count] - start_box[count], dim=1) * 1e3).tolist()
                    lengths += (steps[count] / task.hz).tolist()
                    finished += len(count)
                    runner.reset(done)
                    steps[done] = 0
                    start_box[done] = obs[done][:, box_s]
            if finished:
                final, moved = np.array(final_mm), np.array(moved_mm)
                print(f"[il_play] {finished} episodes: success {reasons.get('success', 0) / finished * 100:.1f}%  "
                      f"ends: {reasons}")
                print(f"[il_play]   final box to goal [mm]: median {np.median(final):.0f}, mean {final.mean():.0f}, "
                      f"within 30 mm {(final < 30).mean() * 100:.0f}%, within 60 mm {(final < 60).mean() * 100:.0f}%")
                print(f"[il_play]   box moved [mm]: median {np.median(moved):.0f}, under 10 mm {(moved < 10).mean() * 100:.0f}% "
                      f"of episodes;  episode length [s]: median {np.median(lengths):.1f}")
        if args.save:
            np.savez(args.save, paths=np.array(paths), goal_xy=np.array(push.GOAL_XY))  # (steps, envs, tcp xy + goal xy + box xy)
            print(f"[il_play] paths: {args.save}")
        env.close()


if __name__ == "__main__":
    main()
