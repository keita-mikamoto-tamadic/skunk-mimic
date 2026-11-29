"""How well a trained LeRobot policy predicts the held-out demos' goals.

    cd lerobot_ws
    uv run eval_offline.py outputs/run_20261123_181150_dp40
    uv run eval_offline.py outputs/run_20261123_181150_dp40/checkpoints/005000

Arguments: a lerobot-train output folder (its last checkpoint) or one checkpoint; the EMA weights if it has them.

Scored on the demos of the policy's dataset it was not trained on (demos.json; convert_demos.py --val-every), by
the distance between the predicted and the demo's tcp goal [mm], at the next step and 20 steps (0.4 s) ahead.
Printed for all the steps and without the steps where the operator pauses mid-push.

A diffusion policy draws one of the futures it finds plausible, so two numbers: the mean error of a draw, and of
the closest of ``--samples`` draws. The closest draw shows whether the demo's own future is among the ones the
policy considers.
"""

import argparse
import time
from pathlib import Path

import numpy as np
import torch

from policy import Policy  # also puts lib.il on the path

from lib.il import demo as demo_io
from lib.il import image as image_io

HERE = Path(__file__).resolve().parent
AHEAD = 20  # how far ahead the prediction is scored [steps]


def errors_mm(pred: np.ndarray, chunk: np.ndarray) -> np.ndarray:
    """(N, 2): distance between predicted and demo goal at the next step and AHEAD steps ahead [mm]."""
    d = np.linalg.norm(pred - chunk, axis=-1) * 1e3
    return np.stack([d[:, 0], d[:, AHEAD - 1]], axis=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("policy", help="lerobot-train output folder or a checkpoint folder")
    parser.add_argument("--samples", type=int, default=8, help="draws per step")
    parser.add_argument("--every", type=int, default=2, help="score every N-th step of the demos")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    args = parser.parse_args()
    torch.manual_seed(args.seed)

    policy = Policy(args.policy, args.device)
    cfg, ckpt, task = policy.cfg, policy.dir, policy.task
    if policy.action != ["goal_x", "goal_y"]:
        raise SystemExit(f"[eval] the measure is a distance in the plane: it is for policies whose action is "
                         f"goal_x, goal_y, not {policy.action}")
    val = policy.demos(trained=False)
    if not val:
        raise SystemExit(f"[eval] the policy was trained on every demo of {policy.dataset_root.name}: nothing to "
                         "score it on (convert_demos.py --val-every N holds demos out)")
    if policy.max_steps < AHEAD:
        raise SystemExit(f"[eval] the policy predicts {policy.max_steps} steps ahead, the measure needs {AHEAD}")

    obs, chunk, use, history, images = [], [], [], [], []
    for path in val:
        demo = demo_io.load_demo(task, demo_io.resolve(path), horizon=AHEAD)
        keep = slice(0, None, args.every)
        # the observation history a running policy has: the steps before, the first step repeated at the start
        past = np.maximum(np.arange(len(demo["obs"]))[:, None] + np.arange(1 - cfg.n_obs_steps, 1)[None, :], 0)
        history.append(demo["obs"][past][keep])
        if policy.image:
            images.append(image_io.step_images(demo, (policy.image["width"], policy.image["height"]))[0][past[keep]])
        obs.append(demo["obs"][keep])
        chunk.append(demo["chunk"][keep])
        use.append(((np.linalg.norm(demo["chunk"][:, -1], axis=1) > 0.0005) | demo["tail"])[keep])
    obs, chunk, use, history = np.concatenate(obs), np.concatenate(chunk), np.concatenate(use), np.concatenate(history)
    images = np.concatenate(images) if images else None
    goal_now = obs[:, task.obs_slice("tcp_pos")][:, :2] + obs[:, task.obs_slice("tcp_goal")][:, :2]

    def predict(index: np.ndarray) -> np.ndarray:
        """Goals of the next steps relative to the goal now (the demo's chunk), (len(index), AHEAD, 2) [m]."""
        return (policy.chunk(history[index], AHEAD, None if images is None else images[index])
                - goal_now[index, None, :])

    draws = []
    for _ in range(args.samples):
        batch = 2048 if images is None else 128
        draws.append(np.concatenate([predict(i) for i in np.array_split(np.arange(len(obs)), len(obs) // batch + 1)]))
    err = np.stack([errors_mm(d, chunk) for d in draws])  # (samples, N, 2)

    rows = {"no motion": errors_mm(np.zeros_like(chunk), chunk),
            "diffusion, a draw": err.mean(0),
            f"diffusion, closest of {args.samples}": err.min(0)}

    print(f"[eval] {ckpt.relative_to(HERE) if ckpt.is_relative_to(HERE) else ckpt}")
    print(f"[eval] {len(val)} validation demos / {len(obs)} steps ({int(use.sum())} without the pauses); "
          f"{cfg.noise_scheduler_type} {cfg.num_inference_steps or cfg.num_train_timesteps} steps")
    print(f"[eval] goal error [mm], next step / {AHEAD} steps ahead:")
    print(f"[eval]   {'':28s} {'all steps':>18s} {'without pauses':>18s}")
    for name, e in rows.items():
        print(f"[eval]   {name:28s} {e[:, 0].mean():8.2f} / {e[:, 1].mean():6.2f}  "
              f"{e[use, 0].mean():8.2f} / {e[use, 1].mean():6.2f}")

    # one chunk for one robot: what a control loop waits for
    one = np.arange(1)
    predict(one)
    if args.device.startswith("cuda"):
        torch.cuda.synchronize()
    start = time.perf_counter()
    for _ in range(20):
        predict(one)
    if args.device.startswith("cuda"):
        torch.cuda.synchronize()
    print(f"[eval] one chunk on {args.device}: {(time.perf_counter() - start) / 20 * 1e3:.1f} ms")


if __name__ == "__main__":
    main()
