"""Real push demos (rsarm_web_input's demo_NNN.npz) -> a LeRobot dataset, to train LeRobot's policies on them.

    cd lerobot_ws
    uv run convert_demos.py data/demos/run_20261123_181150
    uv run convert_demos.py data/demos/run_A data/demos/run_B --name both

Arguments: run directories or demo files, as il_train.py takes them (relative to rsarm_sim or to here). The demos
go through the same data.load_demo as the MLP policy's (50 Hz, trimmed to the push), one episode each; il_push.py
has the layout. All the demos are for training: their box starts are spread over the table on purpose, and the
test of a policy is how close to the goal it pushes a box put anywhere (il_play.py). ``--val-every N`` marks every
N-th demo for validation instead (the demos il_train.py holds out), for eval_offline.py.

Writes datasets/<name>/ (a LeRobot v3 dataset, nothing leaves this machine) and datasets/<name>/demos.json: the
demo behind every episode and the train / validation episodes. Prints the lerobot-train command.

Unlike il_train.py the steps where the operator pauses mid-push are kept: the frames of an episode are one
timeline, and a chunk across a cut-out pause would be a motion nobody demonstrated.
"""

import argparse
import json
import shutil
from pathlib import Path

import numpy as np

import il_push

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("demos", nargs="+", help="run directories or demo_NNN.npz files")
    parser.add_argument("--name", default=None, help="dataset folder under datasets/ (default: the first run's name)")
    parser.add_argument("--val-every", type=int, default=0, help="mark every N-th demo for validation (0: none)")
    parser.add_argument("--overwrite", action="store_true", help="replace an existing datasets/<name>")
    args = parser.parse_args()

    import datasets  # slow imports: after the arguments are checked
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    datasets.disable_progress_bars()  # one bar per episode otherwise

    data = il_push.module("data")
    files = data.find_demos([str(il_push.demo_path(p)) for p in args.demos])
    name = args.name or il_push.demo_path(args.demos[0]).resolve().name.removesuffix(".npz")
    root = HERE / "datasets" / name
    if root.exists():
        if not args.overwrite:
            raise SystemExit(f"[convert] {root} exists (--overwrite to replace it)")
        shutil.rmtree(root)

    def feature(names):
        return {"dtype": "float32", "shape": (len(names),), "names": names}

    dataset = LeRobotDataset.create(
        repo_id=f"local/{name}", root=root, fps=data.HZ, robot_type="rsarm_v0", use_videos=False,
        features={"observation.state": feature(il_push.feature_names(il_push.STATE_TERMS)),
                  "observation.environment_state": feature(il_push.feature_names(il_push.ENV_TERMS)),
                  "action": feature(["goal_x", "goal_y"])})

    episodes, skipped = [], []
    for path in files:
        demo = data.load_demo(path)
        if np.isnan(demo["obs"]).any():  # recorded before joint_cmd: no arm_target
            skipped.append(str(path))
            continue
        state, env_state = il_push.split_obs(demo["obs"].astype(np.float32))
        goal = demo["goal"][:, :2].astype(np.float32)
        action = np.vstack([goal[1:], goal[-1:]])  # the goal stays where it ends
        for k in range(len(goal)):
            dataset.add_frame({"observation.state": state[k], "observation.environment_state": env_state[k],
                               "action": action[k], "task": il_push.TASK})
        dataset.save_episode()
        try:
            shown = str(Path(path).resolve().relative_to(il_push.RSARM_SIM))
        except ValueError:
            shown = str(path)
        episodes.append({"demo": shown, "frames": len(goal)})
    dataset.finalize()
    if skipped:
        print(f"[convert] skipped {len(skipped)} demos without joint_cmd")
    if not episodes:
        raise SystemExit("[convert] no usable demos")

    val = [i for i in range(len(episodes)) if args.val_every and i % args.val_every == args.val_every - 1]
    train = [i for i in range(len(episodes)) if i not in val]
    (root / "demos.json").write_text(json.dumps({"episodes": episodes, "train": train, "val": val}, indent=1))
    frames = sum(e["frames"] for e in episodes)
    print(f"[convert] {root}: {len(episodes)} episodes / {frames} frames at {data.HZ} Hz "
          f"({len(train)} to train, {len(val)} to validate)")
    print("[convert] train with:\n"
          f"  uv run lerobot-train --dataset.repo_id=local/{name} --dataset.root=datasets/{name} \\\n"
          f"    --dataset.episodes='{json.dumps(train)}' --policy.type=diffusion --policy.push_to_hub=false \\\n"
          f"    --output_dir=outputs/{name}_diffusion")


if __name__ == "__main__":
    main()
