"""Real demos (rsarm_web_input's demo_NNN.npz) -> a LeRobot dataset, to train LeRobot's policies on them.

    cd lerobot_ws
    uv run convert_demos.py data/demos/run_A data/demos/run_B --name both [--image 320x180 [--crop 0.25,0,1,1]]

Writes datasets/<name>/ (a LeRobot v3 dataset) and its card, datasets/<name>/demos.json. What goes into the dataset
and why (all demos for training, pauses kept, images instead of video): README.md, "データの対応" and
"箱の位置の代わりにカメラ画像を使う".
"""

import argparse
import json
import shutil
from pathlib import Path

import numpy as np

from policy import IMAGE_KEY  # also puts lib.il on the path

from lib.il import demo as demo_io
from lib.il import image as image_io
from lib.il import tasks

HERE = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("demos", nargs="+", help="run directories or demo_NNN.npz files")
    parser.add_argument("--task", default="push", choices=tasks.names(), help="the task the demos are read as")
    parser.add_argument("--name", default=None, help="dataset folder under datasets/ (default: the first run's name)")
    parser.add_argument("--val-every", type=int, default=0, help="mark every N-th demo for validation (0: none)")
    parser.add_argument("--image", metavar="WxH", help="the camera image instead of the box's estimated pose")
    parser.add_argument("--crop", metavar="L,T,R,B", help="with --image: the part of the recorded image to use, as "
                        "fractions of its width and height (0.25,0,1,1 drops the left quarter)")
    parser.add_argument("--state", metavar="TERMS", help="the observation terms that go into observation.state, "
                        "comma separated (default: the task's own, e.g. tcp_pos,tcp_goal)")
    parser.add_argument("--overwrite", action="store_true", help="replace an existing datasets/<name>")
    args = parser.parse_args()

    import datasets  # slow imports: after the arguments are checked
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    datasets.disable_progress_bars()  # one bar per episode otherwise

    task = tasks.get(args.task)
    files = demo_io.find_demos([str(demo_io.resolve(p)) for p in args.demos])
    # whether the demos keep the height or move it too (robot_config's tcp_dims when they were recorded) decides the action
    dims = sorted({demo_io.demo_dims(path) for path in files})
    if len(dims) != 1:
        raise SystemExit(f"[convert] the demos mix tcp_dims {dims}: convert the height-fixed and the height-moving "
                         "ones separately")
    action_names = list(task.action_of(dims[0]))
    name = args.name or demo_io.resolve(args.demos[0]).resolve().name.removesuffix(".npz")
    root = HERE / "datasets" / name
    if root.exists():
        if not args.overwrite:
            raise SystemExit(f"[convert] {root} exists (--overwrite to replace it)")
        shutil.rmtree(root)

    def feature(names):
        return {"dtype": "float32", "shape": (len(names),), "names": names}

    size = tuple(int(v) for v in args.image.split("x")) if args.image else None  # (width, height)
    crop = [float(v) for v in args.crop.split(",")] if args.crop else None       # (left, top, right, bottom), 0..1
    if crop and not size:
        raise SystemExit("[convert] --crop needs --image")
    if crop:
        try:
            image_io.crop_box(crop, 1 << 20, 1 << 20)  # the range check; the pixels depend on the recorded size
        except ValueError as e:
            raise SystemExit(f"[convert] --crop: {e}")
    state_terms = args.state.split(",") if args.state else list(task.state_terms)
    if unknown := [t for t in state_terms if t not in task.obs_terms]:
        raise SystemExit(f"[convert] --state: task {task.name} has no term {unknown} (it has {list(task.obs_terms)})")
    env_terms = [] if size else list(task.env_terms)
    features = {"observation.state": feature(task.feature_names(state_terms)), "action": feature(action_names)}
    if size:
        features[IMAGE_KEY] = {"dtype": "image", "shape": (size[1], size[0], 3), "names": ["height", "width", "channels"]}
    else:
        features["observation.environment_state"] = feature(task.feature_names(env_terms))
    dataset = LeRobotDataset.create(
        repo_id=f"local/{name}", root=root, fps=task.hz, robot_type="rsarm_v0", use_videos=False, features=features,
        image_writer_threads=8 if size else 0)

    episodes, skipped, source = [], [], None
    for path in files:
        demo = demo_io.load_demo(task, path)
        obs = demo["obs"].astype(np.float32)
        state = task.select(obs, state_terms)
        env_state = task.select(obs, env_terms) if env_terms else None
        if np.isnan(state).any() or (env_state is not None and np.isnan(env_state).any()):
            skipped.append(str(path))
            continue
        now = demo["action"].astype(np.float32)
        action = np.vstack([now[1:], now[-1:]])  # the action of the next step; it stays where it ends
        if size:
            images, source = image_io.step_images(demo, size, crop)
        for k in range(len(action)):
            frame = {"observation.state": state[k], "action": action[k], "task": task.prompt}
            if size:
                frame[IMAGE_KEY] = images[k]
            else:
                frame["observation.environment_state"] = env_state[k]
            dataset.add_frame(frame)
        dataset.save_episode()
        episodes.append({"demo": demo_io.reference(path), "frames": len(action)})
    dataset.finalize()
    if skipped:
        print(f"[convert] skipped {len(skipped)} demos with nan in the observation")
    if not episodes:
        raise SystemExit("[convert] no usable demos")

    val = [i for i in range(len(episodes)) if args.val_every and i % args.val_every == args.val_every - 1]
    train = [i for i in range(len(episodes)) if i not in val]
    (root / "demos.json").write_text(json.dumps(
        {"episodes": episodes, "train": train, "val": val, "state_terms": state_terms, "env_terms": env_terms,
         # the size the recorder saved the camera image at: a running policy scales its camera image the same way
         # "crop": the part of that image the policy reads (absent: all of it)
         "image": ({"width": size[0], "height": size[1], "source": list(source), **({"crop": crop} if crop else {})}
                   if size else None),
         "task": task.name, "action": action_names}, indent=1))
    frames = sum(e["frames"] for e in episodes)
    print(f"[convert] {root}: {len(episodes)} episodes / {frames} frames at {task.hz} Hz "
          f"({len(train)} to train, {len(val)} to validate), state {state_terms}, action {action_names} "
          f"(tcp_dims {dims[0]})"
          + (f", image {size[0]}x{size[1]}" + (f" of crop {crop}" if crop else "") if size else ""))
    print(f"[convert] train with:\n  ./train_diffusion.bash {name}")


if __name__ == "__main__":
    main()
