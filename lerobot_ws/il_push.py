"""The il_push task's own modules (rsarm_sim, in the Isaac Lab container's workspace), importable from this venv.

data.py and policy.py there need numpy / torch only, but their packages' __init__ register Isaac Lab tasks.
``module("data")`` imports rsarm_sim.tasks.il_push.data without running those __init__.

Also the layout the demos take as a LeRobot dataset, shared by convert_demos.py and eval_offline.py:

    observation.state               6  tcp_pos 3, tcp_goal 3 (the robot)
    observation.environment_state   4  box_xy 2, box_yaw4 2 (the box)
    action                          2  the controller's tcp goal x, y at the next step, robot frame [m]

or, converted with ``--image``, the camera in place of the box's estimated pose:

    observation.state               6  as above
    observation.images.cam    H x W x 3  the camera image the recorder saved (demo_NNN_image.npz), scaled down, RGB
    action                          2  as above

No joint terms (joint_pos, joint_vel, arm_target): the arm has four joints for a tcp position, and the simulated
arm's IK settles on other joint angles than the real controller's for the same tcp path (shoulder_yaw 0.1 rad off
on average, outside the demos' range on a third of the steps). A policy that reads them is out of its training
data in the sim: 16 % of the pushes succeeded with them, 45 % without.

Both observations are slices of data.py's observation vector (same terms, same order), so a node that builds that
vector for the MLP policy can feed this one too. The action is absolute where the MLP's chunk is relative to the
goal the controller holds now: a LeRobot dataset has one action per frame and a policy's chunk is a run of them,
which cannot express "relative to the chunk's first step". The goal now is tcp_pos + tcp_goal of the observation,
so the two are one subtraction apart.
"""

import importlib
import sys
import types
from pathlib import Path

RSARM_SIM = Path(__file__).resolve().parents[1] / "docker_ws" / "docker_isaaclab" / "src" / "rsarm_sim"

STATE_TERMS = ["tcp_pos", "tcp_goal"]
# datasets converted before demos.json recorded its terms
LEGACY_STATE_TERMS = ["joint_pos", "joint_vel", "arm_target", "tcp_pos", "tcp_goal"]
ENV_TERMS = ["box_xy", "box_yaw4"]
IMAGE_KEY = "observation.images.cam"
TASK = "push the box to the goal"


def module(name: str):
    for package in ("rsarm_sim", "rsarm_sim.tasks", "rsarm_sim.tasks.il_push"):
        if package not in sys.modules:
            stub = types.ModuleType(package)
            stub.__path__ = [str(RSARM_SIM / package.replace(".", "/"))]
            sys.modules[package] = stub
    return importlib.import_module(f"rsarm_sim.tasks.il_push.{name}")


def demo_path(path: str) -> Path:
    """A demo / run path as given, or relative to rsarm_sim (``data/demos/run_X``, as il_train.py takes them)."""
    return Path(path) if Path(path).exists() else RSARM_SIM / path


def split_obs(obs, state_terms: list[str] = STATE_TERMS, env_terms: list[str] = ENV_TERMS):
    """data.py's observation (..., OBS_DIM) -> (observation.state (..., 6), observation.environment_state (..., 4)).
    ``state_terms`` / ``env_terms``: the terms of a dataset converted with others (its demos.json); with no
    ``env_terms`` (an image dataset) the second is None."""
    import numpy as np

    data = module("data")
    return (np.concatenate([obs[..., data.obs_slice(t)] for t in state_terms], axis=-1),
            np.concatenate([obs[..., data.obs_slice(t)] for t in env_terms], axis=-1) if env_terms else None)


def scale_image(bgr, size: tuple[int, int], source: tuple[int, int] | None = None):
    """A camera image (BGR) -> the dataset's image: (height, width, 3) uint8 RGB of ``size`` = (width, height).
    ``source``: for an image straight from the camera, the size the recorder saved the demos' images at; scaled
    to that first, as the recorder does. The one place the scaling is defined: the converter and rsarm_policy
    both use it."""
    import cv2

    for target in (source, size):
        if target and (bgr.shape[1], bgr.shape[0]) != tuple(target):
            bgr = cv2.resize(bgr, tuple(target), interpolation=cv2.INTER_AREA)
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def demo_images(demo: dict, size: tuple[int, int]):
    """The camera image the recorder had at every step of a demo (data.load_demo): (N, height, width, 3) uint8 RGB.
    The newest image saved up to the step's time; images come at 30 Hz, steps at 50 Hz, so some repeat.
    Also the size the recorder saved them at (width, height)."""
    import cv2
    import numpy as np

    path = Path(demo["path"])
    file = np.load(path.with_name(path.stem + "_image.npz"))
    index = np.clip(np.searchsorted(file["t"], demo["t"], side="right") - 1, 0, len(file["t"]) - 1)
    decoded = {}
    for i in np.unique(index):
        bgr = cv2.imdecode(file["jpeg"][file["offset"][i]:file["offset"][i + 1]], cv2.IMREAD_COLOR)
        decoded[i] = scale_image(bgr, size)
    return np.stack([decoded[i] for i in index]), (int(file["width"]), int(file["height"]))


def feature_names(terms: list[str]) -> list[str]:
    sizes = module("data").OBS_TERMS
    return [f"{t}_{i}" for t in terms for i in range(sizes[t])]


def checkpoint_dir(path: str) -> Path:
    """The policy folder of a lerobot-train output folder (its last checkpoint) or of one checkpoint: the EMA
    weights if it has them."""
    path = Path(path)
    if (path / "checkpoints").is_dir():
        path = path / "checkpoints" / "last"
    for name in ("pretrained_model_ema", "pretrained_model"):
        if (path / name).is_dir():
            return (path / name).resolve()
    return path.resolve()


class Policy:
    """A trained diffusion policy with its normalization, and the demos it was trained on.

    ``chunk(obs)``: data.py's observations (N, n_obs_steps, OBS_DIM), oldest first -> the tcp goals x, y of the next
    ``steps`` steps (N, steps, 2), robot frame [m]. ``steps`` defaults to what the policy executes of a prediction
    (n_action_steps); up to ``max_steps`` of it are there. A policy trained on images (``image`` is not None: its
    width, height and the size the recorder saved the camera image at) also needs ``images``: the images of
    those steps, (N, n_obs_steps, height, width, 3) uint8 RGB (scale_image).
    """

    def __init__(self, path: str, device: str):
        import json

        from lerobot.policies.diffusion.modeling_diffusion import DiffusionPolicy
        from lerobot.policies.factory import make_pre_post_processors

        self.dir = checkpoint_dir(path)
        self.train_cfg = json.loads((self.dir / "train_config.json").read_text())
        self.dataset_root = Path(__file__).resolve().parent / self.train_cfg["dataset"]["root"]
        # a policy kept without its dataset (outputs/champ/) has the dataset's demos.json beside its folder
        kept = self.dir.parent / "demos.json"
        self.split = json.loads((kept if kept.is_file() else self.dataset_root / "demos.json").read_text())
        self.state_terms = self.split.get("state_terms", LEGACY_STATE_TERMS)
        self.env_terms = self.split.get("env_terms", ENV_TERMS)
        self.image = self.split.get("image")
        episodes = self.train_cfg["dataset"]["episodes"]
        self.trained_on = sorted(episodes) if episodes is not None else list(range(len(self.split["episodes"])))
        self.policy = DiffusionPolicy.from_pretrained(self.dir).to(device).eval()
        self.cfg = self.policy.config
        self.n_action_steps = self.cfg.n_action_steps
        self.max_steps = self.cfg.horizon - self.cfg.n_obs_steps + 1
        self._pre, self._post = make_pre_post_processors(self.cfg, pretrained_path=str(self.dir))

    def demos(self, trained: bool = True) -> list[str]:
        """The demos (paths relative to rsarm_sim) the policy was trained on, or the dataset's other ones."""
        return [e["demo"] for i, e in enumerate(self.split["episodes"]) if (i in self.trained_on) == trained]

    def chunk(self, obs, steps: int | None = None, images=None):
        import torch

        state, env_state = split_obs(obs, self.state_terms, self.env_terms)
        batch = {"observation.state": torch.as_tensor(state, dtype=torch.float32)}
        if env_state is not None:
            batch["observation.environment_state"] = torch.as_tensor(env_state, dtype=torch.float32)
        if self.image:
            if images is None:
                raise ValueError("the policy was trained on images: it needs the camera images")
            # (N, T, H, W, 3) uint8 -> (N, T, 3, H, W) in 0..1, as a LeRobot dataset gives them
            batch[IMAGE_KEY] = torch.as_tensor(images).permute(0, 1, 4, 2, 3).float() / 255.0
        self.cfg.n_action_steps = steps or self.n_action_steps
        try:
            batch = self._pre(batch)
            return self._post(self.policy.predict_action_chunk(batch)).cpu().numpy()
        finally:
            self.cfg.n_action_steps = self.n_action_steps
