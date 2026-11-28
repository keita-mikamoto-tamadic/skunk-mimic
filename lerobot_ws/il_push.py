"""The il_push task's own modules (rsarm_sim, in the Isaac Lab container's workspace), importable from this venv.

data.py and policy.py there need numpy / torch only, but their packages' __init__ register Isaac Lab tasks.
``module("data")`` imports rsarm_sim.tasks.il_push.data without running those __init__.

Also the layout the demos take as a LeRobot dataset, shared by convert_demos.py and eval_offline.py:

    observation.state              18  joint_pos 4, joint_vel 4, arm_target 4, tcp_pos 3, tcp_goal 3 (the robot)
    observation.environment_state   4  box_xy 2, box_yaw4 2 (the box)
    action                          2  the controller's tcp goal x, y at the next step, robot frame [m]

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

STATE_TERMS = ["joint_pos", "joint_vel", "arm_target", "tcp_pos", "tcp_goal"]
ENV_TERMS = ["box_xy", "box_yaw4"]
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


def split_obs(obs):
    """data.py's observation (..., OBS_DIM) -> (observation.state (..., 18), observation.environment_state (..., 4))."""
    import numpy as np

    data = module("data")
    return (np.concatenate([obs[..., data.obs_slice(t)] for t in STATE_TERMS], axis=-1),
            np.concatenate([obs[..., data.obs_slice(t)] for t in ENV_TERMS], axis=-1))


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
    (n_action_steps); up to ``max_steps`` of it are there.
    """

    def __init__(self, path: str, device: str):
        import json

        from lerobot.policies.diffusion.modeling_diffusion import DiffusionPolicy
        from lerobot.policies.factory import make_pre_post_processors

        self.dir = checkpoint_dir(path)
        self.train_cfg = json.loads((self.dir / "train_config.json").read_text())
        self.dataset_root = Path(__file__).resolve().parent / self.train_cfg["dataset"]["root"]
        self.split = json.loads((self.dataset_root / "demos.json").read_text())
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

    def chunk(self, obs, steps: int | None = None):
        import torch

        state, env_state = split_obs(obs)
        self.cfg.n_action_steps = steps or self.n_action_steps
        try:
            batch = self._pre({"observation.state": torch.as_tensor(state, dtype=torch.float32),
                               "observation.environment_state": torch.as_tensor(env_state, dtype=torch.float32)})
            return self._post(self.policy.predict_action_chunk(batch)).cpu().numpy()
        finally:
            self.cfg.n_action_steps = self.n_action_steps
