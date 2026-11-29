"""A trained LeRobot policy as the rest of the pipeline uses it, and where this workspace finds the shared IL
definitions (src/python/lib/il: the task, the demo files, the wire format).

A policy comes with a card, ``demos.json``, written by convert_demos.py beside the dataset it was trained on (and
copied beside a policy kept without its dataset, outputs/champ/): the task, what the policy reads (the observation
terms that went into observation.state / observation.environment_state, the camera image's size), what it puts
out (the action's components) and the demos behind the episodes. The policy server hands that to its clients, so
nothing downstream has to know which policy it is talking to.

The LeRobot dataset of a task (lib.il.task.Task has the terms):

    observation.state               task.state_terms of the task's observation
    observation.environment_state   task.env_terms, or, converted with ``--image``:
    observation.images.cam    H x W x 3  the camera image the recorder saved, scaled down, RGB
    action                          the task's action at the next step (absolute)

LeRobot's Diffusion Policy only: the loading below and train_diffusion.bash are not general over policy types.
"""

import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.append(str(HERE.parent / "src" / "python"))  # lib.il. Appended: site-packages keep precedence
from lib.il import tasks  # noqa: E402

IMAGE_KEY = "observation.images.cam"
# cards written before they recorded these (all of them the push task)
LEGACY_TASK = "push"
LEGACY_STATE_TERMS = ["joint_pos", "joint_vel", "arm_target", "tcp_pos", "tcp_goal"]
LEGACY_ACTION = ["goal_x", "goal_y"]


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
    """A trained diffusion policy with its normalization, its task and the demos it was trained on.

    ``chunk(obs)``: the task's observations (N, n_obs_steps, obs_dim), oldest first -> the actions of the next
    ``steps`` steps (N, steps, len(action)). ``steps`` defaults to what the policy executes of a prediction
    (n_action_steps); up to ``max_steps`` of it are there. A policy trained on images (``image`` is not None: its
    width, height and the size the recorder saved the camera image at) also needs ``images``: the images of
    those steps, (N, n_obs_steps, height, width, 3) uint8 RGB (lib.il.image.scale_image).
    """

    def __init__(self, path: str, device: str):
        from lerobot.policies.diffusion.modeling_diffusion import DiffusionPolicy
        from lerobot.policies.factory import make_pre_post_processors

        self.dir = checkpoint_dir(path)
        self.train_cfg = json.loads((self.dir / "train_config.json").read_text())
        self.dataset_root = HERE / self.train_cfg["dataset"]["root"]
        # a policy kept without its dataset (outputs/champ/) has the dataset's demos.json beside its folder
        kept = self.dir.parent / "demos.json"
        self.card = json.loads((kept if kept.is_file() else self.dataset_root / "demos.json").read_text())
        self.task = tasks.get(self.card.get("task", LEGACY_TASK))
        self.state_terms = self.card.get("state_terms", LEGACY_STATE_TERMS)
        self.env_terms = self.card.get("env_terms", list(self.task.env_terms))
        self.action = self.card.get("action", LEGACY_ACTION)
        self.image = self.card.get("image")
        episodes = self.train_cfg["dataset"]["episodes"]
        self.trained_on = sorted(episodes) if episodes is not None else list(range(len(self.card["episodes"])))
        self.policy = DiffusionPolicy.from_pretrained(self.dir).to(device).eval()
        self.cfg = self.policy.config
        self.n_action_steps = self.cfg.n_action_steps
        self.max_steps = self.cfg.horizon - self.cfg.n_obs_steps + 1
        self._pre, self._post = make_pre_post_processors(self.cfg, pretrained_path=str(self.dir))
        width = self.cfg.output_features["action"].shape[0]
        if width != len(self.action):
            raise ValueError(f"{self.dir}: the policy puts out {width} values, its card names {self.action}")

    def demos(self, trained: bool = True) -> list[str]:
        """The demos (references, lib.il.demo.resolve) the policy was trained on, or the dataset's other ones."""
        return [e["demo"] for i, e in enumerate(self.card["episodes"]) if (i in self.trained_on) == trained]

    def info(self) -> dict:
        """What the policy server tells a client on connect (lib.il.protocol)."""
        return {"n_obs_steps": self.cfg.n_obs_steps, "n_action_steps": self.cfg.n_action_steps,
                "max_steps": self.max_steps, "obs_dim": self.task.obs_dim, "name": str(self.dir),
                "demos": self.demos(), "image": self.image,
                "task": self.task.name, "action": list(self.action),
                "state_terms": list(self.state_terms), "env_terms": list(self.env_terms)}

    def chunk(self, obs, steps: int | None = None, images=None):
        import torch

        batch = {"observation.state": torch.as_tensor(self.task.select(obs, self.state_terms), dtype=torch.float32)}
        if self.env_terms:
            batch["observation.environment_state"] = torch.as_tensor(
                self.task.select(obs, self.env_terms), dtype=torch.float32)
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
