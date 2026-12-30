"""A trained LeRobot policy as the rest of the pipeline uses it, and where this workspace finds the shared IL
definitions (src/python/lib/il: the task, the demo files, the wire format).

A policy is read with its card, ``demos.json`` (README.md, "demos.json"), and the dataset's layout is in README.md
("データの対応"). LeRobot's Diffusion Policy only.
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
    ``steps`` steps (N, steps, len(action)); ``steps`` defaults to n_action_steps, at most ``max_steps``. A policy
    trained on images (``image`` is not None) also needs ``images``: those steps' images, (N, n_obs_steps, height,
    width, 3) uint8 RGB (lib.il.image.scale_image). ``prefix`` (N, K + 1, len(action)): the actions of the step
    before the observation and of the next K steps, which the plan has to start with (only a policy trained for it,
    ``self.prefix`` = the longest K; plan_prefix.py).
    """

    def __init__(self, path: str, device: str, inference_steps: int | None = None):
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
        if inference_steps is not None:  # denoising steps at run time, in place of the trained setting (README.md)
            if not 1 <= inference_steps <= self.cfg.num_train_timesteps:
                raise ValueError(f"inference steps: 1..{self.cfg.num_train_timesteps}, not {inference_steps}")
            self.cfg.num_inference_steps = self.policy.diffusion.num_inference_steps = inference_steps
        self.n_action_steps = self.cfg.n_action_steps
        self.max_steps = self.cfg.horizon - self.cfg.n_obs_steps + 1
        self._pre, self._post = make_pre_post_processors(self.cfg, pretrained_path=str(self.dir))
        width = self.cfg.output_features["action"].shape[0]
        if width != len(self.action):
            raise ValueError(f"{self.dir}: the policy puts out {width} values, its card names {self.action}")
        import plan_prefix
        import torch

        self.prefix = plan_prefix.trained_prefix(self.dir)
        # the postprocessor's un-normalization of an action (value = offset + scale * normalized), to normalize a prefix
        zero = torch.zeros((1, 1, width), device=device)
        self._action_offset = self._post(zero)
        self._action_scale = self._post(zero + 1) - self._action_offset

    def demos(self, trained: bool = True) -> list[str]:
        """The demos (references, lib.il.demo.resolve) the policy was trained on, or the dataset's other ones."""
        return [e["demo"] for i, e in enumerate(self.card["episodes"]) if (i in self.trained_on) == trained]

    def info(self) -> dict:
        """What the policy server tells a client on connect (lib.il.protocol)."""
        return {"n_obs_steps": self.cfg.n_obs_steps, "n_action_steps": self.cfg.n_action_steps,
                "max_steps": self.max_steps, "obs_dim": self.task.obs_dim, "name": str(self.dir),
                "demos": self.demos(), "image": self.image,
                "task": self.task.name, "action": list(self.action),
                "state_terms": list(self.state_terms), "env_terms": list(self.env_terms), "prefix": self.prefix}

    def chunk(self, obs, steps: int | None = None, images=None, prefix=None):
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
        if prefix is not None:
            return self._continue(batch, steps or self.n_action_steps, prefix)
        self.cfg.n_action_steps = steps or self.n_action_steps
        try:
            batch = self._pre(batch)
            return self._post(self.policy.predict_action_chunk(batch)).cpu().numpy()
        finally:
            self.cfg.n_action_steps = self.n_action_steps

    def _continue(self, batch: dict, steps: int, prefix):
        """chunk() for a plan that starts with ``prefix`` (the batch as predict_action_chunk prepares it)."""
        import plan_prefix
        import torch
        from lerobot.utils.constants import OBS_IMAGES

        prefix = torch.as_tensor(prefix, dtype=torch.float32, device=self._action_offset.device)
        if not 0 < prefix.shape[1] - 1 <= self.prefix:
            raise ValueError(f"the policy continues a plan of 1..{self.prefix} decided steps, not {prefix.shape[1] - 1}"
                             if self.prefix else "the policy was not trained to continue a plan (plan_prefix.py)")
        with torch.no_grad():
            batch = dict(self._pre(batch))
            if self.cfg.image_features:
                batch[OBS_IMAGES] = torch.stack([batch[key] for key in self.cfg.image_features], dim=-4)
            model = self.policy.diffusion
            sequence = plan_prefix.sample(model, model._prepare_global_conditioning(batch),
                                          (prefix - self._action_offset) / self._action_scale)
            start = self.cfg.n_obs_steps - 1  # the sequence's step of the current observation
            return self._post(sequence[:, start:start + steps]).cpu().numpy()
