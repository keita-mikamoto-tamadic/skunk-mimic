"""A diffusion policy that continues a plan whose first steps are already decided (README.md, "計画の出だしを固定する").

Training: `PLAN_PREFIX=8 ./train_diffusion.bash ...` runs lerobot-train through this file, which shows the first steps
of each action sequence as they are (no noise) and trains only the rest. Running: `sample()` generates a sequence
that starts with the given steps. The weights stay LeRobot's own DiffusionPolicy.

    python plan_prefix.py <longest prefix> [lerobot-train arguments...]
"""

import json
import sys
from pathlib import Path

import torch
import torch.nn.functional as F  # noqa: N812

MARK = "plan_prefix.json"   # beside the checkpoints: {"max": the longest prefix the policy was trained with}
FREE = 0.25                 # share of training samples with no prefix (the first plan of a run has none)


def given_mask(batch: int, horizon: int, longest: int, device) -> torch.Tensor:
    """(batch, horizon) bool: the steps shown as they are. Step 0 is the action before the observation, so a prefix
    of K plan steps is the steps 0..K."""
    k = torch.randint(1, longest + 1, (batch,), device=device)
    k = torch.where(torch.rand(batch, device=device) < FREE, torch.full_like(k, -1), k)
    return torch.arange(horizon, device=device)[None, :] <= k[:, None]


def compute_loss(model, batch: dict, longest: int) -> torch.Tensor:
    """DiffusionModel.compute_loss with the given steps left clean and out of the loss."""
    from lerobot.utils.constants import ACTION

    cond = model._prepare_global_conditioning(batch)
    trajectory = batch[ACTION]
    eps = torch.randn(trajectory.shape, device=trajectory.device)
    timesteps = torch.randint(0, model.noise_scheduler.config.num_train_timesteps, (trajectory.shape[0],),
                              device=trajectory.device).long()
    given = given_mask(trajectory.shape[0], trajectory.shape[1], longest, trajectory.device)[..., None]
    noisy = torch.where(given, trajectory, model.noise_scheduler.add_noise(trajectory, eps, timesteps))
    pred = model.unet(noisy, timesteps, global_cond=cond)
    target = {"epsilon": eps, "sample": trajectory}[model.config.prediction_type]
    mask = ~given
    if model.config.do_mask_loss_for_padding:
        mask = mask & ~batch["action_is_pad"].unsqueeze(-1)
    loss = F.mse_loss(pred, target, reduction="none")
    return (loss * mask).sum() / (mask.sum() * loss.shape[-1]).clamp_min(1)


@torch.no_grad()
def sample(model, cond: torch.Tensor, prefix: torch.Tensor) -> torch.Tensor:
    """(N, horizon, action) normalized: sequences that start with ``prefix`` (N, K + 1, action), normalized."""
    x = torch.randn((len(cond), model.config.horizon, prefix.shape[-1]), device=cond.device, dtype=cond.dtype)
    prefix = prefix.to(device=cond.device, dtype=cond.dtype)
    model.noise_scheduler.set_timesteps(model.num_inference_steps)
    for t in model.noise_scheduler.timesteps:
        x[:, :prefix.shape[1]] = prefix
        out = model.unet(x, torch.full(x.shape[:1], t, dtype=torch.long, device=x.device), global_cond=cond)
        x = model.noise_scheduler.step(out, t, x).prev_sample
    x[:, :prefix.shape[1]] = prefix
    return x


def trained_prefix(policy_dir: Path) -> int:
    """The longest prefix the policy in ``policy_dir`` (a pretrained_model folder) was trained with; 0: none."""
    for folder in (policy_dir.parent, *policy_dir.parents[2:3]):  # a kept policy (champ/), a lerobot-train output
        if (folder / MARK).is_file():
            return int(json.loads((folder / MARK).read_text())["max"])
    return 0


def main():
    longest = int(sys.argv[1])
    sys.argv = ["lerobot-train", *sys.argv[2:]]
    from lerobot.policies.diffusion.modeling_diffusion import DiffusionModel
    from lerobot.scripts import lerobot_train

    output = next((Path(a.split("=", 1)[1]) for a in reversed(sys.argv) if a.startswith("--output_dir=")), None)
    if output is None:
        raise SystemExit("[plan_prefix] --output_dir=... is needed: the prefix length is recorded there")

    def loss(self, batch):
        if not (output / MARK).is_file():  # here, not earlier: lerobot-train refuses a folder that exists
            output.mkdir(parents=True, exist_ok=True)
            (output / MARK).write_text(json.dumps({"max": longest}))
        return compute_loss(self, batch, longest)

    DiffusionModel.compute_loss = loss
    lerobot_train.main()


if __name__ == "__main__":
    main()
