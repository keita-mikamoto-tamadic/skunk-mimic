"""Behavior-cloning policy of the il_push task: an MLP from one observation to an action chunk (data.py), and the
runner that turns its chunks into the env's per-step actions. Needs torch only (no Isaac Lab)."""

from __future__ import annotations

import torch
from torch import nn

from .data import HORIZON, OBS_DIM, OBS_TERMS, obs_slice


class ChunkPolicy(nn.Module):
    """obs (B, OBS_DIM) -> chunk (B, horizon, 2) [m]. Normalization is part of the module, so a checkpoint is
    self-contained. ``terms``: the observation terms it reads (the others are ignored). With both tcp_pos and box_xy
    among them the net also gets box_xy minus the tcp's xy: where the box is from the tcp is what the approach
    depends on, and a small net does not learn the subtraction from a few demos."""

    def __init__(self, terms: list[str], horizon: int = HORIZON, hidden: tuple[int, ...] = (256, 256, 256)):
        super().__init__()
        self.terms, self.horizon, self.hidden = list(terms), horizon, tuple(hidden)
        index = torch.cat([torch.arange(OBS_DIM)[obs_slice(t)] for t in OBS_TERMS if t in terms])
        self.register_buffer("index", index)
        self.relative = "tcp_pos" in terms and "box_xy" in terms
        self._tcp_xy, self._box_xy = obs_slice("tcp_pos").start, obs_slice("box_xy").start
        size = len(index) + (2 if self.relative else 0)
        self.register_buffer("obs_mean", torch.zeros(size))
        self.register_buffer("obs_std", torch.ones(size))
        self.register_buffer("act_scale", torch.ones(horizon, 2))
        layers = []
        for h in hidden:
            layers += [nn.Linear(size, h), nn.ReLU()]
            size = h
        self.net = nn.Sequential(*layers, nn.Linear(size, horizon * 2))

    def inputs(self, obs: torch.Tensor) -> torch.Tensor:
        x = obs[:, self.index]
        if self.relative:
            x = torch.cat([x, obs[:, self._box_xy : self._box_xy + 2] - obs[:, self._tcp_xy : self._tcp_xy + 2]], dim=1)
        return x

    def set_normalization(self, obs: torch.Tensor, chunk: torch.Tensor) -> None:
        x = self.inputs(obs)
        self.obs_mean.copy_(x.mean(0))
        # floor: a term that hardly varies in the demos (tcp z) must not be blown up
        self.obs_std.copy_(x.std(0).clamp_min(1e-3))
        self.act_scale.copy_(chunk.abs().mean(0).clamp_min(1e-4))

    def normalized(self, obs: torch.Tensor) -> torch.Tensor:
        return (self.inputs(obs) - self.obs_mean) / self.obs_std

    def forward_normalized(self, x: torch.Tensor) -> torch.Tensor:
        """Normalized obs -> normalized chunk (what the loss is taken on)."""
        return self.net(x).view(-1, self.horizon, 2)

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.forward_normalized(self.normalized(obs)) * self.act_scale

    def checkpoint(self, **extra) -> dict:
        return {"terms": self.terms, "horizon": self.horizon, "hidden": self.hidden, "state": self.state_dict(), **extra}

    @classmethod
    def load(cls, path: str, device: str = "cpu") -> tuple[ChunkPolicy, dict]:
        ckpt = torch.load(path, map_location=device, weights_only=False)
        policy = cls(ckpt["terms"], ckpt["horizon"], ckpt["hidden"])
        policy.load_state_dict(ckpt["state"])
        return policy.to(device).eval(), ckpt


class ChunkRunner:
    """Closed-loop use of a :class:`ChunkPolicy`: every step it predicts a new chunk and the goal for the next step
    is the weighted mean of all the predictions made for it so far (temporal ensembling; a new prediction counts 1,
    older ones ``decay`` times less per step of age). Smooths the step-to-step jitter of single predictions.

    With ``execute`` > 0 instead: predict a chunk, follow its first ``execute`` steps as they are, then predict
    again. The mean of predictions made from slightly different states tends to cancel to "stay"; a chunk followed
    as predicted keeps moving.

    ``step(obs, goal_xy)`` returns the goal for the next step (N, 2) [m]; ``reset(ids)`` forgets the predictions of
    the envs that were reset.
    """

    def __init__(self, policy: ChunkPolicy, num_envs: int, decay: float = 0.5, execute: int = 0):
        if execute > policy.horizon:
            raise ValueError(f"execute {execute} > chunk length {policy.horizon}")
        self.policy, self.decay, self.execute = policy, decay, execute
        device = policy.obs_mean.device
        self._sum = torch.zeros(num_envs, policy.horizon, 2, device=device)
        self._weight = torch.zeros(num_envs, policy.horizon, device=device)
        self._at = torch.zeros(num_envs, dtype=torch.long, device=device)  # execute: next step of the plan (_sum)

    def reset(self, ids: torch.Tensor | None = None) -> None:
        ids = slice(None) if ids is None else ids
        self._sum[ids] = 0.0
        self._weight[ids] = 0.0
        self._at[ids] = 0

    @torch.no_grad()
    def step(self, obs: torch.Tensor, goal_xy: torch.Tensor) -> torch.Tensor:
        if self.execute > 0:
            new = self._at == 0
            if new.any():
                self._sum[new] = goal_xy[new].unsqueeze(1) + self.policy(obs[new])
            target = self._sum[torch.arange(len(self._at), device=self._at.device), self._at]
            self._at = (self._at + 1) % self.execute
            return target
        predicted = goal_xy.unsqueeze(1) + self.policy(obs)  # absolute goals of steps t+1 .. t+horizon
        self._sum = self._sum * self.decay + predicted
        self._weight = self._weight * self.decay + 1.0
        target = self._sum[:, 0] / self._weight[:, 0:1]
        # one step later the plans are one step closer
        self._sum = torch.cat([self._sum[:, 1:], torch.zeros_like(self._sum[:, :1])], dim=1)
        self._weight = torch.cat([self._weight[:, 1:], torch.zeros_like(self._weight[:, :1])], dim=1)
        return target
