"""Closed-loop use of a policy that runs in another process, for il_play.py: LeRobot's libraries need other numpy /
pandas versions than Isaac Lab's, so lerobot_ws/policy_server.py serves the policy over a socket (the wire format
is lib.il.protocol). Needs numpy and torch only."""

from __future__ import annotations

import socket

from . import shared  # noqa: F401  (lib.il on the path)
from lib.il import protocol


class RemoteRunner:
    """Ask the server for a chunk, follow its first ``execute`` steps (0: as many as the policy was trained to
    execute), ask again. Each env has its own place in its chunk and its own observation history (after a reset:
    the first observation repeated, as the policy saw the start of a demo).

    ``step(obs)`` returns the policy's action for the next step (N, len(info["action"])); ``reset(ids)`` starts the
    envs that were reset afresh. No latency: the sim waits for the answer, where the real robot's node
    (src/python/rsarm_policy) drops the steps that went by meanwhile.
    """

    def __init__(self, sock: socket.socket, info: dict, num_envs: int, device, execute: int = 0):
        import torch

        self._torch = torch
        self.sock, self.info = sock, info
        self.execute = execute or info["n_action_steps"]
        if self.execute > info["n_action_steps"]:
            raise ValueError(f"execute {self.execute} > the policy's {info['n_action_steps']} action steps")
        width = len(info.get("action", ["goal_x", "goal_y"]))  # servers before they named the action: x, y
        self._history = torch.zeros(num_envs, info["n_obs_steps"], info["obs_dim"], device=device)
        self._fresh = torch.ones(num_envs, dtype=torch.bool, device=device)
        self._plan = torch.zeros(num_envs, info["n_action_steps"], width, device=device)
        self._at = torch.zeros(num_envs, dtype=torch.long, device=device)

    def reset(self, ids=None) -> None:
        ids = slice(None) if ids is None else ids
        self._fresh[ids] = True
        self._at[ids] = 0

    def step(self, obs):
        torch = self._torch
        self._history = torch.cat([self._history[:, 1:], obs.unsqueeze(1)], dim=1)
        self._history[self._fresh] = obs[self._fresh].unsqueeze(1)
        self._fresh[:] = False
        new = self._at == 0
        if new.any():
            protocol.send(self.sock, {}, self._history[new].cpu().numpy())
            self._plan[new] = torch.as_tensor(protocol.recv(self.sock)[1].copy(), device=obs.device)
        action = self._plan[torch.arange(len(self._at), device=obs.device), self._at]
        self._at = (self._at + 1) % self.execute
        return action
