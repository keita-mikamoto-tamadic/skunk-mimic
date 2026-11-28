"""A policy that runs in another process, for policies whose library cannot live in this Python environment
(LeRobot's need other numpy / pandas versions than Isaac Lab's): lerobot_ws/policy_server.py serves one over a
socket, il_play.py runs it through :class:`RemoteRunner`. Needs numpy and torch only; the server imports this file
for the wire format.

Wire format, both ways: 4 bytes (big endian) header length, a JSON header, then the float32 payload if the header
has a ``shape``, then the uint8 payload if it has an ``image_shape``.

    server -> client on connect   {"n_obs_steps", "n_action_steps", "max_steps", "obs_dim", "name", "demos": [...],
                                   "image": null or {"width", "height", "source": [width, height]}}
    client -> server              {"shape": [N, n_obs_steps, obs_dim]}     the last observations of N envs, oldest first
                                  optional "steps": how many steps to return (up to max_steps; default n_action_steps)
                                  for a policy with an "image": "image_shape": [N, n_obs_steps, height, width, 3],
                                  the camera images of those steps, RGB (lerobot_ws/il_push.py scale_image)
    server -> client              {"shape": [N, steps, 2]}                 tcp goal x, y of the next steps, robot frame [m]

The observation is data.py's vector. The goals are absolute (lerobot_ws/il_push.py says why), not the MLP's
displacement from the goal now. The server keeps nothing between requests: which env is where in its chunk and what
it saw before is the runner's business, so envs that reset at different times are no problem.
"""

from __future__ import annotations

import json
import socket
import struct

import numpy as np

DEFAULT_PORT = 8797


def send(sock: socket.socket, header: dict, array: np.ndarray | None = None, image: np.ndarray | None = None) -> None:
    payload = b""
    if array is not None:
        array = np.ascontiguousarray(array, dtype=np.float32)
        header = {**header, "shape": list(array.shape)}
        payload = array.tobytes()
    if image is not None:
        image = np.ascontiguousarray(image, dtype=np.uint8)
        header = {**header, "image_shape": list(image.shape)}
        payload += image.tobytes()
    head = json.dumps(header).encode()
    sock.sendall(struct.pack(">I", len(head)) + head + payload)


def _read(sock: socket.socket, size: int) -> bytes:
    parts = []
    while size > 0:
        part = sock.recv(min(size, 1 << 20))
        if not part:
            raise ConnectionError("the other side closed the connection")
        parts.append(part)
        size -= len(part)
    return b"".join(parts)


def recv(sock: socket.socket) -> tuple[dict, np.ndarray | None]:
    """The header and the float32 payload (None without one). A uint8 payload is put in the header as "image"."""
    header = json.loads(_read(sock, struct.unpack(">I", _read(sock, 4))[0]))
    array = None
    if "shape" in header:
        shape = tuple(header["shape"])
        array = np.frombuffer(_read(sock, int(np.prod(shape)) * 4), dtype=np.float32).reshape(shape)
    if "image_shape" in header:
        shape = tuple(header["image_shape"])
        header["image"] = np.frombuffer(_read(sock, int(np.prod(shape))), dtype=np.uint8).reshape(shape)
    return header, array


def address(text: str) -> tuple[str, int]:
    """``host:port``, ``port`` or ``host`` -> (host, port)."""
    host, _, port = text.rpartition(":")
    if not host and not port.isdigit():
        host, port = port, ""
    return host or "127.0.0.1", int(port or DEFAULT_PORT)


def connect(text: str) -> tuple[socket.socket, dict]:
    """Connect to a policy server; returns the socket and what the server says about its policy."""
    sock = socket.create_connection(address(text))
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return sock, recv(sock)[0]


class RemoteRunner:
    """Closed-loop use of a served policy, with ChunkRunner's interface: ask for a chunk, follow its first
    ``execute`` steps (0: all of them), ask again. Each env has its own place in its chunk and its own observation
    history (after a reset: the first observation repeated, as the policy saw the start of a demo).

    ``step(obs, goal_xy)`` returns the goal for the next step (N, 2) [m]; ``reset(ids)`` starts the envs that were
    reset afresh.
    """

    def __init__(self, sock: socket.socket, info: dict, num_envs: int, device, execute: int = 0):
        import torch

        self._torch = torch
        self.sock, self.info = sock, info
        self.execute = execute or info["n_action_steps"]
        if self.execute > info["n_action_steps"]:
            raise ValueError(f"execute {self.execute} > the policy's {info['n_action_steps']} action steps")
        self._history = torch.zeros(num_envs, info["n_obs_steps"], info["obs_dim"], device=device)
        self._fresh = torch.ones(num_envs, dtype=torch.bool, device=device)
        self._plan = torch.zeros(num_envs, info["n_action_steps"], 2, device=device)
        self._at = torch.zeros(num_envs, dtype=torch.long, device=device)

    def reset(self, ids=None) -> None:
        ids = slice(None) if ids is None else ids
        self._fresh[ids] = True
        self._at[ids] = 0

    def step(self, obs, goal_xy=None):
        torch = self._torch
        self._history = torch.cat([self._history[:, 1:], obs.unsqueeze(1)], dim=1)
        self._history[self._fresh] = obs[self._fresh].unsqueeze(1)
        self._fresh[:] = False
        new = self._at == 0
        if new.any():
            send(self.sock, {}, self._history[new].cpu().numpy())
            self._plan[new] = torch.as_tensor(recv(self.sock)[1].copy(), device=obs.device)
        target = self._plan[torch.arange(len(self._at), device=obs.device), self._at]
        self._at = (self._at + 1) % self.execute
        return target
