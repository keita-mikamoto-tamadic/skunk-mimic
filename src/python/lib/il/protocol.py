"""方策サーバー (lerobot_ws/policy_server.py) との通信形式。

方策のライブラリ (LeRobot) は別の Python 環境にしか入らないので、方策はサーバーが動かし、ソケットで配る。
相手は実行ノード (src/python/rsarm_policy) とシム (rsarm_sim の il_play.py)。

どちら向きも: ヘッダの長さ 4 バイト (ビッグエンディアン)、JSON のヘッダ、ヘッダに ``shape`` があれば float32 の本体、
``image_shape`` があれば続けて uint8 の本体。

    サーバー → クライアント (接続時)   {"n_obs_steps", "n_action_steps", "max_steps", "obs_dim", "name", "demos": [...],
                                      "image": null か {"width", "height", "source": [width, height]},
                                      "task", "action": [成分の名前], "state_terms", "env_terms"}
                                     (task 以降は古いサーバーには無い。無ければ push / goal_x, goal_y)
    クライアント → サーバー           {"shape": [N, n_obs_steps, obs_dim]}   直近の観測、古い順 (N 環境ぶん)
                                     任意 "steps": 返してほしいステップ数 (max_steps まで。既定は n_action_steps)
                                     "image" のある方策には "image_shape": [N, n_obs_steps, height, width, 3]
                                     = そのステップの画像、RGB (image.scale_image を通したもの)
    サーバー → クライアント           {"shape": [N, steps, len(action)]}     次のステップからの行動

観測はタスクの観測ベクトルそのまま (方策が読む項はサーバーが抜き出す)。行動は絶対値。サーバーは要求の間に
何も覚えない: どの環境が計画の何歩目にいるか、その前に何を見たかは、クライアントが持つ。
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
    """ヘッダと float32 の本体 (無ければ None)。uint8 の本体はヘッダの "image" に入れて返す。"""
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
    """``host:port``、``port``、``host`` → (host, port)。"""
    host, _, port = text.rpartition(":")
    if not host and not port.isdigit():
        host, port = port, ""
    return host or "127.0.0.1", int(port or DEFAULT_PORT)


def connect(text: str) -> tuple[socket.socket, dict]:
    """方策サーバーに繋ぐ。ソケットと、サーバーが言う方策の情報を返す。"""
    sock = socket.create_connection(address(text))
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    return sock, recv(sock)[0]
