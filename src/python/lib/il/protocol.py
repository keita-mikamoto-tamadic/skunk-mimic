"""方策サーバー (lerobot_ws/policy_server.py) との通信形式。

どちら向きも: ヘッダの長さ 4 バイト (ビッグエンディアン)、JSON のヘッダ、float32 の本体 (``shape``)、uint8 の本体
(``image_shape``)。ヘッダの中身と、サーバーが状態を持たない約束は il.md「方策サーバーとの通信形式」。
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
