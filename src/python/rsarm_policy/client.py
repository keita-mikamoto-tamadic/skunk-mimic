"""方策サーバー (lerobot_ws/policy_server.py) への問い合わせを、別スレッドで行う。

推論は方策の 1 周期を超えるので、dora のイベントループを止めないためのもの (rsarm_policy.md「推論の遅れの扱い」)。
通信形式は lib/il/protocol.py。
"""

import queue
import threading
import time

import numpy as np

from lib.il import protocol


class PolicyClient:
    """方策サーバーとのやり取り (別スレッド)。connect() / request() の結果は info / take() / error で見る。"""

    def __init__(self, address: str):
        self.address = address
        self.info = None        # 接続中ならサーバーが言う方策の情報
        self.error = ""         # 直近の失敗 (connect() で消える)
        self.latency = 0.0      # 直近の問い合わせの所要 [s]
        self._sock = None
        self._jobs: queue.Queue = queue.Queue()
        self._lock = threading.Lock()
        self._plan = None
        self._left = 0          # 済んでいない仕事の数
        threading.Thread(target=self._work, daemon=True).start()

    @property
    def busy(self) -> bool:
        """接続・問い合わせ・切断のどれかが済んでいない。"""
        return self._left > 0

    def _submit(self, *job):
        with self._lock:
            self._left += 1
        self._jobs.put(job)

    def connect(self):
        self.error = ""
        self._submit("connect")

    def close(self):
        self._submit("close")

    def request(self, tick: int, history: np.ndarray, steps: int, images: np.ndarray | None = None,
                prefix: np.ndarray | None = None):
        """prefix: 計画の出だしにする行動 (tick − 1 から、K + 1 個。rsarm_policy.md「計画の出だしを固定する」)。"""
        self._submit("plan", tick, history, steps, images, prefix)

    def take(self):
        """届いた計画 (問い合わせた tick, 行動 (steps, 成分の数), 出だしを固定したステップ数)。無ければ None。"""
        with self._lock:
            plan, self._plan = self._plan, None
        return plan

    def _drop(self):
        if self._sock is not None:
            self._sock.close()
        self._sock, self.info = None, None
        with self._lock:
            self._plan = None

    def _work(self):
        while True:
            job = self._jobs.get()
            try:
                if job[0] == "close":
                    self._drop()
                elif job[0] == "connect":
                    self._drop()
                    self._sock, info = protocol.connect(self.address)
                    if "max_steps" not in info:
                        raise ConnectionError("policy_server.py が古い (起動し直す)")
                    # サーバーの最初の推論は遅い (GPU の準備で 0.3 s 前後)。動かす前に 1 回済ませておく
                    shape, image = (1, info["n_obs_steps"]), info.get("image")
                    protocol.send(self._sock, {"steps": 1}, np.zeros(shape + (info["obs_dim"],)),
                                  np.zeros(shape + (image["height"], image["width"], 3)) if image else None)
                    protocol.recv(self._sock)
                    self.info = info
                elif self._sock is not None:
                    _, tick, history, steps, images, prefix = job
                    start = time.monotonic()
                    header = {"steps": steps, **({} if prefix is None else {"prefix": prefix[None].tolist()})}
                    protocol.send(self._sock, header, history[None], None if images is None else images[None])
                    actions = protocol.recv(self._sock)[1][0].copy()
                    self.latency = time.monotonic() - start
                    with self._lock:
                        self._plan = (tick, actions, 0 if prefix is None else len(prefix) - 1)
            except (OSError, ValueError) as e:
                self._drop()
                self.error = f"方策サーバー {self.address}: {e}"
            finally:
                with self._lock:
                    self._left -= 1
