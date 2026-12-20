"""Task: 1 つのタスクが決めること。タスクを足すときは tasks/<名前>.py でこれを埋めて tasks/__init__.py に登録する。

言葉 (信号・ステップ・観測・行動) と各欄の説明は il.md「言葉」「Task」。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable

import numpy as np


@dataclass(frozen=True)
class Task:
    name: str
    hz: int                                         # 方策の周期 [Hz]

    # 観測
    obs_terms: dict                                 # 項の名前 → 次元。この順に並ぶ
    observe: Callable[[dict], np.ndarray]           # steps → 観測 (N, obs_dim)。float64 のまま返す
    sources: dict                                   # 項 → その項が使う信号。方策が読む項から、要る入力が決まる

    # 行動
    action: tuple                                   # 成分の名前 (高さ一定のデモ = tcp_dims 2 のとき)
    action_source: dict                             # 成分 → (信号, 列): デモのどこがその成分か
    command: dict                                   # policy_command (TcpCommand) の欄 → 成分
    command_default: dict                           # 方策が出さない成分の欄に入れる値

    # デモから使う区間: trim_source が最初に動く lead_steps 前 〜 最後に動いた tail_steps 後。
    # 行動の成分を後から増やしても古いデモの区間が変わらないよう、行動とは別に持つ
    trim_source: tuple                              # ((信号, 列), ...)
    lead_steps: int
    tail_steps: int
    move_eps: float                                 # これだけ離れたら「動いた」[m]

    # LeRobot のデータセットに入れるもの
    state_terms: tuple                              # observation.state にする項
    env_terms: tuple                                # observation.environment_state にする項 (画像を使うときは入れない)
    prompt: str                                     # データセットの task 欄

    # 高さも動かすデモ (tcp_dims 3) のときの行動の成分と、区間の判定に使うもの。空 = そのデモは扱わない
    action_3d: tuple = ()
    trim_source_3d: tuple = ()

    def __post_init__(self):
        unknown = [t for t in (*self.state_terms, *self.env_terms) if t not in self.obs_terms]
        if unknown:
            raise ValueError(f"task {self.name}: obs_terms に無い項 {unknown}")
        if set(self.sources) != set(self.obs_terms):
            raise ValueError(f"task {self.name}: sources の項 {sorted(self.sources)} が obs_terms と違う")
        missing = [a for a in self.action if a not in self.action_source]
        if missing:
            raise ValueError(f"task {self.name}: action_source に無い成分 {missing}")
        self.command_of(self.action)                # 既定の行動で policy_command が作れること
        if self.action_3d:
            missing = [a for a in self.action_3d if a not in self.action_source]
            if missing or not self.trim_source_3d:
                raise ValueError(f"task {self.name}: action_3d の成分 {missing} / trim_source_3d が無い")
            self.command_of(self.action_3d)

    # ---- 観測 ----

    @property
    def obs_dim(self) -> int:
        return sum(self.obs_terms.values())

    def obs_slice(self, term: str) -> slice:
        start = 0
        for name, size in self.obs_terms.items():
            if name == term:
                return slice(start, start + size)
            start += size
        raise KeyError(term)

    def select(self, obs: np.ndarray, terms) -> np.ndarray:
        """観測 (..., obs_dim) から terms の項だけを、その順に並べたもの。"""
        return np.concatenate([obs[..., self.obs_slice(t)] for t in terms], axis=-1)

    def feature_names(self, terms) -> list:
        return [f"{t}_{i}" for t in terms for i in range(self.obs_terms[t])]

    def signals(self, terms) -> set:
        """terms の項を作るのに要る信号。"""
        return {signal for t in terms for signal in self.sources[t]}

    # ---- 行動 ----

    def action_of(self, dims: int) -> tuple:
        """tcp_dims (2 = 高さ一定、3 = 高さも動かす) で記録したデモの、行動の成分。"""
        if dims == 2:
            return self.action
        if dims == 3 and self.action_3d:
            return self.action_3d
        raise ValueError(f"task {self.name}: tcp_dims {dims} のデモは扱えない")

    def trim_of(self, dims: int) -> tuple:
        """同じく、使う区間の判定に使う (信号, 列)。"""
        self.action_of(dims)
        return self.trim_source if dims == 2 else self.trim_source_3d

    def columns(self, steps: dict, sources) -> np.ndarray:
        """steps から (信号, 列) の並びを取り出した (N, len(sources))。"""
        return np.stack([steps[signal][:, column] for signal, column in sources], axis=1)

    def actions(self, steps: dict, names=None) -> np.ndarray:
        """各ステップでコントローラが持っていた行動 (N, len(names))。names 省略でこのタスクの行動。"""
        return self.columns(steps, [self.action_source[name] for name in (names or self.action)])

    def command_of(self, names) -> dict:
        """行動の成分が names の方策について、policy_command の欄 → 行動の何番目か (int)、または固定値 (float)。"""
        names = list(names)
        fields = {}
        for field, component in self.command.items():
            if component in names:
                fields[field] = names.index(component)
            elif field in self.command_default:
                fields[field] = float(self.command_default[field])
            else:
                raise ValueError(f"task {self.name}: 行動 {names} に {component} が無く、{field} の既定値も無い")
        return fields
