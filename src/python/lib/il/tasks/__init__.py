"""登録済みのタスク。名前は demos.json と方策サーバーの接続時の情報に書かれ、読む側は get(名前) で定義を引く。

タスクを足す: tasks/<名前>.py に Task を作り (push.py が見本)、下の _TASKS に足す。
"""

from __future__ import annotations

from ..task import Task
from . import push

_TASKS = {push.TASK.name: push.TASK}


def names() -> list:
    return sorted(_TASKS)


def get(name: str) -> Task:
    try:
        return _TASKS[name]
    except KeyError:
        raise ValueError(f"知らないタスク {name!r} (登録済み: {names()})") from None
