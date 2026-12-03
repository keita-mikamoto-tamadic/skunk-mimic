"""robot_config (環境変数 ROBOT_CONFIG の JSON ファイル) を読む。

場所を解決して json.load するだけで、中身は解釈しない (既定値・検証・"nan" の解釈は、ここにもノードにも書かない)。
読み方の決まりは robot_config/README.md「読み方」。標準ライブラリだけで動く (dora の外のツールも使う)。
"""

import json
import os

ENV = "ROBOT_CONFIG"
# src/python/lib/robot_config_file.py → リポジトリルート
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def path() -> str:
    """ROBOT_CONFIG のパス。相対パスは cwd に無ければリポジトリルート基準 (C++ の ResolveConfigPath と同じ)。
    未指定なら RuntimeError (既定のファイルは持たない)。"""
    value = os.environ.get(ENV)
    if not value:
        raise RuntimeError(f"環境変数 {ENV} が未指定です (dataflow の yaml で、このノードの env に指定する。"
                           "例: robot_config/rsarm_v0.json)")
    if os.path.isabs(value) or os.path.exists(value):
        return value
    return os.path.join(REPO_ROOT, value)


def load() -> dict:
    """ROBOT_CONFIG のファイルを読んで dict で返す (json.load の結果そのまま)。"""
    with open(path(), encoding="utf-8") as f:
        return json.load(f)
