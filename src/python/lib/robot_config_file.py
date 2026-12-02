"""robot_config (環境変数 ROBOT_CONFIG の JSON ファイル) を読む。

設定は起動前に決まる静的なデータなので、各ノードがファイルを自分で読む (dataflow の yaml の env で
ROBOT_CONFIG を受け取る。yaml の中ではアンカーで 1 か所に書いてある)。ここがするのは「場所を解決して
json.load する」ことだけで、中身は解釈しない::

    config = robot_config_file.load()                  # dict (形は robot_config/README.md)
    names = [axis["name"] for axis in config["device"]["motor"]["axes"]]

Python のノードは必要な区画から、ファイルに必ず書いてあるキー (README の「必須」) だけを取る。
省略できるキーの既定値、検証、リミット ("nan") の解釈は C++ のパーサ (src/cpp/lib/robot_config.cpp) の仕事で、
ここにも各ノードにも書かない。「今効いている値」(ゲイン、指令位置、状態) が要るときは設定を解釈せず、
robot_control_manager が出している motor_commands / rcm_status を見る。

標準ライブラリだけで動く (dora の外のツール data_viewer.py / web_monitor.py も使う)。
"""

import json
import os

ENV = "ROBOT_CONFIG"
# src/python/lib/robot_config_file.py → リポジトリルート
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def path() -> str:
    """ROBOT_CONFIG のパス。相対パスは cwd に無ければリポジトリルート基準 (C++ の ResolveConfigPath と同じ)。

    未指定なら RuntimeError (既定のファイルは持たない: 指定し忘れたまま別のロボットの設定で動かさない)。
    """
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
