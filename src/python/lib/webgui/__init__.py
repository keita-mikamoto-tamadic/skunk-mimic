"""Web GUI ノード共通の部品: HTTP サーバの土台 (server.py) と共通デザイン (static/)。

標準ライブラリだけで動く (PC 側で単体起動する tools/gui/web_monitor.py からも使う)。
"""

from .server import Broadcaster, GuiHandler, load_robot_config, repo_path, serve

__all__ = ["Broadcaster", "GuiHandler", "load_robot_config", "repo_path", "serve"]
