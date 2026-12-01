"""web モータ監視 GUI ―― dataflow 非依存のトピックブリッジ。

設計の肝:
  motor_status は foctive でも mimic でもどんな相手でも同じ
  `device_control_manager/motor_status`。だからこのモニタは特定 dataflow に
  紐づかない。`dora topic echo` (dataflow 非依存のトピック購読) で生バイトを
  受け、AxisAct にデコードして、ブラウザへ JSON を SSE 配信するだけ。

  [実行中 dataflow を自動発見] ─ dora list
            │
            ▼
  dora topic echo -d <df> device_control_manager/motor_status --format json
            │  {"data":[<AxisAct 48B>...], ...}  ← dora が envelope を解いて生バイトを渡す
            ▼
  web_monitor.py ── AxisAct デコード(lib.axis_data_format) ──HTTP/SSE──> web_monitor.html

特徴:
  * dora node add も deploy も daemon 配置も不要。dataflow に一切属さない。
  * `dora topic echo` は coordinator に WS で繋ぐので PC からでも robot からでも動く。
  * 前提は dataflow 側の `_unstable_debug.enable_debug_inspection: true` だけ
    (トピック inspection 一般に必要。monitor 固有の依存ではない)。
  * dataflow が止まる/別の相手(mimic 等)に変わっても、自動で再発見して追従する。

依存: Python stdlib のみ (lib.axis_data_format は struct だけ)。`dora` CLI が要る。

環境変数:
  DORA_COORDINATOR_ADDR  coordinator の IP (dora CLI が読む。既定 127.0.0.1)
  WEB_MONITOR_PORT       HTTP ポート (既定 8765)
  DORA_TOPIC             購読トピック (既定 device_control_manager/motor_status)
  DORA_DATAFLOW          固定したい時の dataflow 名/UUID (既定: 実行中を自動発見)
  DORA_BIN               dora 実行ファイルパス (既定: PATH か ~/dora/target/release/dora)

軸名と CAN ID は、robot_control_manager が配る robot_info (robot_config の JSON) を読んで出す
(ROBOT_CONFIG の指定は要らない)。RCM のいない dataflow では番号 (#0, #1, ...) で出す。
"""

import json
import os
import shutil
import subprocess
import sys
import threading
import time

# --- lib (axis_data.json 正本から自動生成) を import パスに追加 -----------------
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.abspath(os.path.join(SCRIPT_DIR, "..", ".."))
sys.path.insert(0, os.path.join(PROJECT_ROOT, "src", "python"))
from lib import robot_info  # noqa: E402
from lib.axis_data_format import AXIS_ACT_SIZE, unpack_axis_act  # noqa: E402
from lib.webgui import Broadcaster, GuiHandler, serve  # noqa: E402  共通デザインとサーバの土台

PORT = int(os.environ.get("WEB_MONITOR_PORT", "8765"))
TOPIC = os.environ.get("DORA_TOPIC", "device_control_manager/motor_status")
FIXED_DATAFLOW = os.environ.get("DORA_DATAFLOW")  # None なら自動発見
PUB_INTERVAL_S = 0.033  # ~30Hz。高 tick(1kHz)でもブラウザへは間引いて送る


def find_dora():
    cand = os.environ.get("DORA_BIN") or shutil.which("dora") \
        or os.path.expanduser("~/dora/target/release/dora")
    if not (cand and os.path.exists(cand)):
        sys.exit("web_monitor: `dora` CLI が見つかりません。DORA_BIN で指定してください。")
    return cand


DORA = find_dora()

# 軸名/CAN ID (JSON に載せるためだけに使う)。robot_info_loop が dataflow から読んで入れる
ROBOT_INFO_TOPIC = "robot_control_manager/robot_info"
ROBOT_INFO_RETRY_S = 3.0   # RCM のいない dataflow には無いので、読めなければ間を空けて試す
AXIS_META = []  # [(name, can_id), ...]


BROADCAST = Broadcaster()


class Handler(GuiHandler):
    page = os.path.join(SCRIPT_DIR, "web_monitor.html")
    files = {
        "/uPlot.iife.min.js": os.path.join(SCRIPT_DIR, "uPlot.iife.min.js"),
        "/uPlot.min.css": os.path.join(SCRIPT_DIR, "uPlot.min.css"),
    }

    def get(self, path):
        if path == "/stream":
            self.send_events(BROADCAST)
            return True
        return None


def decode_axes(raw: bytes):
    count = len(raw) // AXIS_ACT_SIZE
    axes = []
    for i in range(count):
        a = unpack_axis_act(raw, i * AXIS_ACT_SIZE)
        axis = {
            "position": a.position, "velocity": a.velocity, "torque": a.torque,
            "cur_d": a.cur_d, "cur_q": a.cur_q, "fault": a.fault,
        }
        if i < len(AXIS_META):
            axis["name"], axis["can_id"] = AXIS_META[i]
        axes.append(axis)
    return axes


def discover_dataflow():
    """実行中の dataflow 名を返す (foctive/mimic 問わず最初の Running)。無ければ None。"""
    if FIXED_DATAFLOW:
        return FIXED_DATAFLOW
    try:
        out = subprocess.run([DORA, "list", "--format", "json"],
                             capture_output=True, text=True, timeout=10)
    except (subprocess.SubprocessError, OSError):
        return None
    for line in out.stdout.splitlines():
        line = line.strip()
        if not line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        if obj.get("status") == "Running":
            return obj.get("name") or obj.get("uuid")
    return None


def robot_info_loop():
    """実行中の dataflow の robot_info (RCM が 1 秒ごとに出す設定) を読み、軸名と CAN ID を覚える。

    dataflow が入れ替わっても追従する。RCM のいない dataflow では読めないまま (表示は番号)。
    """
    global AXIS_META
    last = None
    while True:
        df = discover_dataflow()
        if df:
            proc = subprocess.Popen(
                [DORA, "topic", "echo", "-d", df, ROBOT_INFO_TOPIC, "--format", "json"],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
            )
            try:
                for line in proc.stdout:
                    try:
                        raw = bytes(json.loads(line).get("data") or b"")
                        if not raw or raw == last:
                            continue
                        info = robot_info.decode(raw)
                        AXIS_META = [(ax["name"], ax["device"]["device_id"]) for ax in info["axes"]]
                        last = raw
                        print(f"web_monitor: robot_info {info['robot_name']} ({len(AXIS_META)} axes)")
                    except (ValueError, KeyError, TypeError):
                        continue
            finally:
                proc.terminate()
        time.sleep(ROBOT_INFO_RETRY_S)


def stream_loop():
    """dataflow を発見し dora topic echo を回し続ける。落ちたら再発見して追従。"""
    last_pub = 0.0
    while True:
        df = discover_dataflow()
        if not df:
            print("web_monitor: 実行中の dataflow が見つかりません。再試行...")
            time.sleep(2)
            continue
        print(f"web_monitor: dataflow `{df}` の {TOPIC} を購読")
        proc = subprocess.Popen(
            [DORA, "topic", "echo", "-d", df, TOPIC, "--format", "json"],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
        )
        try:
            for line in proc.stdout:
                try:
                    obj = json.loads(line)
                except json.JSONDecodeError:
                    continue
                data = obj.get("data")
                if not data:
                    continue
                raw = bytes(data)
                if len(raw) < AXIS_ACT_SIZE:
                    continue
                now = time.monotonic()
                if now - last_pub >= PUB_INTERVAL_S:  # ~30Hz に間引き
                    # x 軸用の時刻 [秒]。dora timestamp は unix ms。無ければ wall clock。
                    ts = obj.get("timestamp")
                    t = ts / 1000.0 if isinstance(ts, (int, float)) else time.time()
                    BROADCAST.publish(json.dumps({"t": t, "axes": decode_axes(raw)}))
                    last_pub = now
        finally:
            proc.terminate()
        # echo が終了 (dataflow 停止/再起動) → 少し待って再発見
        print("web_monitor: topic echo 終了。再発見します...")
        time.sleep(1)


def main():
    serve(Handler, PORT, "web_monitor")
    threading.Thread(target=robot_info_loop, daemon=True).start()
    stream_loop()


if __name__ == "__main__":
    main()
