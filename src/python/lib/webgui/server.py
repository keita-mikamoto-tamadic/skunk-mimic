"""Web GUI ノード共通の HTTP サーバ部品 (標準ライブラリのみ)。

各 GUI ノードは GuiHandler を継承して、自分のページと API だけを書く::

    from lib.webgui import GuiHandler, serve

    class Handler(GuiHandler):
        page = os.path.join(SCRIPT_DIR, "my_gui.html")

        def get(self, path):                    # "/" と "/_gui/*" 以外の GET
            if path == "/status":
                return GUI.snapshot()           # dict / list → JSON で返る
            return None                         # None → 404

        def post(self, path, body):             # body = リクエスト本文の JSON (dict)
            if path == "/cmd":
                GUI.request(body.get("cmd", ""))    # ValueError などは 409 {"ok": false, "error": ...}
                return {"ok": True}
            return None

    serve(Handler, PORT, "my_gui")              # daemon スレッドで起動

ページ (HTML) は共通デザインを読み込む::

    <link rel="stylesheet" href="/_gui/gui.css">
    <script src="/_gui/gui.js"></script>

/_gui/ 以下は static/ のファイル (全 GUI 共通の配色・部品・小道具)。部品の一覧は static/gui.css の先頭を参照。

値を流し続ける表示 (監視グラフなど) は Broadcaster と send_events を使う::

    BROADCAST = Broadcaster()
    ...
        def get(self, path):
            if path == "/stream":
                self.send_events(BROADCAST)     # ページ側は new EventSource("/stream")
                return True
    ...
    BROADCAST.publish(json.dumps(snapshot))     # どのスレッドからでも
"""

import json
import os
import queue
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
# src/python/lib/webgui/server.py → リポジトリルート
REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "..", ".."))

_CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "text/javascript; charset=utf-8",
    ".json": "application/json",
}

# post() が投げたら「操作を受け付けなかった」として 409 で理由を返す例外
REJECT_ERRORS = (ValueError, TypeError, queue.Full)


class Broadcaster:
    """SSE (Server-Sent Events) の購読者へ最新の値を配る。スレッド安全。

    遅い購読者には古い値を捨てて新しい値だけを渡す (溜めない)。新しく繋いだ購読者には直近の値をすぐ送る。
    """

    def __init__(self):
        self._lock = threading.Lock()
        self._subs = set()      # set[queue.Queue]
        self._latest = None     # 直近の値 (新規接続へすぐ送る)

    def subscribe(self):
        q = queue.Queue(maxsize=4)
        with self._lock:
            self._subs.add(q)
            latest = self._latest
        if latest is not None:
            q.put_nowait(latest)
        return q

    def unsubscribe(self, q):
        with self._lock:
            self._subs.discard(q)

    def publish(self, payload):
        """payload (文字列。ふつうは JSON) を全購読者へ送る。"""
        with self._lock:
            self._latest = payload
            subs = list(self._subs)
        for q in subs:
            try:
                q.put_nowait(payload)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(payload)
                except queue.Empty:
                    pass


class GuiHandler(BaseHTTPRequestHandler):
    """ページ・共通ファイル・JSON API を返すハンドラの土台。サブクラスは get / post を書く。"""

    page = ""          # このノードのページ (HTML ファイルのパス)
    page_vars = {}     # ページ内の "__NAME__" を置き換える値 ({"NAME": "値"})
    files = {}         # 追加で配るファイル ({"/uPlot.iife.min.js": パス})
    cors = False       # True: 別ポートのページからの呼び出しに応答を読ませる
                       #       (緊急停止を他ページから呼ぶ GUI 用。送信自体は元から誰でもできる)

    # --- サブクラスが書く ---------------------------------------------------
    def get(self, path):
        """GET。dict / list を返すと JSON (200)、(状態コード, dict) ならそのコードで JSON、
        None は 404、True は「自分で応答を書いた」。"""
        return None

    def post(self, path, body):
        """POST。返り値の扱いは get と同じ。REJECT_ERRORS を投げると 409 {"ok": false, "error": ...}。"""
        return None

    # --- 応答の小道具 -------------------------------------------------------
    def send_json(self, code, obj):
        self.send_bytes(code, "application/json", json.dumps(obj).encode("utf-8"))

    def send_bytes(self, code, content_type, data, headers=()):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        for name, value in headers:
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(data)

    def send_events(self, broadcaster):
        """broadcaster の値を text/event-stream で流し続ける (ブラウザが閉じるまで戻らない)。

        get() の中で呼び、True を返すこと。
        """
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.end_headers()
        q = broadcaster.subscribe()
        try:
            while True:
                payload = q.get()
                self.wfile.write(f"data: {payload}\n\n".encode("utf-8"))
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            broadcaster.unsubscribe(q)

    def send_file(self, path):
        try:
            with open(path, "rb") as fp:
                data = fp.read()
        except OSError:
            self.send_error(404)
            return
        ext = os.path.splitext(path)[1]
        self.send_bytes(200, _CONTENT_TYPES.get(ext, "application/octet-stream"), data,
                        headers=[("Cache-Control", "no-cache")])

    # --- BaseHTTPRequestHandler --------------------------------------------
    def log_message(self, *args):
        pass  # アクセスログは出さない (ポーリングで埋まる)

    def end_headers(self):
        if self.cors:
            self.send_header("Access-Control-Allow-Origin", "*")
        super().end_headers()

    def do_OPTIONS(self):
        # 別ポートのページが JSON を POST するときの事前確認 (CORS preflight)
        if not self.cors:
            self.send_error(405)
            return
        self.send_response(204)
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Content-Length", "0")
        self.end_headers()

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            self._send_page()
        elif path.startswith("/_gui/"):
            # 共通ファイル。static/ 直下のファイル名だけを受け付ける
            name = path[len("/_gui/"):]
            if name and name == os.path.basename(name) and not name.startswith("."):
                self.send_file(os.path.join(STATIC_DIR, name))
            else:
                self.send_error(404)
        elif path in self.files:
            self.send_file(self.files[path])
        else:
            self._reply(self.get(path))

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(body, dict):
                raise ValueError("JSON オブジェクトを送ってください")
            result = self.post(path, body)
        except REJECT_ERRORS as e:   # json.JSONDecodeError は ValueError
            self.send_json(409, {"ok": False, "error": str(e)})
            return
        self._reply(result)

    def _reply(self, result):
        if result is True:
            return               # サブクラスが応答を書いた (ストリームなど)
        if result is None:
            self.send_error(404)
        elif isinstance(result, tuple):
            self.send_json(*result)      # (状態コード, 内容)
        else:
            self.send_json(200, result)

    def _send_page(self):
        try:
            with open(self.page, "rb") as fp:
                data = fp.read()
        except OSError:
            self.send_error(500, f"{os.path.basename(self.page) or 'page'} not found")
            return
        for name, value in self.page_vars.items():
            data = data.replace(f"__{name}__".encode(), str(value).encode())
        self.send_bytes(200, _CONTENT_TYPES[".html"], data,
                        headers=[("Cache-Control", "no-cache")])


def serve(handler, port, name="gui", retry_ports=0):
    """HTTP サーバを daemon スレッドで起動し、実際に使ったポートを返す。

    retry_ports > 0 なら、ポートが使用中のとき port+1, port+2, ... を順に試す。
    """
    last_error = None
    for p in range(port, port + retry_ports + 1):
        try:
            httpd = ThreadingHTTPServer(("0.0.0.0", p), handler)
        except OSError as e:
            last_error = e
            continue
        httpd.daemon_threads = True
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        print(f"{name}: http://0.0.0.0:{p}/", flush=True)
        return p
    raise OSError(f"{name}: ポート {port} で待ち受けできません: {last_error}")


def repo_path(path):
    """リポジトリルート相対のパスを絶対パスにする (絶対パスはそのまま)。"""
    return path if os.path.isabs(path) else os.path.join(REPO_ROOT, path)


def load_robot_config(default=None):
    """ROBOT_CONFIG (無ければ default) の robot_config を読む。相対パスはリポジトリルート基準。

    どちらも無ければ None。読めないときは例外 (呼び出し側で扱う)。
    """
    from .. import robot_config

    path = os.environ.get("ROBOT_CONFIG") or default
    if not path:
        return None
    return robot_config.load_from_file(repo_path(path))
