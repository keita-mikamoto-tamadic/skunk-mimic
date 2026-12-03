# webgui — Web GUI の共通部品

ブラウザ GUI が共通で使う部品。HTTP サーバの土台 (`server.py`) と、共通デザイン (`static/`) の 2 つからなる。

標準ライブラリだけで動く。dora のノードだけでなく、PC で単体起動する `tools/gui/web_monitor.py` や
dora の外の `scripts/foctive_checker_gui` からも使うため。

使っているもの: `robot_web_gui`、`foctive_robot_gui`、`rsarm_web_input`、`rsarm_policy`、
`tools/gui/web_monitor.py`、`scripts/foctive_checker_gui`。

## ページと API を出す (`GuiHandler` / `serve`)

各 GUI は `GuiHandler` を継承して、自分のページと API だけを書く。

```python
from lib.webgui import GuiHandler, serve

class Handler(GuiHandler):
    page = os.path.join(SCRIPT_DIR, "my_gui.html")

    def get(self, path):                    # "/" と "/_gui/*" 以外の GET
        if path == "/status":
            return GUI.snapshot()           # dict / list → JSON で返る
        return None                         # None → 404

    def post(self, path, body):             # body = リクエスト本文の JSON (dict)
        if path == "/cmd":
            GUI.request(body.get("cmd", ""))    # ValueError などは 409 になる
            return {"ok": True}
        return None

serve(Handler, PORT, "my_gui")              # daemon スレッドで起動
```

`get` / `post` の返り値:

| 返り値 | 応答 |
|--------|------|
| dict / list | 200、JSON |
| (状態コード, dict) | そのコードで JSON |
| `None` | 404 |
| `True` | 何も足さない (ハンドラが自分で応答を書いた。ストリームなど) |

`post` が `ValueError` / `TypeError` / `queue.Full` (`REJECT_ERRORS`) を投げると、「操作を受け付けなかった」として
`409 {"ok": false, "error": 理由}` を返す。本文が JSON でない、JSON オブジェクトでない場合も同じ 409 になる。

クラス変数:

| 変数 | 内容 |
|------|------|
| `page` | このノードのページ (HTML ファイルのパス)。`/` と `/index.html` で返す |
| `page_vars` | ページの中の `__NAME__` を置き換える値 (`{"NAME": "値"}`) |
| `files` | 追加で配るファイル (`{"/uPlot.iife.min.js": パス}`) |
| `cors` | `True` で、別ポートのページからの呼び出しに応答を読ませる |

- `cors` は、緊急停止を他のページから呼ばれる GUI (`foctive_robot_gui`) のためのもの。送信そのものは
  もともと誰でもできるので、変わるのは「呼んだ側が応答を読めるか」だけ (届かなかったことを表示するのに要る)。
- `/_gui/<名前>` は `static/` 直下のファイルを返す。受け付けるのはファイル名だけ (下の階層や `.` で始まる名前は 404)。
- ページとファイルは `Cache-Control: no-cache` で返す。アクセスログは出さない (ポーリングで埋まるため)。

`serve(handler, port, name, retry_ports=0)` は `0.0.0.0` で待ち受け、実際に使ったポートを返す。
`retry_ports > 0` なら、ポートが使用中のとき `port + 1`、`port + 2` … を順に試す。どれも使えなければ `OSError`。

`repo_path(path)` は、リポジトリルートからの相対パスを絶対パスにする (絶対パスはそのまま)。

## 値を流し続ける (`Broadcaster` / `send_events`)

監視グラフのように値を流し続ける表示は、SSE (Server-Sent Events) を使う。

```python
BROADCAST = Broadcaster()

class Handler(GuiHandler):
    def get(self, path):
        if path == "/stream":
            self.send_events(BROADCAST)     # ページ側は new EventSource("/stream")
            return True

BROADCAST.publish(json.dumps(snapshot))     # どのスレッドからでも
```

- `publish` はスレッド安全で、文字列 (ふつうは JSON) を全購読者へ送る。
- 遅い購読者には、古い値を捨てて新しい値だけを渡す (溜めない)。
- 新しく繋いだ購読者には、直近の値をすぐ送る。
- `send_events` はブラウザが閉じるまで戻らない。`get()` の中で呼び、`True` を返す。

## 共通デザイン (`static/`)

ページは共通のファイルを読み込み、ページ固有の指定だけを自分に書く。配色や部品をページへ書き写さず、
足りないものは `static/` に足す。

```html
<link rel="stylesheet" href="/_gui/gui.css">
<script src="/_gui/gui.js"></script>
```

- `gui.css` — 配色と部品 (`.estop`、`.state`、`.progress`、`.cmds`、`.pill`、表 …)。一覧はファイルの先頭。
- `gui.js` — 小道具 (`gui.post` / `gui.get` / `gui.poll` / `gui.estop` / `gui.estopOn`)。一覧はファイルの先頭。
