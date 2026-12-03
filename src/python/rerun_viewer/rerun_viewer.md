# rerun_viewer

受け取った入力を何でも [Rerun](https://rerun.io/) に流す Dora ノード (表示と記録)。

```
任意のノード ──<input>──▶ rerun_viewer ──▶ Rerun ビューア / .rrd ファイル
```

出力は無い。入力は配線するだけで増やせる (このノードのコードは触らない)。

```yaml
- id: rerun_viewer
  path: ../src/python/run_node.bash
  args: rerun_viewer/rerun_viewer.py
  env:
    RERUN_STRUCTS: "motor_status=AxisAct"
  inputs:
    image: {source: realsense_camera/image, queue_size: 1}
    box_pose: realsense_box/box_pose
    motor_status: device_control_manager/motor_status
```

## 入力の解釈

入力名がそのまま Rerun の entity 名になる。中身の解釈は入力ごとに自動で決まる。

| 種類 | 見分け方 | Rerun での出方 |
|------|----------|----------------|
| 画像 | metadata に `encoding` がある (`lib/image_msg.py` の形式。`realsense_camera` の `image` / `depth`) | `bgr8` / `rgb8` / `mono8` → 画像、`z16` → 距離画像 (`depth_scale` で m に換算) |
| 構造体 | `src/data_format` の構造体のバイト列 (`uint8` の配列で、長さが構造体の大きさの整数倍) | フィールドごとの時系列 `<input>/<field>`。複数並んだもの (`motor_status` = 軸数 × `AxisAct`) は `<input>/<番号>/<field>` |
| 数値配列 | float / int の Arrow 配列 (16 要素まで) | 要素ごとの時系列 `<input>/<番号>` |
| その他 | 上のどれでもない | 最初の 1 回だけ「受信したが解釈できない」と Rerun のログに出す |

どの構造体かは、入力名が構造体名と同じなら自動で決まる (`box_pose` → `BoxPose`、`tcp_state` → `TcpState`)。
違う名前なら `RERUN_STRUCTS` で指定する。構造体の一覧は `lib/*_format.py` (自動生成) から拾うので、
構造体を足してもこのノードは変えなくてよい。構造体の `timestamp` フィールドはグラフにしない。

## 設定 (env)

| 環境変数 | 内容 |
|----------|------|
| `RERUN_MODE` | `spawn` (既定): このマシンの画面にビューアを開く。`serve`: ブラウザ用に配信する (画面の無いマシン向け。開く URL を起動時に表示)。`none`: ビューア無し (`RERUN_SAVE` だけ使うとき) |
| `RERUN_SAVE` | `.rrd` の保存先。指定すると記録もする (あとで `rerun <file>.rrd` で再生)。`serve` とは併用できない |
| `RERUN_STRUCTS` | `"入力名=構造体名"` を空白区切りで (例 `"motor_status=AxisAct status2=AxisAct"`) |
| `RERUN_MAX_HZ` | 構造体・数値配列を流す上限 [Hz] (入力ごと。既定 50。0 で無制限)。画像は間引かない (配線側の `queue_size: 1` で最新だけ受ける) |
| `RERUN_JPEG` | カラー画像を JPEG にして流すときの品質 (1〜100)。既定 0 = 無圧縮。記録するとき (1280×720 の無圧縮は毎秒 40 MB) や `serve` のときに指定する |
| `RERUN_APP` | Rerun 上のアプリ名 (既定 `skunk-mimic`) |
| `RERUN_FLUSH_TICK_SECS` | SDK がまとめて送る間隔 [s] (Rerun 自身の設定)。`spawn` / `serve` のときの既定は 0.008 |

## 設計上の決めごと

- **止まらない。** ビューアが開けない・接続が切れても続行する (dataflow を道連れにしない)。
  1 つの入力で例外が出ても、その入力について 1 回ログを出すだけで全体は止めない。
- **`rr.spawn()` は使わず、ビューアを自分で起動する。** `rr.spawn()` だとビューアがこのノードの標準出力を引き継ぐ。
  dora から見るとノードが終わった後も出力が閉じず、停止のたびに 15 秒待たされて強制終了になる。
- **ビューアは dataflow を止めても残る。** 記録を見返せるし、次の起動でもそのまま使う (既に開いていれば新しく起動しない)。
- **ビューアはこの venv の `rerun` を使う。** PATH 上の別の `rerun` は、SDK と版が違うと表示が崩れる。
- **送る間隔を 8 ms にしている。** SDK の既定は 200 ms ごとのまとめ送りで、画像が 6 枚ずつ固まって届く。
  表示の遅れが 0.09〜0.35 秒のあいだで揺れてカクつく (実測)。8 ms にすると 0.15 秒前後で一定になる。

ポートは gRPC が 9876、`serve` の Web ビューアが 9090。

## 依存

`rerun-sdk`。`pyproject` には入れていない。

```bash
cd src/python && uv pip install --python .venv/bin/python rerun-sdk
```
