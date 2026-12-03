# realsense_camera

RealSense の画像を配る Dora ノード。用途を限らないカメラドライバで、画像の使い道は受ける側が決める。

```
realsense_camera ──image (bgr8)──▶ realsense_box / 任意の購読者
                 └─depth (z16) ──▶ (REALSENSE_DEPTH=1 のときだけ)
```

## Dora I/O

| 入力 | 型 | 内容 |
|------|----|------|
| `tick` | タイマー | 新しいフレームを見に行く周期 (送信の頻度はカメラの fps で決まる) |

| 出力 | 形式 | 出すとき |
|------|------|----------|
| `image` | `bgr8` | 新しいフレームが来たとき |
| `depth` | `z16` | 同上。`REALSENSE_DEPTH=1` のときだけ。カラーに位置合わせ済みで、内部パラメータは `image` と共通 |

画像の形式と metadata は `lib/image_msg.py`。受ける側は次の 2 行だけでよく、`pyrealsense2` は要らない。

```python
img, meta = decode_image(event)
K = intrinsics_of(meta)
```

```yaml
- id: realsense_camera
  path: ../src/python/run_node.bash
  args: realsense_camera/realsense_camera.py
  inputs:
    tick: dora/timer/millis/20
  outputs: [image, depth]
```

受ける側は `image: {source: realsense_camera/image, queue_size: 1}` として、最新の 1 枚だけを処理する。

## 設計上の決めごと

- **カメラを開くのはこのノードだけ。** RealSense は同時に 1 つのプロセスからしか開けないので、
  画像が要るノードはここから受け取る。
- **カメラが無くても止まらない。** 未接続・切断中は何も送らず、2 秒ごとに繋ぎ直す。dataflow を道連れにしないためで、
  受ける側は「画像が来ない」ことで判断する。フレームが 2 秒来ないときも切断とみなして開き直す。
- **カメラは別スレッドで開く。** 開くのに 0.1〜1 秒かかるので、そのあいだイベントループを止めないため。
  初回だけは、tick が流れ始める前 (`Node()` の前) にその場で済ませる (ライブラリの読み込みと接続で約 1 秒)。

## 設定 (dataflow YAML の env)

| 環境変数 | 内容 |
|----------|------|
| `REALSENSE_WIDTH` / `REALSENSE_HEIGHT` | 既定 1280 × 720 |
| `REALSENSE_FPS` | 上限。既定 30。その解像度で出せる最大まで自動で下がる (USB 2 だと 720p は 15) |
| `REALSENSE_DEPTH` | `1` で depth も送る |
| `REALSENSE_SERIAL` | 複数台つないだときの指定 |

## 依存

`pyrealsense2`。`pyproject` には入れていない (Jetson では wheel が無いことがある)。

```bash
cd src/python && uv pip install --python .venv/bin/python pyrealsense2
```
