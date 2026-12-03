# dataflow_realsense_calib.yaml

RealSense のキャリブと確認を、カメラ画像を Rerun で見ながら行う。ロボットは動かさない (DCM は居ない)。

## ノードの構成

```
realsense_camera ──image──▶ realsense_calib ──debug_image──▶ rerun_viewer
                            (dynamic: 端末)  └─box_pose ───▶ rerun_viewer
```

| ノード | 起動 | 周期 | 役割 |
|--------|------|------|------|
| `realsense_camera` | dora | 20 ms | カメラ画像を出す |
| `realsense_calib` | 手動 (dynamic) | 100 ms + 画像 | 端末の Enter で撮影する。検出を重ね描きした画像と、キャリブ後の箱の位置を出す |
| `rerun_viewer` | dora | 入力駆動 | 画像と箱の位置を Rerun に出す |

`realsense_calib` の実体は `src/python/realsense_box/calibrate_node.py`。手順と重ね描きの見方は
`src/python/realsense_box/realsense_box.md`「キャリブ」。

## 起動

```bash
dora up
dora start dora_dataflow/dataflow_realsense_calib.yaml
# 別の端末で、どちらか (これがつながるまで dataflow は開始待ちになる)
cd src/python && .venv/bin/python realsense_box/calibrate_node.py            # キャリブ → 確認
cd src/python && .venv/bin/python realsense_box/calibrate_node.py --check    # 保存済みの値で確認だけ
```

- Rerun のビューアは、このマシンの画面に開く。画面の無いマシンでは `rerun_viewer` の env に `RERUN_MODE: serve` を足し、
  ログに出る URL をブラウザで開く。
- **カメラを使う他の dataflow (`dataflow_rsarm*.yaml`) とは同時に動かせない。**

## わざとそうしている点

- `realsense_calib` の `tick` (100 ms): 画像が来なくても端末の入力を拾うため。
- `rerun_viewer` の `RERUN_JPEG: "85"`: 無圧縮の 1280x720 は、ビューアのメモリを毎秒 40 MB 使うため。
