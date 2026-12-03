# realsense_box

カメラ画像と AprilCube から箱の位置を推定して `box_pose` を送る Dora ノードと、そのためのカメラのキャリブ。

| ファイル | 役割 |
|----------|------|
| `realsense_box.py` | ノード本体 |
| `cube_pose.py` | キューブの検出と幾何 (ノードとキャリブで共用) |
| `calibrate.py` | カメラの外部パラメータのキャリブ (dataflow の外。カメラを直接開く) |
| `calibrate_node.py` | 同じキャリブを dataflow 上で、画像を見ながら行うノード (`realsense_calib`) |

対象のキューブ (寸法、タグの配置) は `robot_file/target_cube/README.md`。

## ノード (`realsense_box.py`)

```
realsense_camera ──image──▶ realsense_box ──box_pose (BoxPose)──▶ rsarm_web_input (記録) / 任意の購読者
```

| 入力 | 内容 |
|------|------|
| `image` | `realsense_camera/image`。`queue_size: 1` で配線し、最新の 1 枚だけ処理する |
| `tick` | `box_pose` を送る周期。画像の無いあいだも `valid=0` を出すため、画像とは別に持つ |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `box_pose` | `BoxPose` | 毎 tick |

- **シムと同じ形で出す。** `isaac_sim` ブリッジが出す真値の `box_pose` と、構造体・入力名・座標系 (ロボット基底) が同じ。
  dora 側はシムか実機かを知らずに済む。
- **カメラは開かない。** `realsense_camera` の `image` を受けるだけで、内部パラメータも画像の metadata から取る
  (解像度が変わったら検出器を作り直す)。
- **止まらない。** 画像が来ない、ライブラリが入っていない、未キャリブ、検出できない、のどの場合も
  `valid=0` を送り続ける (dataflow を道連れにしない)。
- **`valid=0` のあいだの x / y / z / yaw は、最後に検出できた値のまま** (`timestamp` もその検出の時刻)。
  一度も検出できていないあいだだけ 0 を送る。**使ってよい値かどうかは必ず `valid` で判断する。**
- 新しい画像が来ないあいだは、直前の推定を 0.3 秒まで有効として持つ。
- `yaw` は机の上でのキューブの向き。正方形なので π/2 の周期でしか意味が無く、[−π/4, π/4) に畳んで出す。

### 設定 (robot_config)

`ROBOT_CONFIG` のファイルから次を取る。パスはリポジトリルートからの相対。

| キー | 内容 |
|------|------|
| `motion_task.cube_config` | 対象物の定義 = aprilcube の `config.json` (例 `robot_file/target_cube/config.json`) |
| `device.camera.extrinsic` | `calibrate.py` が書く外部パラメータの JSON (`R_base_cam`、`t_base_cam`、`table_z`) |
| `device.camera.calib_points` | キャリブ点の CSV。キャリブが使い、ノードは読まない |

### 依存

`aprilcube`。`pyproject` には入れていない。

```bash
cd src/python && uv pip install --python .venv/bin/python aprilcube
```

## 推定の方法 (`cube_pose.py`)

検出は [aprilcube](https://github.com/younghyopark/aprilcube) で行う。見えている全部の面のタグの隅点を 1 回の PnP にまとめて解き、
キューブの中心の 6 自由度をカメラ座標で返す (机のタグも depth も要らない)。

ただし、約 5 cm の立方体を 1 台のカメラで PnP すると、画面内の位置は 1 mm 以下で決まるのに、
奥行きは距離の 1 % ほどずれる (0.8 m で 7〜9 mm)。そこで **奥行きは PnP から取らず、
「キューブは机の上に平らに置かれている」という拘束で決める。**

- **実行時 (`locate_on_table`):** 未知数を机の上の (x, y, yaw) の 3 つに絞り、タグの隅点の再投影誤差を最小にする。
  初期値は「キューブの中心への視線」と「平面 z = キューブ中心の高さ」の交点で、ここでも PnP の奥行きは使わない。
- **傾いているとき:** 20° より傾いていたら (持ち上げられた、倒れかけ)、拘束が成り立たないので PnP の値をそのまま返す
  (`on_table=False`)。ノードはこの区別を見ずに `valid=1` で送る。
- **キャリブ (`solve_extrinsic`):** 既知の点に置いた複数のキューブを 1 つの大きな既知の物体とみなして、カメラの姿勢を解く。
  物差しが 5 cm の立方体から点どうしの距離になる。手順は次の 2 段。
  1. PnP の中心と机の法線から、粗い初期値を作る (Kabsch)。
  2. 「各キューブは既知の点の上に平らに置かれ、分からないのは机の上での向きだけ」として、全部のタグの隅点の
     再投影誤差を、カメラの姿勢 6 + 各キューブの向きについて最小にする。
- **机の法線の決め方:** 机に平らに置いたキューブは、必ずどれかの軸が鉛直になる。全部の観測に共通し、
  キャリブ点を結ぶ線 (水平) に直交し、カメラの側を向く立方体の軸がそれ。だからどの面を上にして置いてもよい。
- **キャリブ点が一直線 (2 点) のとき:** その線まわりのカメラの回転は 5 cm の立方体だけで決まるので、精度が弱い。

aprilcube の使い方で決めていること:

- **時系列フィルタは切る。** 隅点から自前で幾何を解くので要らず、フィルタは予測値を返すことがある。
- **タグは見えているのに解けないときは、追跡の状態を捨てて解き直す。** aprilcube (0.3.1) は前のフレームの姿勢を
  PnP の初期値にする。キューブが大きく動いた直後は、古い初期値に引きずられて解けなくなる。

座標系: カメラは OpenCV の流儀 (x 右、y 下、z 前方)。`p_base = R_base_cam @ p_cam + t_base_cam`。

## キャリブ

机の上の既知の点にキューブを置いて、カメラ → ロボット基底の変換を求める。

- サーボ ON は要らない (ロボットは動かさない)。机にタグは貼らない。
- キャリブ点は `device.camera.calib_points` の CSV に書く。キューブの中心を机に投影した点の、ロボット基底での座標で、
  `名前 = Xmm, Ymm, Zmm` の形。2 点以上で、z (机の高さ) は揃っていること。
- キャリブ点に順にキューブを置いて Enter を押す。**置く向きも、上にする面も自由。** 並進と水平面内の向きは
  点どうしの位置関係から、傾きは「机に平らに置いたキューブの鉛直な軸」から決まる。
- 1 点につき 30 枚を撮り、15 枚以上で検出できていれば採用する。半数以上の枚数で見えたタグだけを使う
  (ちらつく誤検出を除くため)。
- 結果は `device.camera.extrinsic` の JSON に書く。`realsense_box` ノードは次に起動したときに読む。
- どちらのスクリプトも、`ROBOT_CONFIG` が無ければ `robot_config/rsarm_v0.json` を使う。

確認の目安:

- 再投影誤差が 1 px 前後。大きいときは、置いた位置か、タグの寸法 (印刷の倍率) を疑う。
- キャリブ点は、一直線に並ばないように 3 点以上あると、机全体で精度が揃う。2 点だと、その線から離れた場所で誤差が増える。

### 端末だけで行う (`calibrate.py`)

```bash
cd src/python && .venv/bin/python realsense_box/calibrate.py
cd src/python && .venv/bin/python realsense_box/calibrate.py --check   # キャリブ後に置いたキューブの基底座標を表示し続ける
```

カメラを直接開くので、`realsense_camera` ノードを含む dataflow は止めておく
(RealSense は同時に 1 つのプロセスからしか開けない)。

### 画像を見ながら行う (`calibrate_node.py`)

```
realsense_camera ──image──▶ realsense_calib ──debug_image──▶ rerun_viewer
    (端末で Enter)                          └─box_pose ───▶ rerun_viewer
```

```bash
dora start dora_dataflow/dataflow_realsense_calib.yaml
cd src/python && .venv/bin/python realsense_box/calibrate_node.py           # キャリブ → 確認
cd src/python && .venv/bin/python realsense_box/calibrate_node.py --check   # 保存済みの値で確認だけ
```

`calibrate.py` と同じ手順・同じ計算。違いは、画像を `realsense_camera` から受けることと、
検出の様子を重ね描きした画像を出すこと。置いた位置やタグの見え方を Rerun で確かめながら進められる。
計算が終わるとそのまま確認に移り、置いたキューブのロボット基底での座標を、端末・画像・`box_pose` に出し続ける。

ロボットは動かさない (この dataflow に DCM は居ない)。終了は Ctrl-C。

| 重ね描き | 意味 |
|----------|------|
| 緑の枠と番号 | 検出したタグ (番号は aprilcube のタグ ID) |
| 黄の十字 | キャリブ点 (計算後。画像のその位置にキューブの底面の中心が来るはず) |
| 赤・緑の線 | 机の上に下ろしたロボット基底の原点から、X・Y 方向に 10 cm (計算後) |
| 水色の枠 | 推定したキューブ (計算後。実物の稜線に重なっていれば合っている) |

画像に重ねる文字は英数字にしている (`cv2.putText` は日本語を描けない)。
