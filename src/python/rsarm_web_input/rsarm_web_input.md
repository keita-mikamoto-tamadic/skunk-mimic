# rsarm_web_input

RSARM のテレオペ用ブラウザ GUI と、学習用デモの記録を受け持つ Dora ノード (既定のポート 8795)。
`dataflow_rsarm*.yaml` から `run_node.bash` 経由で起動される。

同じフォルダの `show_demo_image.py` は、記録した画像を確かめるための単独のスクリプト (末尾)。

## Dora I/O

| 入力 | 送り元 | 使い道 |
|------|--------|--------|
| `tick` | タイマー (20 ms) | `drive_command` の送信、ボタンの処理、ページ用の状態の更新 |
| `tcp_state` | `rsarm_controller` | TCP の実測・目標・作業球。幾何の正本はコントローラ |
| `motor_status` | DCM / `isaac_sim` | 記録する関節の状態。**このイベント 1 回が記録の 1 サンプル** |
| `motor_commands` | `robot_control_manager` | 記録する関節の指令角 |
| `box_pose` | `isaac_sim` / `realsense_box` | 箱の位置 (シムの真値、または RealSense の推定) |
| `image` | `realsense_camera` | 配線してあれば、ページにカメラ画像を出し、記録中は保存もする |
| `xr_button` | `xr_input` (`button`) | 配線してあれば、コントローラのボタンでも記録と初期姿勢を操作できる (「デモの記録」) |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `drive_command` | `DriveCommand` | 毎 tick。`forward` = x、`yaw` = y、`height` = z と読み替える |
| `home_command` | `uint8` 1 個 | 「⌂ 初期姿勢」が押されたとき。`rsarm_controller` が初期姿勢へ戻す |

| HTTP | 内容 |
|------|------|
| `GET /state` | TCP、目標、作業球、箱、記録の状態 (ページが 100 ms ごとに取る) |
| `GET /camera` | 表示用の画像 (MJPEG) |
| `POST /drive` | `{x, y, z}` (各 −1〜1) |
| `POST /start` / `/goal` / `/abort` / `/home` | 記録の開始 / 保存 / 破棄 / 初期姿勢 |

## テレオペ

キーの割り当てはブラウザ側にある: 矢印 = ±x / ±y、W / S = ±z (ページにフォーカスがあればよい)。

- ブラウザは押下の状態を 100 ms ごとに `POST /drive` で送る。ノードは 20 ms の tick で `DriveCommand` を送る。
- ブラウザが 300 ms 黙ったら 0 を送る。`rsarm_controller` 側にも同じ 300 ms のガードがあるので、二重に安全。
- **緊急サーボ OFF を出すのは `foctive_robot_gui` (状態機械の操作パネル) だけ。** このページの停止ボタンと Esc キーは、
  そこへ頼む (`lib/webgui` の `gui.estopOn`)。ページには `FOCTIVE_ROBOT_GUI_PORT` を埋め込む。

## デモの記録

● スタート → ■ ゴール (保存) / ✕ 破棄。「⌂ 初期姿勢」を押すと、記録中なら破棄してから `home_command` を送る。

XR の dataflow では、右コントローラのボタンでも同じ操作ができる (ページのボタンと両方使える)。

| ボタン | 記録していないとき | 記録中 |
|---|---|---|
| A | スタート | ゴール (保存) |
| B | 何もしない | 破棄 |
| スティック押し込み | 初期姿勢 | 破棄してから初期姿勢 |

`xr_input` は押した瞬間だけを知らせ (`xr_button` = 1: A、2: B、3: スティック押し込み)、このノードが記録の状態を見てページのボタンと同じ
操作に読み替える。処理は次の tick (20 ms 以内)。

保存するファイル (`demo_NNN.npz` と `demo_NNN_image.npz`) の形式は `src/python/lib/il/demo.py` にあり、
読む側 (`lerobot_ws` の変換など) と同じ定義を使う。

`motor_status` のイベントごとに 1 サンプルを記録する (`tcp_state` をまだ受けていないあいだは記録しない)。

| 記録する値 | 中身 |
|------------|------|
| `t`、`joint_pos`、`joint_vel` | その `motor_status` の時刻と関節の実測 |
| `joint_cmd` | 関節の位置指令 [rad] (`motor_commands` の `ref_val`) の最新値。その実測値を測った時点でモータが保持していた指令 = 1 周期前に送られたもの。`motor_commands` を配線していない dataflow では nan |
| `tcp`、`goal` | 最新の `tcp_state`。`tcp` は指令角の FK で、`goal` と同じ値になる (実測の TCP が要るなら `joint_pos` から FK で求める) |
| `drive` | その時点のブラウザの入力 |
| `tcp_dims` | 記録したときの設定 (`tcp_state` の `tcp_dims` = robot_config の `motion_task.tcp_dims`)。2 = 高さ一定、3 = 高さも動かす。デモ 1 本に 1 つ。変換はこれを見て行動の成分を決める |
| `box`、`box_valid` | `BoxPose` の [x, y, z, yaw]。`box_valid=0` のあいだは直前の値のまま。未受信なら nan |

### 画像の記録

`image` 入力を配線した dataflow でだけ働く。

- ● スタートから ■ ゴールまでに届いた画像を、縮小して JPEG にし、`demo_NNN.npz` と同じ時刻の軸で
  `demo_NNN_image.npz` に保存する (✕ 破棄・⌂ 初期姿勢では捨てる)。
- 1 デモの画像が `RSARM_DEMO_IMAGE_MAX_MB` を超えたら、以降の画像は保存しない (関節などの記録は続く)。
- 保存するのは画像の全体 (下の表示の切り抜きは掛けない)。方策に使う範囲は変換のときに決められるので、
  同じデモを別の範囲で変換し直せる。
- **縮小と圧縮は別スレッドで行う** (1 枚 2〜3 ms)。dora のイベントループで行うと、そのあいだ `motor_status` の受信が遅れ、
  関節のサンプルの時刻が乱れるため。追いつかないぶんは捨て、保存のときに捨てた枚数をログに出す。

### カメラ画像の表示

これも `image` 入力を配線した dataflow でだけ働く。ページの右側に、保存するのと同じ大きさ・品質の画像を出す。

- 箱の推定位置を重ねる (**表示だけ。保存する画像には描かない**):
  緑の丸 + 線 = 検出中 (線は yaw の向き)、赤の丸 = 見失っている (最後に検出できた位置)。
- 印を出すには、robot_config の `device.camera.extrinsic` (カメラの外部パラメータ) が要る。
- robot_config に `device.camera.crop` (`[left, top, right, bottom]`、画像に対する割合) があれば、その範囲だけを出す
  (`rsarm_v0.json` は `[0.25, 0, 1, 1]` = 左 1/4 を捨てる)。印を描いてから切り抜くので、印の位置は変わらない。
  範囲がおかしければ起動時に止まる。
- ページを開いているあいだだけ変換する。誰も見ておらず、記録中でもなければ、画像には触らない。
- MJPEG の区切りは、画像のすぐ後に送る。ブラウザは次の区切りを見てから 1 枚を表示するので、
  次の画像と一緒に送ると表示が 1 枚ぶん (33 ms) 遅れる。
- 画像が 5 秒来なければ接続を閉じる (ページ側が繋ぎ直す)。

## 環境変数

| 環境変数 | 内容 |
|----------|------|
| `RSARM_WEB_PORT` | 既定 8795。使用中なら +1 ずつ、最大 10 個まで試す |
| `RSARM_DEMO_DIR` | npz の保存先の親 (既定 `docker_ws/docker_isaaclab/src/rsarm_sim/data/demos`)。dataflow の実行 1 回ごとに、直下へ `run_YYYYmmdd_HHMMSS/` を作り (最初の保存のとき)、その回のエピソードを `demo_001.npz`、`demo_002.npz`、… と並べる |
| `RSARM_DEMO_IMAGE_SIZE` | 保存する画像の大きさ (既定 `640x360`) |
| `RSARM_DEMO_IMAGE_JPEG` | JPEG の品質 1〜100 (既定 85) |
| `RSARM_DEMO_IMAGE_MAX_MB` | 1 デモあたりの画像の上限 [MB] (既定 100。0 で画像を保存しない) |
| `ROBOT_CONFIG` | robot_config の JSON (必須)。軸の名前と、カメラの外部パラメータの場所を取る |
| `FOCTIVE_ROBOT_GUI_PORT` | 緊急サーボ OFF の送り先 = `foctive_robot_gui` のポート (既定 8790) |

## `show_demo_image.py` — 記録した画像を確かめる

dora は要らない。

```bash
cd src/python
.venv/bin/python rsarm_web_input/show_demo_image.py                  # 最新のデモを再生
.venv/bin/python rsarm_web_input/show_demo_image.py <demo_NNN_image.npz>
.venv/bin/python rsarm_web_input/show_demo_image.py --mp4 out.mp4    # 動画に書き出すだけ (窓を開かない)
```

再生中のキー: Space = 一時停止 / 再開、← → (または a / d) = 1 枚戻る / 進む、q か Esc = 終了。
左上に番号と時刻 [s] を重ねる。同じ名前の `demo_NNN.npz` があれば、その時刻の箱の位置も出す。
