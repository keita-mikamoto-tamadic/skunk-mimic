# rsarm_policy

学習した方策を RSARM で実行する Dora ノード (操作ページの既定のポート 8798)。

方策そのものは別プロセスの方策サーバー (`lerobot_ws/policy_server.py`) で動く。LeRobot は別の Python 環境なので、
このノードはソケットで問い合わせるだけ (`client.py`)。学習から実行までの流れと、学習時と実行時の条件の違いは
`lerobot_ws/README.md`。

## Dora I/O

| 入力 | 送り元 | 使い道 |
|------|--------|--------|
| `tick` | タイマー (20 ms) | 方策の周期 = デモの 50 Hz |
| `motor_status` | DCM / `isaac_sim` | 関節の実測 (観測) |
| `tcp_state` | `rsarm_controller` | コントローラのゴール (観測)。届いていることが「RUN (run mode) である」ことの印でもある |
| `motor_commands` | `robot_control_manager` | モータへ出ている関節の指令角 (観測の一部) |
| `box_pose` | `realsense_box` / `isaac_sim` | 箱の位置 (観測) |
| `image` | `realsense_camera` | 画像で学習した方策のとき、箱の位置の代わりに使う |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `policy_command` | `TcpCommand` | 毎 tick。実行中は `engaged = 1` とゴール、それ以外は `engaged = 0` |

| HTTP | 内容 |
|------|------|
| `GET /state` | 状態 (停止中 / 接続中 / 実行中)、メッセージ、推論時間など |
| `POST /start` / `/stop` | 開始 / 停止 |

## 動作

方策の周期 (20 ms の tick) ごとに、デモと同じ観測を組み立て、方策が出した「1 周期後の TCP ゴール」を
`policy_command` で送る。周期のあいだの補間、作業空間のクランプ、IK は `rsarm_controller` が行う
(RUN の run mode でだけ効く。XR の `tcp_command` の次に優先される)。

- **このノードはタスク固有の値を持たない。** どのタスクの方策かは、繋いだ方策サーバーが言う。観測の作り方、
  行動の成分、`policy_command` への対応は、そのタスクの定義 (`src/python/lib/il/tasks/`) から引く。
- 方策が出さない成分 (push なら z) は、タスクの既定値 (デモの作業高さ) を送る。
- 起動時に、robot_config の軸の並びがデモと同じかを確かめ、違えば終了する。

### 観測

- 関節速度は、1 周期ぶん (500 Hz × 20 ms) の `motor_status` の平均。デモの変換と同じ数にしている。
- 方策に渡すのは、直近 `n_obs_steps` 回の観測。最初は、デモの始まりと同じく同じ観測を並べる。
- 画像は 30 Hz なので、新しい画像が来ていない tick は前の画像を並べる (デモの変換と同じ)。
  縮小は、デモの記録と同じ手順 (カメラ → 記録の大きさ → データセットの大きさ) を通す。

### 推論の遅れの扱い

推論は 1 回 30 ms 前後かかり、1 周期を超える。そこで別スレッド (`client.py`) で問い合わせる。

- 方策は 1 回で、先の何ステップぶんもの行動 (計画) を返す。tick j の観測から求めた計画の i 番目は、tick j + i に送るもの。
- 応答が届いた時点の tick に当たる所から使い、遅れたぶん (2 ステップ前後) の先頭は捨てる。
- 計画は `execute` ステップごとに作り直す。問い合わせでは `execute` + 6 ステップを貰っておく
  (推論の遅れ 120 ms ぶんまで持つ)。
- 応答が計画の残りより遅れたら止まる。
- サーバーの最初の推論は遅い (GPU の準備で 0.3 秒前後) ので、接続したときに 1 回済ませておく。

## 操作

1. `foctive_robot_gui` で RUN (run mode) にする。
2. `lerobot_ws` で `uv run policy_server.py outputs/<名前>` を起動しておく。
3. このノードのページ (`http://<host>:8798/`) で「開始」/「停止」を押す。

「開始」でサーバーに繋ぎ、「停止」で切る。サーバーは同時に 1 つの相手しか受けないので、
止めているあいだはシムの `il_play.py` が同じサーバーを使える。サーバーが無くても dataflow は止まらない。

ページの緊急サーボ OFF (Esc / ボタン) は `foctive_robot_gui` に頼む (緊急停止を出すのはそこだけ)。

### 自分で止まる場合

次のときは自分で止まる (アームはその場で止まる)。

- `rsarm_controller` が RUN (run mode) でなくなった (`tcp_state` が 0.3 秒途絶えた)。
- `motor_status` が 0.3 秒途絶えた。
- 方策が読む入力が途絶えた (下の表)。
- 方策サーバーが切れた、または応答が計画の残りより遅れた。

### 方策ごとに要る入力

どの入力が要るかは、方策が読む観測の項 (サーバーが言う) から決まる。

| 方策 | 要る入力 | 止まる・始めない条件 |
|------|----------|----------------------|
| 箱の項を読む | `box_pose` | 一度も検出できていなければ始めない。見失ったまま `RSARM_POLICY_BOX_TIMEOUT` 秒たつと止まる。一時的に見失っているあいだは、デモの記録と同じく最後に検出できた位置を使う |
| 画像で学習した (`convert_demos.py --image`) | `image` | 画像が 0.3 秒途絶えたら止まる。箱の位置は使わない (検出できていなくてよい) |
| 関節の指令角 (`arm_target`) を読む | `motor_commands` | 届いていなければ始めない |

古い `policy_server.py` (タスクや読む項を言わない) に繋いだときは、タスクを push、行動を `goal_x` / `goal_y` とみなし、
画像の方策でなければ箱を読むものとして扱う。

## 環境変数

| 環境変数 | 内容 |
|----------|------|
| `RSARM_POLICY_SERVER` | 方策サーバー `HOST[:PORT]` (既定 `127.0.0.1:8797`) |
| `RSARM_POLICY_PORT` | 操作ページのポート (既定 8798) |
| `FOCTIVE_ROBOT_GUI_PORT` | 緊急サーボ OFF の送り先 = `foctive_robot_gui` のポート (既定 8790) |
| `RSARM_POLICY_EXECUTE` | 計画を作り直す間隔 [ステップ] (既定 0 = 方策の `n_action_steps`。`il_play.py` の `--execute` に当たる) |
| `RSARM_POLICY_Z` | 送る TCP ゴールの z [m] (既定 = タスクの作業高さ。push は −0.265 = `rsarm_controller` の `RSARM_Z_MIN`)。方策が z を出すタスクでは使わない |
| `RSARM_POLICY_BOX_TIMEOUT` | 箱を見失ったまま動き続けてよい時間 [s] (既定 2.0。デモでは最長 1.1 秒) |
| `ROBOT_CONFIG` | robot_config の JSON (必須)。軸の並びがデモと同じかの確認に使う |
