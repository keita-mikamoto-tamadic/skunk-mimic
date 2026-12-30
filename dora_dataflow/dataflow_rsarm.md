# dataflow_rsarm*.yaml

RSARM (4 軸アーム、FOCTIVE / can0) の dataflow。同じ流れの変種が 6 本ある。

| YAML | デバイス側 | 足している入力 | 状態を進めるもの |
|------|------------|----------------|------------------|
| `dataflow_rsarm.yaml` | 実機 (`device_control_manager`) | (キー操作だけ) | `foctive_robot_gui` |
| `dataflow_rsarm_xr.yaml` | 実機 | `xr_input` (Quest のクラッチテレオペ) | `foctive_robot_gui` |
| `dataflow_rsarm_policy.yaml` | 実機 | `rsarm_policy` (学習した押し方策) | `foctive_robot_gui` |
| `dataflow_rsarm_isaac.yaml` | Isaac Lab (`isaac_sim`) | (キー操作だけ) | `auto_run` |
| `dataflow_rsarm_xr_isaac.yaml` | Isaac Lab | `xr_input` | `auto_run` |
| `dataflow_rsarm_policy_isaac.yaml` | Isaac Lab | `rsarm_policy` | `auto_run` |

制御側 (`robot_control_manager` + `rsarm_controller`) は 6 本とも同じバイナリ・同じ配線。
実機版は、対応する `_isaac` 版のデバイス側を本物の DCM にしたもの。

## 役割の分担

```
foctive_robot_gui ──state_command──▶ robot_control_manager ──motor_commands──▶ device_control_manager ⇄ can0
                  ◀──rcm_status────┘     ▲ run_command / ff_torque         ◀──motor_status──┘
foctive_robot_gui ──arm_command / gain_command──▶ rsarm_controller
```

- **`robot_control_manager` (RCM)** が、状態 (OFF / STOP / READY / RUN)、サーボの入り切り、初期姿勢への移動、
  フォルトの処理を持つ (mimic と同じ仕組み)。モータへの指令 (`motor_commands`) を出すのは RCM だけ。
  STOP の保持は RCM が作る (`rsarm_v0.json` の `fixed_motor_state: PURE_IMPEDANCE`)。
  READY の移動は `rsarm_controller` の `run_command` を通し、初期姿勢に着いたことを RCM が確かめて完了にする
  (`ready_by_run_command: true`。関節角の補間だと TCP がテーブルより下を通る始点があるため)。
  RUN のあいだも `rsarm_controller` の `run_command` を通し、位置は機械リミットに収める。
- **`rsarm_controller`** は、RUN の動き方 (run mode: キー / XR / 方策、debug mode: 軸ごとの目標)、READY の移動の経路
  (TCP の直線)、重力補償を持つ。指令は `run_command` として RCM へ渡し、RCM が RUN と READY の移動のあいだだけ通す。TCP の目標から関節角は `frame_ik` (URDF の位置 IK) で解く。
- **`foctive_robot_gui`** は、状態の操作を RCM へ、RUN の動き方を `rsarm_controller` へ送り、状態を表示するだけ
  (指令値は作らない)。

指令は全状態で `PURE_IMPEDANCE` (FOCTIVE の msg bit 8)。フォルトを検出すると RCM が全軸を OFF にする。

RCM の約束の全体は `src/cpp/node/robot_control_manager/README.md`。

## ノード

| ノード | 起動 | 周期 | 役割 | ページ |
|--------|------|------|------|--------|
| `robot_control_manager` | dora | `motor_status` 駆動 | 状態と安全ゲート | |
| `rsarm_controller` | dora | `motor_status` 駆動 | RUN の中身と重力補償 | |
| `device_control_manager` | dora | 2 ms | CAN の送受信 (実機) | |
| `isaac_sim` | 手動 (dynamic、コンテナ内) | | 関節の目標と状態の橋渡し、箱の位置 (シム) | |
| `foctive_robot_gui` | dora | | 操作パネル (実機) | `http://<host>:8790/` |
| `auto_run` | dora | | `rcm_status` を見て SERVO_ON → READY → RUN を自動で進める (シム) | |
| `rsarm_web_input` | dora | 20 ms | キー操作 (`drive_command`)、⌂初期姿勢 (`home_command`)、TCP の XY 表示、デモの記録 | `http://<host>:8795/` |
| `realsense_camera` | dora | 20 ms (xr 版は 5 ms) | RealSense の画像を配る (実機) | |
| `realsense_box` | dora | 33 ms (xr 版は 20 ms) | 箱の位置の推定 (実機) | |
| `xr_input` | 手動 (dynamic、`docker_ws/xr_control`) | | Quest の右グリップをクラッチにした `tcp_command` | |
| `rsarm_policy` | dora | 20 ms | 方策の実行 (`policy_command`) | `http://<host>:8798/` |

`rsarm_controller` が TCP の目標を動かす入力は 3 つあり、優先の順は `tcp_command` (XR、握っているあいだ) >
`policy_command` (方策、実行中) > `drive_command` (キー)。

### 実機とシムの違い

| | 実機 | シム (`_isaac`) |
|---|---|---|
| `motor_status` の送り元 | `device_control_manager` | `isaac_sim` |
| 状態の操作 | `foctive_robot_gui` (人が押す) | `auto_run` (起動時に RUN まで自動) |
| `gain_command` / `arm_command` | `foctive_robot_gui` から | つながない |
| 箱の位置 (`box_pose`) | `realsense_box` (カメラ) | `isaac_sim` (シムの真値) |
| カメラ画像 (`image`) | `realsense_camera` | 無い |
| `home_command` | `rsarm_controller` が初期姿勢へ戻す | 加えて `isaac_sim` が箱をランダムな位置へ移す |

- `isaac_sim` は、コンテナの中の Isaac Lab (`sim_base/dora_bridge.py`)。`view_rsarm.py --bridge dora` が dynamic ノードとして
  attach し、`AxisRef[]` を関節の位置目標に、関節の状態を `AxisAct[]` にする。
- dora はホストの daemon を使う。コンテナは `network_mode: host` で、dora は同じコミットをソースからビルドしたもの
  (`docker_ws/docker_isaaclab/README.md`「dora ブリッジ」)。
- `realsense_box` の `box_pose` は、シムの `isaac_sim/box_pose` と同じ受け口。

## 前提 (実機)

- can0 が UP していること (`bash scripts/can_setup.bash` または `bash scripts/usbcan_setup.bash`)。
- 各モータの電気角キャリブと、`imp_kp` / `imp_kd` の設定が済んでいること。dora の外の GUI で行う
  (`cd scripts && uv run foctive_checker_gui can0`)。**この GUI は dataflow を止めてから使う。**

## 起動と操作

### キー操作 (`dataflow_rsarm.yaml`)

```bash
dora up && dora start dora_dataflow/dataflow_rsarm.yaml
```

`foctive_robot_gui` (`http://<host>:8790/`) で、サーボ ON (その場で保持) → READY (初期姿勢へ TCP の直線で `interpolation_time` 秒。
ゲインは `robot_config` の既定値) → RUN。RUN のあいだ、`rsarm_web_input` (`http://<host>:8795/`) のキーで TCP を動かす。

`drive_command` は `rsarm_controller` が読み替える: `forward` → TCP の +x、`yaw` → +y、`height` → +z。

### キー操作のシム (`dataflow_rsarm_isaac.yaml`)

```bash
# 1) ホスト
dora up && dora start dora_dataflow/dataflow_rsarm_isaac.yaml
# 2) コンテナ
cd skunk-mimic/docker_ws/docker_isaaclab && docker compose exec isaaclab bash
isaaclab -p /workspace/isaaclab_ws/src/rsarm_sim/scripts/view_rsarm.py \
    --bridge dora --engine newton_mjwarp --viz newton_gl \
    --dora_axes shoulder_pitch,shoulder_roll,shoulder_yaw,elbow_pitch
```

`--dora_axes` には `robot_config` の軸の順を渡す。省くと Isaac の関節の順になり、一致する保証が無い。

### XR (`dataflow_rsarm_xr.yaml` / `dataflow_rsarm_xr_isaac.yaml`)

```bash
bash scripts/xr_up.bash real     # 実機。dora + cloudxr + xr_input をまとめて起動する
bash scripts/xr_up.bash isaac    # シム。最後に表示される view_rsarm.py のコマンドを、isaaclab コンテナで自分で起動する
bash scripts/xr_down.bash        # 終了
```

- 実機は、`foctive_robot_gui` を run mode にして サーボ ON → READY → RUN。RUN で XR が効く。
  前提は `dataflow_rsarm.yaml` と同じ。
- 握っていないあいだは、`rsarm_web_input` のキー操作も効く (`tcp_command` は握っているあいだだけ優先される)。
- デモの記録は、ページのボタンのほかに右コントローラでも操作できる: A = 記録開始 (記録中はゴール = 保存)、B = 破棄、
  スティック押し込み = 初期姿勢
  (`xr_input` の `button` → `rsarm_web_input` の `xr_button`。`rsarm_web_input.md`「デモの記録」)。
- 到達球・z の床・肘の制限は `rsarm_controller` が掛ける。READY の初期姿勢への移動も `rsarm_controller` が作る (TCP の直線)。
- 実機の `dataflow_rsarm_xr.yaml` は、XR の指令をならすフィルタを `RSARM_XR_OMEGA: "60"` にしている
  (コードの既定は 30)。手の動きからゴールまでの遅れが約 67 ms → 33 ms になる。上げるほど 60 Hz の指令の階段が
  速度指令に残る。12-12 までのデモは 30 で記録したもの。シムの `dataflow_rsarm_xr_isaac.yaml` は既定のまま。
- 操作の詳細と初回のセットアップは `docker_ws/xr_control/README.md`。

### 方策 (`dataflow_rsarm_policy.yaml` / `dataflow_rsarm_policy_isaac.yaml`)

`dataflow_rsarm.yaml` に `rsarm_policy` を足したもの。方策は 20 ms ごとに「1 周期後の TCP のゴール」を送り、
補間・クランプ・IK は `rsarm_controller` が行う。`rsarm_policy` の tick (20 ms) は、デモの 50 Hz と、
`rsarm_controller` の `RSARM_POLICY_DT` に合わせてある。

`rsarm_policy` は `motor_status` / `tcp_state` / `box_pose` を読んで観測を作る。方策そのものは
`lerobot_ws/policy_server.py` が持ち、`rsarm_policy` とはソケットでつながる。つなぐのはページの「開始」を押したときで、
サーバーが無くても dataflow は止まらない。

実機:

1. `cd lerobot_ws && uv run policy_server.py outputs/<学習結果>` (方策サーバー。GPU を使う)
2. `dora up && dora start dora_dataflow/dataflow_rsarm_policy.yaml`
3. `foctive_robot_gui` (`http://<host>:8790/`) を run mode にして サーボ ON → READY → RUN
4. 箱を置き、`http://<host>:8798/` の「開始」。止めるのは同じページの「停止」(アームはその場で止まる)。
   初期姿勢へ戻すときは、停止してから `rsarm_web_input` (`http://<host>:8795/`) の「⌂初期姿勢」。

- キー操作 (`rsarm_web_input`) は、方策が止まっているあいだだけ効く。デモの記録もそのまま使える。
- カメラ画像 (`image`) を `rsarm_policy` が使うのは、画像で学習した方策のときだけ (箱の位置の代わり)。
- 計画の作り直しのつなぎ目は、実機では 7 ステップかけて混ぜる (`RSARM_POLICY_BLEND: "7"`。sim の YAML は 6 のまま。
  `rsarm_policy.md`「計画のつなぎ目をならす」)。7 = 作り直しの間隔 8 − 1 で、ずれを周期の全ステップに均等に配る。
  机上の閉ループ模擬では 6 より指令の折れが減ったが、実機の腕の動きに差は出なかった (2026-12-25)。
- `RSARM_POLICY_PREFIX: "0"`: 新しい計画の出だしを、いまの計画の残りに固定して作らせるステップ数 (0 = 固定しない)。押しでは 4 が固定なしより
  良かった (8 は反応が鈍い) が、テープを持ち上げて運ぶ 3 次元のタスクでは 4 だと運搬中に指令が往復したので 0 にしている。そう学習した方策
  (`PLAN_PREFIX=8 ./train_diffusion.bash`) でだけ効き、ほかの方策では今までどおり混ぜる (`rsarm_policy.md`
  「計画の出だしを固定する」、測定は `lerobot_ws/README.md` の同じ見出し)。

シム:

1. `cd lerobot_ws && uv run policy_server.py outputs/<学習結果>`
2. `dora up && dora start dora_dataflow/dataflow_rsarm_policy_isaac.yaml`
3. コンテナで `view_rsarm.py --bridge dora ...` (上の「キー操作のシム」と同じコマンド)
4. `http://<host>:8798/` の「開始」/「停止」。`rsarm_web_input` の「⌂初期姿勢」で、アームが初期姿勢へ戻り、
   箱がランダムな位置へ移る (方策を停止してから押す)。

シム版は、実機と同じ RCM・`rsarm_controller` (IK・クランプ・補間)・`rsarm_policy` を通るので、実機につなぐ前の確認に使う。
`il_play.py` は Isaac Lab の中の IK で動かすので、この経路を通らない。箱の位置は `isaac_sim` の真値。

学習から実行までの流れは `lerobot_ws/README.md`。

## わざとそうしている点

### RCM の watchdog 入力をつながない

RCM の `watchdog` 入力 (`motor_status` が途絶えたら SERVO_OFF) はつながない。配送のゆらぎで誤って落ちると、
アームが脱力するため。CAN の途絶は DCM が `fault = 255` で知らせ、RCM が OFF にする
(`src/cpp/node/device_control_manager/device_control_manager.md`「通信途絶の判定」)。

### 緊急サーボ OFF を出すのは `foctive_robot_gui` だけ

`rsarm_web_input` と `rsarm_policy` のページの停止ボタンと Esc は、`foctive_robot_gui` を呼ぶ。
そこが RCM へ SERVO_OFF を送る。方策の実行中でも効く。

### カメラのノードは dataflow を止めない

- `realsense_camera` は、カメラが無くても止まらず、つながるまで何も送らない。`image` は bgr8 + 内部パラメータ
  (形式は `src/python/lib/image_msg.py`)。`REALSENSE_DEPTH=1` で `depth` も出る。
- `realsense_box` は、画像が来ないときも未キャリブのときも `valid = 0` を送って動き続ける (開始バリアも dataflow も塞がない)。

### DCM の CPU 割り当て

`cpu_affinity: [1]` で CAN の制御ループを CPU1 に隔離する (`dataflow_mimic.yaml` と同じ)。理由は
`src/cpp/node/device_control_manager/device_control_manager.md`「リアルタイム設定」。

## 関連文書

- `src/cpp/node/robot_control_manager/README.md` — RCM の約束 (`fixed_motor_state`、`gain_command`、`ff_torque`)
- `lerobot_ws/README.md` — 模倣学習の流れ (記録 → 変換 → 学習 → 実行)
- `docker_ws/xr_control/README.md` — XR の準備と操作
- `docker_ws/docker_isaaclab/README.md` — Isaac Lab のコンテナ
- `scripts/foctive_checker_gui/README.md` — モータの設定に使う GUI
