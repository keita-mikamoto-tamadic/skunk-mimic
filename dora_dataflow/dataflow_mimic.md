# dataflow_mimic.yaml / dataflow_mimic_sim.yaml

mimic_v2_5 の通常運転 (ステートマシン経由)。実機版と、その MuJoCo シム版。

| YAML | デバイス側 | 動かす場所 |
|------|------------|------------|
| `dataflow_mimic.yaml` | `device_control_manager` (can0 + can1) + `imu_node` | すべて robot 上。PC はブラウザだけ |
| `dataflow_mimic_sim.yaml` | `mujoco_backend` | すべて PC 上 |

制御側 (`robot_control_manager` + `stabilizer` + 操作入力) は 2 本で同じ。**実機の YAML を変えたら、シム版も揃える**
(入力名、送り元、env)。制御側に差分は作らない。

## ノードの構成 (実機)

```
dualsense_input ──state_command──▶ robot_control_manager ──motor_commands──▶ device_control_manager ⇄ can0 / can1
       │                                │   ▲   ▲                                │        ▲
       │                   state_status │   │   └────────── motor_status ────────┤        └─ raw_imu ── imu_node
       │                                ▼   │ run_command                        │
       └───────── drive_command ─────▶ stabilizer ◀──── motor_status / imu_data ─┘
```

| ノード | 起動 | 周期 | 役割 |
|--------|------|------|------|
| `robot_control_manager` | dora | `motor_status` 駆動 | 状態 (OFF / STOP / READY / RUN) と安全ゲート。`motor_commands` を出すのはここだけ |
| `stabilizer` | dora | `motor_status` 駆動 | RUN の中身 (倒立制御)。`run_command` を RCM へ渡す |
| `device_control_manager` | dora | 3 ms | CAN の送受信。`motor_status` / `imu_data` / `latency` を出す |
| `imu_node` | dora | 3 ms | IMU (シリアル) を読み `raw_imu` を出す |
| `dualsense_input` | 手動 (dynamic) | 約 50 Hz | パッドの操作。`state_command` と `drive_command` を出す |
| `robot_web_gui` | 手動 (dynamic)、今は無効 | 50 ms | ブラウザの操作。`state_command` を出す |

`drive_command` は、300 ms 途絶えると `stabilizer` が 0 として扱う。

## 起動 (実機)

全部 robot 上で行う。PC 側に dora は要らない。前提・運転の手順・トラブルシュートを含む全体は `docs/robot_start.md`。

```bash
bash scripts/pcan_setup.bash can0 can1 keep            # 1) CAN
bash scripts/keep_serial_open.bash                     # 2) 別の端末 (IMU)
bash scripts/dora_rt_damon.bash                        # 3) 別の端末
dora start dora_dataflow/dataflow_mimic.yaml           # 4)
cd src/python && uv run dualsense_input/dualsense_input.py   # 5) 別の端末 (操作入力)
```

5 は dynamic ノードで、attach するまで dataflow は開始バリアで待つ。

表示 (任意。dataflow に依存しない pull 型なので、起動の手順に影響しない):

```bash
# robot
cd src/python && ROBOT_CONFIG=robot_config/mimic_v2_5.json python3 data_viewer.py
# PC
DORA_COORDINATOR_ADDR=<robot-ip> ROBOT_CONFIG=robot_config/mimic_v2_5.json python3 tools/gui/web_monitor.py
```

## 設定ファイルのパス

`robot_config` のパスは、`robot_control_manager` の `ROBOT_CONFIG` (`&robot_config`) の 1 か所に書く。
設定を読む他のノードは `*robot_config` で同じ値を受け取り、各自がファイルを読む。
dora が起動しないもの (dynamic ノード、表示ツール) には、起動するシェルで `ROBOT_CONFIG` を渡す。

## わざとそうしている点

### RCM の watchdog 入力をつながない

v2 のころの dataflow は、RCM の `watchdog` 入力に 30 ms のタイマーをつないでいた。今はつながない。

- `motor_status` が途絶えたときは、moteus 自身の watchdog (100 ms、`kPositionTimeout`) がモータを止める。
  RCM 側の検出は重複になる。
- 配送のゆらぎで誤って発動し、勝手に SERVO_OFF になる害の方が大きかった。

### 操作 GUI を PC に配置しない

`robot_web_gui` は robot 上で動かし、PC はブラウザで `http://<robot-ip>:8766/` を開くだけにする。
robot 側の経路がすべてローカルになる。

PC の daemon へ配置する形 (`_unstable_deploy: machine: pc`) は zenoh 経由になり、問題が多かったのでやめた。

- `state_command` (SERVO_OFF を含む) が数秒届かない。
- daemon の負荷、WARN の大量出力、バージョンを一致させる手間。

### 表示ツールを dataflow に入れない

dynamic ノードは、全部が attach するまで dataflow が開始バリアで待つ。いつも起動するとは限らない `data_viewer` などは
YAML に入れず、pull 型の `data_viewer.py` / `web_monitor.py` で見る。

### `enable_debug_inspection: true`

表示ツールが使う `dora topic echo` のために必要。外さない。

### DCM の CPU 割り当て

`cpu_affinity: [1]` で CAN の制御ループを CPU1 に隔離する (dora が全スレッドに適用する)。
`SCHED_FIFO` は DCM が自分でメインスレッドにだけ付ける。理由は
`src/cpp/node/device_control_manager/device_control_manager.md`「リアルタイム設定」。

## 操作入力の切り替え (dualsense_input ⇄ robot_web_gui)

dora の入力は 1 つの名前に送り元を 1 つしか持てないので、操作入力は 2 つのうち片方だけを有効にする。
今は `dualsense_input` が有効。切り替えるときは、次を必ず揃える。

1. `robot_control_manager` の `state_command:` の送り元。
2. `robot_web_gui` と `dualsense_input` の 2 つのブロックの有効 / 無効。
3. `stabilizer` の `drive_command:` の行。`robot_web_gui` は `drive_command` を出さないので、戻すときはこの行も外す
   (送り元の無い入力は起動時にエラーになる)。

シム版も同じ箇所を持つ。

| | `dualsense_input` | `robot_web_gui` |
|---|---|---|
| 起動 | `cd src/python && uv run dualsense_input/dualsense_input.py` | `cd src/python && ROBOT_CONFIG=robot_config/mimic_v2_5.json uv run robot_web_gui/robot_web_gui.py` |
| 操作する場所 | パッド | `http://<robot-ip>:8766/` (シム版は `http://localhost:8766/`) |
| 出力 | `state_command`、`drive_command` | `state_command` |
| 文書 | `src/python/dualsense_input/dualsense_input.md` | `src/python/robot_web_gui/README.md` |

`dualsense_input` について、dataflow の側から知っておくこと:

- パッドが未接続でも起動し、切断しても落ちない (開始バリアを塞がないため)。
- 切断中は `state_command` を送らない (RCM の状態はそのまま)。`drive_command` は 0 に戻して送り続ける。
- 左スティックの上下が前後 (上が前進)、左右が旋回。右スティックの上下が重心の高さの変化率 (上が上げる)。
  高さは `stabilizer` の posture IK が、倒立点を変えずに hip / knee を動かして作る。
  割り当てと実測の根拠は `scripts/dualsense_monitor/README.md`。
- 状態や IMU の表示は持たない。見たいときは上の表示ツールを使う。

## シム版 (`dataflow_mimic_sim.yaml`)

```
dualsense_input ──state_command──▶ robot_control_manager ──motor_commands──▶ mujoco_backend
       │                                │   ▲   ▲                                │
       │                   state_status │   │   └────────── motor_status ────────┤
       │                                ▼   │ run_command                        │
       └───────── drive_command ─────▶ stabilizer ◀──── motor_status / imu_data ─┘
```

`mujoco_backend` は `device_control_manager` + `imu_node` の代わりで、3 ms の tick で物理を進める。

### 実機との違い

- `mujoco_backend` が `motor_status` と `imu_data` の両方を出す (`imu_node` と `raw_imu` は無い)。
- IMU は `base_link` の site なので、ボディ座標で出る。実機の `device.imu.mount_rpy_deg` は `imu_node` が吸収していて
  下流には出てこないので、`stabilizer` から見える `imu_data` の座標系は実機と同じ。
- DCM の `latency` 出力、`cpu_affinity`、`SCHED_FIFO` は無い。
- モデルは `robot_file/mimic_v2_5/scene.xml`。手書きのファイルで、無限グリッドの床・光源・`base_link` 追従カメラを持ち、
  同じフォルダの `mimic_v2_5.xml` を `<include>` する。`mimic_v2_5.xml` は `robot_file/scripts/mjmodel_converter.py` が
  生成するもので、床を持たない。関節名・actuator 名・keyframe `standing` は、`mujoco_backend` が参照する名前に合わせてある。

### 起動

全部 PC 上で行う。

```bash
dora up                                                                    # 1)
dora start dora_dataflow/dataflow_mimic_sim.yaml                           # 2)
cd src/python && MUJOCO_MODEL=scene.xml uv run mujoco_backend/mujoco_backend.py   # 3) 別の端末
cd src/python && uv run dualsense_input/dualsense_input.py                 # 4) 別の端末
```

- 3 と 4 は dynamic ノード。両方が attach するまで dataflow は開始バリアで待つ (パッドは未接続でもよい)。
- dynamic ノードの env はシェルで渡す。`MUJOCO_VIEWER=1` でビューアが付く。カメラは `base_link` に追従し
  (マウスで回転・ズームできる)、`MUJOCO_TRACK=0` で追従しなくなる。
- 表示 (任意): `cd src/python && ROBOT_CONFIG=robot_config/mimic_v2_5.json python3 data_viewer.py`、
  `python3 tools/gui/web_monitor.py`。

## 関連文書

- `docs/robot_start.md` — 実機の起動の全手順
- `src/cpp/node/robot_control_manager/README.md` — ステートマシンと `watchdog` 入力
- `src/cpp/node/device_control_manager/device_control_manager.md` — CAN の制御ループ
- `robot_config/README.md` — 設定ファイルの形と読み方
