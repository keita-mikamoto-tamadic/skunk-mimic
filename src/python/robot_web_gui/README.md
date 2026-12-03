# robot_web_gui

状態コマンドを送るブラウザ GUI。`state_command` (1 byte) を
robot_control_manager (RCM) に送り、`state_status` で現在状態を表示する。
必ず RCM の状態機械を経由する (motor_commands を直接送る GUI は無い)。

## 起動 (dataflow_mimic.yaml、robot 上の dynamic ノード)

dataflow_mimic.yaml では dualsense_input と排他 (今は robot_web_gui ブロックがコメントアウト)。
使うときは yaml の切り替え手順 (RCM の state_command ソース等) に従うこと。

```bash
# robot
bash scripts/pcan_setup.bash can0 can1 keep
bash scripts/dora_rt_damon.bash
dora start dora_dataflow/dataflow_mimic.yaml
# robot (別ターミナル、dynamic ノード attach)
cd src/python && \
ROBOT_CONFIG=robot_config/mimic_v2_5.json uv run robot_web_gui/robot_web_gui.py
# PC のブラウザで http://<robot-ip>:8766/
```

表示 (motor_status/imu_data) は web_monitor (PC 上):
`DORA_COORDINATOR_ADDR=<robot-ip> ROBOT_CONFIG=robot_config/mimic_v2_5.json python3 tools/gui/web_monitor.py` → :8765

## ボタンと RCM 遷移ガード

| ボタン | StateCommand | 有効条件 (RCM ガードのミラー) |
|---|---|---|
| サーボON | SERVO_ON (3) | OFF のみ |
| 基準姿勢セット | INIT_POSITION_RESET (4) | OFF のみ (ストッパー押し当て後に!) |
| READY | READY (5) | STOP のみ。initial_position へ interpolation_time かけ補間 |
| RUN | RUN (1) | READY + 補間完了のみ |
| STOP | STOP (0) | OFF 以外 |
| サーボOFF | SERVO_OFF (2) | 常時 (緊急停止) |

- 表示は必ず受信した state_status 駆動 (fault / watchdog で
  非同期に OFF へ落ちるため)。
- RUN ゲート: この GUI は `state_status` (1 バイト) だけを見ているため、STOP→READY 遷移からの経過時間
  (interpolation_time + 0.3s) で GUI 側が判定。さらに RCM が黙って拒否するケースに
  備え、受理 (state==RUN) まで毎 tick RUN を再送する (3s でタイムアウト表示)。
- RCM は `rcm_status` (RcmStatus: READY の進捗、コマンドを受理しなかった理由、停止理由) も
  出している。この GUI はまだ購読しておらず、上の時間判定と再送で代用している。

## Dora I/O と HTTP

```
ブラウザ (PC) ──POST /cmd──▶ robot_web_gui (robot) ──state_command──▶ RCM
                                   ▲───────────── state_status ──────┘
```

| 入力 | 型 | 内容 |
|------|----|------|
| `state_status` | `uint8` 1 個 (`State`) | RCM の現在の状態 |
| `imu_data` | `ImuData` | 角度・角速度の数値表示用。最新値を持つだけ |
| `tick` | タイマー (dataflow YAML の配線では 50 ms) | コマンドの送信と RUN の再送 |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `state_command` | `uint8` 1 個 (`StateCommand`) | ボタンが押されたとき (RUN は受理されるまで毎 tick) |

| HTTP | 内容 |
|------|------|
| `GET /status` | 状態、READY の進捗、RUN の再送中か、リンクの生死、IMU、直前のコマンドとエラー。ページが 200 ms ごとに取る |
| `POST /cmd` | `{"cmd": "servo_on" \| "servo_off" \| "stop" \| "ready" \| "run" \| "reset"}`。受け付けない操作は 409 と理由を返す |

## 実装上の決めごと

- **状態は、自分が送ったコマンドから推測しない。** 受信した `state_status` だけで表示する。
  `state_status` が 0.5 秒来なければ、リンク切れとして表示する。
- **送信はメインスレッドだけで行う。** HTTP のスレッドはコマンドをキューに積み、`tick` で取り出して送る。
- **イベントループは時間切れ付きで回す** (`node.next(timeout=0.5)`)。`for event in node` (無期限の待ち) だと、
  daemon が先に落ちるなどしてイベントが二度と来なくなったときに Python へ制御が戻らず、Ctrl-C が効かない。

## 環境変数

- `ROBOT_WEB_GUI_PORT` HTTP ポート (既定 8766)
- `ROBOT_CONFIG` robot_config JSON (必須。robot 名と `motion_task.interpolation_time` を取る。
  相対パスはリポジトリルート基準)
