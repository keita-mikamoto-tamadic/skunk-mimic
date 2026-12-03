# foctive_robot_gui

RSARM の操作パネル (ブラウザ GUI、既定のポート 8790) の Dora ノード。

状態 (OFF / STOP / READY / RUN) は `robot_control_manager` (RCM) が持ち、RUN の動き方
(テレオペ / debug / debug-sin と重力補償) は `rsarm_controller` が持つ。
**このノードは操作を送り、状態を表示するだけ。** 指令値は一切作らず、操作を受け付けるかどうかも決めない。

```
ブラウザ ──HTTP──▶ foctive_robot_gui ──state_command──▶ robot_control_manager ──motor_commands──▶ DCM
                          ├──gain_command───▶ robot_control_manager (STOP / READY 中のゲイン)
                          │                └▶ rsarm_controller      (RUN 中のゲイン)
                          └──arm_command────▶ rsarm_controller      (mode / debug 目標 / サイン波 / 重力補償の倍率)
                          ▲── rcm_status / motor_commands ── robot_control_manager
                          ▲── arm_status ── rsarm_controller
                          ▲── motor_status ── DCM
```

## Dora I/O

| 入力 | 型 | 送り元 | 内容 |
|------|----|--------|------|
| `rcm_status` | `RcmStatus` | RCM | 状態、READY の進捗、受理しなかった理由、停止の理由 |
| `motor_commands` | `AxisRef[軸数]` | RCM | 送信中の指令位置とゲイン |
| `arm_status` | `ArmStatus` | `rsarm_controller` | mode、debug 目標、重力補償トルク |
| `motor_status` | `AxisAct[軸数]` | DCM | 実測 |

| 出力 | 型 | 送り先 |
|------|----|--------|
| `state_command` | `uint8` 1 個 (`StateCommand`) | RCM |
| `gain_command` | `AxisGain[軸数]` | RCM と `rsarm_controller` の両方 |
| `arm_command` | `ArmCommand` | `rsarm_controller` |

## 操作

| HTTP | 送るもの | 内容 |
|------|----------|------|
| `POST /cmd` `{"cmd": ...}` | `state_command` | `servo_off` (緊急、常時) / `servo_on` (OFF) / `ready` (STOP: 初期姿勢へ) / `run` (READY 完了後) / `stop` (OFF 以外、その場で保持) |
| `POST /gain` `{axis, kp, kd}` | `gain_command` | kp / kd scale (0〜2)。STOP、READY 完了後、RUN で効く。READY の開始とサーボ ON で既定値に戻る |
| `POST /mode` `{mode}` | `arm_command` | `run` / `debug` / `sin` (RUN 以外で切り替える) |
| `POST /debug` `{axis, pos, torq, time}` | `arm_command` | debug 目標 (位置 / FF トルク / 所要時間) |
| `POST /sin` `{on, axis, pos, period}` | `arm_command` | サイン波の開始・停止 |
| `POST /grav` `{scale}` | `arm_command` | 重力補償の倍率 |
| `GET /status` | — | 表示用の状態 |

`axis` は軸の番号か `"all"`。数値を省いた欄は「変更しない」(NaN) として送る。

## 設計上の決めごと

- **遷移の条件を持たない。** 状態の操作を受理するかは RCM が決め、受理しなかった理由は `rcm_status` で返る。
  RUN の動き方の操作は `rsarm_controller` が決める。このノードが見るのは、入力として成り立つか (範囲など) だけで、
  成り立たない値は 409 と理由を返す。
- **緊急停止 (全軸サーボ OFF) を出すのはこのノードだけ。** 他のページ (`rsarm_web_input`、`rsarm_policy`) の
  停止ボタンと Esc キーも、このノードの `POST /cmd {"cmd": "servo_off"}` を呼ぶ (`lib/webgui` の `gui.estopOn`)。
  停止が届かなかったことを呼んだ側が表示できるよう、別ポートのページから応答を読めるようにしてある (`Handler.cors`)。
- **robot_config から読むのは、表示に使う静的な値だけ** (ロボット名、軸の名前・可動範囲・初期姿勢、READY の所要時間)。
- **ゲインは設定を解釈しない。** RCM が送っている指令 (`motor_commands`) の値を出す。
  サーボ OFF の軸には指令が無いので、ゲインの欄は空になる。
- **操作は、どのイベントが来てもすぐ送る。** `motor_status` が DCM の周期で届くので、専用の tick は要らない。
  送信はメインスレッドだけで行う (HTTP のスレッドはキューに積む)。
- `rcm_status` / `arm_status` / `motor_status` / `motor_commands` は、0.5 秒来なければ切れたものとして表示する。

## 環境変数

| 環境変数 | 内容 |
|----------|------|
| `FOCTIVE_ROBOT_GUI_PORT` | HTTP ポート (既定 8790) |
| `ROBOT_CONFIG` | robot_config の JSON (必須。相対パスはリポジトリルート基準) |
