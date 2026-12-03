# auto_run

操作する人も GUI も無い dataflow で、RCM を RUN まで進める Dora ノード。

```
auto_run ──state_command──▶ robot_control_manager
         ◀── rcm_status ───┘
```

シミュレータ (`isaac_sim`) を相手にした dataflow (`dataflow_rsarm*_isaac.yaml`) で使う。
**実機では人が操作パネル (`foctive_robot_gui` など) から進めること。**

## Dora I/O

| 入力 | 型 | 内容 |
|------|----|------|
| `rcm_status` | `RcmStatus` | RCM の状態、READY の進捗、受理しなかった理由、停止の理由 |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `state_command` | `uint8` 1 個 (`StateCommand`) | 次の状態へ進めるとき |

dora の入力は 1 つの名前に 1 つのソースなので、`state_command` を出す操作パネルとは同時に配線できない。

```yaml
- id: auto_run
  path: ../src/python/run_node.bash
  args: auto_run/auto_run.py
  inputs:
    rcm_status: robot_control_manager/rcm_status
  outputs:
    - state_command
```

## 動作

`rcm_status` を見て、SERVO_ON → READY → RUN を順に送る。

| RCM の状態 | 送るもの |
|------------|----------|
| OFF | SERVO_ON |
| STOP | READY (保持位置が決まるまでは送らない) |
| READY | RUN (初期姿勢への移動が終わるまでは送らない) |
| RUN | 何もしない |

- **待ち時間では進めない。** RCM が実際にその状態になったこと (保持位置が決まった、初期姿勢への移動が終わった) を
  `rcm_status` で確かめてから次を送る。
- 送ったコマンドを RCM が受理しなかったときは、`AUTO_RUN_RETRY` 秒おいて同じコマンドを送り直す。
- **RUN に着いた後は入れ直さない。** フォルトなどで RCM が OFF / STOP に落ちても、理由をログに出すだけで、
  以後は見ているだけになる。

## 環境変数

| 環境変数 | 内容 |
|----------|------|
| `AUTO_RUN_RETRY` | 同じコマンドを送り直す間隔 [s] (既定 1.0) |
