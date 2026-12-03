# dataflow_flywheel_sysid.yaml

flywheel (リアクションホイール倒立振子) の、ホイール軸だけのシステム同定 (FOCTIVE / can0)。
Isaac Lab のモデルを合わせるためのデータを取る。振子のボディはクランプで固定し、IMU は使わない。

## ノードの構成

```
flywheel_sysid ──motor_commands──▶ device_control_manager ⇄ can0
  (励起 + 記録) ◀──motor_status───┘
```

| ノード | 起動 | 周期 | 役割 |
|--------|------|------|------|
| `flywheel_sysid` | 手動 (dynamic) | `motor_status` 駆動 | 励起の指令を作り、応答を CSV に記録する |
| `device_control_manager` | dora | 1 ms | CAN の送受信 |

`settings_request` / `settings_result` もつないである。`flywheel_sysid` が起動時に、パラメータの読み出しと、
クランプで静止した位置を 0 とする設定に使う。

## 励起と記録

- 励起の信号は、シム側の `docker_ws/docker_isaaclab/src/flywheel_sim/scripts/sysid_excite.py` と同じ
  (±ステップ + 対数チャープ)。PD のゲインは `imp_kp = 30` / `imp_kd = 0.2` を前提にしている。
- ノードはファームのパラメータを書き換えない。起動時にゲインを読み出し、前提と違えば中止する。
  ゲインの設定は、事前に dora の外の GUI で行う (`cd scripts && uv run foctive_checker_gui can0`)。
- 記録は、シム側の `sysid_record.py` と同じ形の CSV (`t,q1,dq1,cmd1`、1 kHz) で、`sysid/flywheel/data/` に保存する。
- フィットはホストで `sysid/flywheel/scripts/sysid_fit.py` を使う (`mujoco.sysid`。isaaclab は要らない)。

ノードの引数と出力ファイルの詳細は `src/python/flywheel_sysid/flywheel_sysid.md`。

## 前提

- **振子のボディをクランプで固定してから実行する。**
- can0 が UP していること (`bash scripts/can_setup.bash`)。
- ハードなしで確かめるときは、`robot_config/fly_wheel.json` の `device.bus.transport` を `"dummy"` にし、
  ノードに `--skip-settings` を付ける。

## 起動

```bash
dora start dora_dataflow/dataflow_flywheel_sysid.yaml
# 別の端末
cd src/python && ROBOT_CONFIG=robot_config/fly_wheel.json uv run flywheel_sysid/flywheel_sysid.py
```

- ノードは励起が終わると OFF を送って自分で終了する。DCM はその後も最後の指令 (OFF) を送り続ける。
- dataflow は `dora stop` で止める。
- 表示 (任意。pull 型なので、いつ起動・終了してもよい):
  `ROBOT_CONFIG=robot_config/fly_wheel.json python3 src/python/data_viewer.py`

## わざとそうしている点

### RCM を通さない

`flywheel_sysid` が `motor_commands` を DCM へ直接送る。この dataflow を作ったときの理由は次の 2 つ。

- FOCTIVE では RCM の STOP が OFF になり、ステートマシンの意味が薄い。
- READY の `initial_position` への補間が、「今の位置 (クランプで静止した姿勢) から励起を始める」ことと両立しない。

今の RCM には、FOCTIVE で STOP の保持を RCM が作る設定 (`device.motor.fixed_motor_state`) がある。
`fly_wheel.json` はこれを指定していない。

### `motor_status` のキューを深くする (`queue_size: 2000`)

1 kHz の `motor_status` を取りこぼすと、記録の時間軸が狂う。Python の GC で受信が止まるあいだの分を溜められるようにしている。

## 関連文書

- `src/cpp/node/device_control_manager/device_control_manager.md` — 設定要求の口
- `scripts/foctive_checker_gui/README.md` — ゲインの設定に使う GUI
