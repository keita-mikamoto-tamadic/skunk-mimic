# flywheel_sysid

flywheel のホイール軸の SysID 用に、励起と記録を 1 つで行う Dora ノード (FOCTIVE)。
`dataflow_flywheel_sysid.yaml` の dynamic ノードで、RCM を通さず DCM へ直接 `motor_commands` を送る。

**振子のボディをクランプで固定した状態で使う。** 前提と dataflow の起動は `dora_dataflow/dataflow_flywheel_sysid.md`。

## Dora I/O

| 入力 | 型 | 内容 |
|------|----|------|
| `motor_status` | `AxisAct[軸数]` | DCM の 1 ms tick ごとに届く (先頭の軸だけ使う)。**このイベント 1 回が記録の 1 サンプル** |
| `settings_result` | `SettingsResult` | パラメータ読み出しと現在位置設定の応答 |

| 出力 | 型 | 出すとき |
|------|----|----------|
| `motor_commands` | `AxisRef` 1 個 | `motor_status` を受けるたび (記録してから指令を送る) |
| `settings_request` | `SettingsRequest` | 開始前の確認 (`--skip-settings` で省く) |

## 使い方

dataflow を起動した後、別の端末で起動する。

```bash
cd src/python && ROBOT_CONFIG=robot_config/fly_wheel.json \
    uv run flywheel_sysid/flywheel_sysid.py [--step 0.05 --amplitude 0.1 --f1 10]
```

`ROBOT_CONFIG` が無ければ `robot_config/fly_wheel.json` を使う。読むのは先頭の軸の名前と `device_id`、`device.bus.transport`。

### 出力ファイル

既定の保存先は `sysid/flywheel/data/` (`--out-dir`)。フィットは `sysid/flywheel/scripts/sysid_fit.py`。

| ファイル | 中身 |
|----------|------|
| `record_<stamp>.csv` | `t,q1,dq1,cmd1` (1 kHz、`%.7g`)。シム側の `sysid_record.py` と同じ形式 |
| `record_<stamp>_ext.csv` | `t,torque,cur_q`。上の CSV は列が決まっているので、トルクと q 軸電流は別のファイルにする (駆動 / 回生のトルク上限、電源リミットの検証用) |
| `excite_<stamp>.csv` | `t,q_cmd` (`--rate` Hz)。シム側の `sysid_excite.py` と同じ形式で、シムで同じ入力を再生するためのもの。torque モードではヘッダが `t,tau_cmd` になる |
| `record_<stamp>.meta.json` | 引数、パラメータの読み戻し、git の版など |

中断したとき (Ctrl-C、`dora stop`、ガードの発火) は、OFF を送った後に `record_<stamp>_aborted.csv` として保存する
(1 行も記録していなければ保存しない)。終了コードは、正常に終われば 0、中断なら 1。

## 励起

シム側の `docker_ws/docker_isaaclab/src/flywheel_sim/scripts/sysid_excite.py` と同じ信号を再生する。
`--rate` Hz の格子で作り、1 kHz へは値を保持して引き伸ばす (シムの `sysid_record.py` と同じ決まり)。

| モード | 信号 | 送る指令 |
|--------|------|----------|
| `position` (既定) | ±`--step` のステップ + 対数チャープ。振幅は 1/f で絞り、速度が `--speed` を超えないようにする | `POSITION_PD` (インピーダンス)。`ref_val` = 位置、`kp_scale` = `kv_scale` = 1.0 |
| `torque` | 短いパルス (±`--tau-step`、0.15 秒) + 一定振幅 (`--tau-amp`) のチャープ | `POSITION_PD` で `ref_val_2` (τ_FF) だけ。`kp_scale` = `kv_scale` = 0 |

torque モードについて:

- PD の項が消えるので、ファームの台形プロファイル (`accel_limit`) を通らない裸のトルク応答が取れる。
  `cmd1` の列は τ [N·m] になる。
- **ファームの摩擦補償 FF (fcalib) が設定されていると、τ_FF に上乗せされる。未設定の状態で使うこと。**
- パルスは短くしている (長いと車輪が吹け上がる)。
- 振幅を 1/f で絞らない (トルク → 速度の応答が 1/ω で自然に落ちるため)。
- 低い周波数では速度が乗りやすいので、`--f0` の既定を 2 Hz に上げる (position モードは 0.5 Hz)。
- 車輪が回り続けるので、位置のガードは外す (速度のガードが保険)。

## 実行の流れ

1. **最初の `motor_status` を待つ** (サーボは OFF のまま)。fault が立っているか、`silent_ticks` が 0 でなければ中止する。
2. **設定の確認** (サーボ OFF が前提。`--skip-settings` で省く)。
   - `imp_kp` / `imp_kd` / `torq_const` / `gear_ratio` / `rot_dir` / `velocity_limit` / `accel_limit` /
     `trq_out_mx` / `cur_q_mx` を読み出し、meta に残す。
   - **ファームには書き込まない。** position モードでは、`imp_kp` / `imp_kd` が励起の設計の前提
     (`--kp` / `--kd`、シムの PD と同じ値) と合っているかを確かめ、合わなければ中止する。
     設定そのもの (`imp_kp` / `imp_kd` の書き込みと、必要なら EEPROM への保存) は、事前に `foctive_checker_gui`
     (`cd scripts && uv run foctive_checker_gui can0`、`:8780`) で行う。
   - position モードでは、ファームの `velocity_limit` が 16 rad/s 未満なら中止する (黙ってチャープが歪むのを防ぐ)。
   - torque モードでは、`torq_const` が 0 より大きいことだけを確かめる (トルク → 電流の換算に使われる)。
   - クランプした静止位置を q = 0 と定義する (現在位置設定)。励起は 0 で始まり 0 で終わるので、係合のときに跳ばない。
3. **プリロール** (0.5 秒、記録しない)。位置 0 (torque モードは τ = 0) を送って係合し、追従を確かめる。
   position モードでは、終わっても位置が 0 に収束していなければ中止する。
4. **実行。** `motor_status` ごとに「ガード → 記録 → 指令の送信」を行う。
   k 行目の指令がファームに届くのは約 1 tick 後で、シムの「記録してから適用」と同じずれになる。
5. **終了。** 先に OFF を送ってから保存する。FOCTIVE のドライバは問い合わせとして直前のフレームを送り直すので、
   OFF はそのまま保たれる。

### ガード (発火すると中止)

| 条件 | 値 |
|------|----|
| fault が立った | — |
| `silent_ticks` | 50 を超えた。DCM が載せるのは無応答の**累積**回数 (`src/cpp/node/device_control_manager/device_control_manager.md`「通信途絶の判定」) |
| 速度 | 20 rad/s を超えた (チャープの速度上限 15 + 余裕) |
| 位置 (position モードだけ) | 1.0 rad を超えた (指令は ±0.5 以内) |
| `motor_status` の途絶 | 1 秒 |

実行にかかった実時間が期待より 0.05 秒以上長ければ、イベントが欠けた疑いとして警告を出し、meta にも残す
(YAML の `queue_size` を増やすか、ノードの負荷を見直す)。

### ハード無しで確かめる

`transport` が `dummy` のときは `--skip-settings` を付ける (`DummyDriver` は設定の機能を持たない)。
dummy では、位置と速度のガードも自動で無効になる。
