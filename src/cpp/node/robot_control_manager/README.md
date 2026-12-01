# robot_control_manager

ロボットのライフサイクル (OFF / STOP / READY / RUN) と安全ゲートを担う Dora ノード。
**`motor_commands` を出す唯一のノード**で、制御則もロボット固有の知識も持たない。

- ロボットの違い (軸数、車輪の有無、モータの種類) は `robot_config` で吸収する。
- タスクの違い (バランス制御、SysID、アームの IK …) は `run_command` を出すノードで吸収する。
  RUN の中身の差し替えは dataflow YAML の配線で行う。

## ステートマシン

```
OFF ──SERVO_ON──▶ STOP ──READY──▶ READY ──RUN──▶ RUN
 ▲                 ▲                               │
 │                 └──────────STOP──────────────────┘
 └──────────────────SERVO_OFF───────────────────────┘
```

| コマンド | 受理する状態 | 動作 |
|----------|--------------|------|
| SERVO_ON | OFF | → STOP |
| SERVO_OFF | すべて | → OFF (全軸 OFF) |
| STOP | OFF 以外 | → STOP |
| READY | STOP | → READY (`initial_position` へ移動) |
| RUN | READY (移動完了後) | → RUN |
| INIT_POSITION_RESET | OFF | エンコーダ位置を `ResetLimit()` にセット |

受理しなかったコマンドは状態を変えず、理由を `rcm_status` に出す (後述)。
遷移の可否は RCM だけが決めるので、GUI 側でガードを複製する必要はない。

RCM が自分で指令を作る場面 (STOP の保持、READY の移動) の作り方は 2 通りあり、
`robot_config` の `rcm_motor_state` で決まる。

| | 未指定 (既定。mimic / moteus) | 指定あり (rsarm / FOCTIVE `"PURE_IMPEDANCE"`) |
|---|---|---|
| 考え方 | モータ側のプロファイルに任せる | RCM が軌道を持つ |
| STOP | `MotorState::STOP` (ドライバの保持) | 入った瞬間の位置をその MotorState で保持。OFF から: 次に届いた実測位置、READY / RUN から: 直前の指令位置。ゲインは直前のまま |
| READY | `POSITION` で線形補間。`ready_hold` のある軸 (車輪) は補間せずその指令を出す | 保持中の指令位置から最小ジャーク軌道。`ref_val_1` に軌道の速度 |
| RUN | `run_command` をそのまま通す (MotorState は問わない。OFF / SET_POSITION の軸だけ無視) | その MotorState の `run_command` だけを通す |
| FF トルク | 使わない | RCM が指令を作る間、`ff_torque` 入力を `ref_val_2` に入れる |

FOCTIVE は制御モード間の直接遷移を無視する (モードは変えないまま新しいフレームの値を取り込む) ので、
STOP / READY / RUN を 1 つの MotorState に揃える必要がある。`protocol: foctive` では `rcm_motor_state` が必須。

READY の所要時間はどちらも実時間で `interpolation_time` (DCM の tick に依存しない)。
移動が終わるまで RUN は受理しない。

### ゲイン (kp / kd scale)

`robot_config` の `kp_scale` / `kd_scale` は**既定値**で、実行中に上書きできる。

| 場面 | 使うゲイン |
|------|------------|
| SERVO_ON 直後の STOP | 既定値 (サーボを入れ直すたびに既定値に戻る) |
| READY | 既定値 (`ready_hold` のある軸はその値)。READY に入ると既定値に戻る |
| RUN (最初の `run_command` が届くまで) | READY で使っていた値 |
| RUN (パススルー中) | `run_command` の `kp_scale` / `kv_scale` |
| READY / RUN から入った STOP | そのとき出していた値を引き継ぐ (硬さが跳ねない) |

RCM が指令を作っている間のゲインは `gain_command` 入力 (AxisGain[]) で変えられる。

- 受け付けるのは STOP、READY の移動完了後、RUN で最初の `run_command` が届くまで。
  OFF と READY の移動中は受け付けない (`rcm_status.flags` の `kGainCommandRejected`)。
- RUN でパススルー中は `run_command` のゲインが出るので効かない (拒否表示も立てない)。
  RUN 中にゲインを変えたいときは `run_command` を出すノードが変える。同じ設定を両方に配ればよい。
- 値は 0 以上 2.0 以下。NaN のフィールドは変えない。範囲外の値を含むフレームは全体を受け付けない。
- 変えても位置指令は動かない。

## RUN — 外部からの制御注入

RCM は RUN の中身を持たない。外部ノードが送る `run_command` (AxisRef[]) を
`motor_commands` として出す。

```
[外部コントローラ]                [RCM]                    [DCM / シミュレータ]
      │── run_command (AxisRef[]) ─▶│                              │
      │◀── state_status ───────────│                              │
      │                            │── motor_commands (AxisRef[]) ─▶│
      │                            │◀── motor_status (AxisAct[]) ──│
```

- 通すのは **その RUN に入ってから届いた `run_command` だけ**。届くまでは READY の最終姿勢を出し続ける
  (RUN 以外で届いたものは捨てる。前回の RUN の指令が次の RUN の頭で流れることはない)。
- AxisRef の全フィールドを通す (`motor_state`, `ref_val`, `ref_val_1`, `ref_val_2`, `kp_scale`, `kv_scale`)。
- `velocity_limit` / `accel_limit` / `torque_limit` は config の値を上限としてクランプ (NaN は config の値)。
- 届かない tick は最後に通したものを出し続ける。`run_command_timeout` を設定すると、途絶えたら STOP へ落とす。
- RUN → STOP ではゲインを引き継ぐ (速度参照・FF トルクは引き継がない)。上の「ゲイン」を参照。

`rcm_motor_state` 指定時は、PURE_IMPEDANCE にモータ側のプロファイルが無く、FOCTIVE には速度・トルクのリミットも
届かないため、RCM が次を確かめる。1 軸でも満たさなければフレームごと捨てる。

- `motor_state` が `rcm_motor_state` と同じで、値が有限、ゲインが負でない。
- その RUN で最初に通すフレームの位置が、保持中の指令位置から 0.05 rad 以内。
  **`run_command` を出すノードは、RUN に入ったら RCM の `motor_commands` の位置から始めること。**
- 通すときに位置を `mech_lim_min` / `mech_lim_max` に、`ref_val_2` を ±`torque_limit` に収める。

### motor_status 駆動

システムの周期クロックは DCM (またはシミュレータ) の tick だけ。RCM と外部コントローラは tick を持たず、
`motor_status` の到着で動く。`run_command` は届いたら保持するだけで、次の `motor_status` で出す
(コントローラの出力は通常 1 tick 後に DCM へ届く)。

### 外部コントローラの例

| ノード | 用途 | dataflow |
|--------|------|----------|
| `stabilizer` | mimic のバランス制御 | `dataflow_mimic.yaml`, `dataflow_mimic_sim.yaml` |
| `rsarm_controller` | RSARM の TCP テレオペ (キー / XR / 方策) と debug / サイン波 | `dataflow_rsarm*.yaml` |

`rsarm_controller` は `rcm_motor_state` 指定時の使い方の実例になっている。

- `state_status` で RCM の状態を追い、`run_command` は RUN の間だけ出す。自分では状態を持たない。
- RCM の `motor_commands` も受け、RUN に入った瞬間の指令位置とゲインから始める (上の 0.05 rad の条件と、
  硬さを跳ねさせないため)。
- 重力補償は `ff_torque` として常に出す (RUN 以外では RCM の指令位置で計算)。RUN 中は `run_command` の
  `ref_val_2` に自分で入れる。
- 操作パネル (`foctive_robot_gui`) の `gain_command` は RCM と `rsarm_controller` の両方に配線してある
  (STOP / READY 中は RCM、RUN 中は `rsarm_controller` が使う)。
- 状態の操作 (`state_command`) は `foctive_robot_gui` が RCM へ直接送る。操作する人のいないシミュレーション
  (`dataflow_rsarm*_isaac.yaml`) では `src/python/auto_run` が `rcm_status` を見て SERVO_ON → READY → RUN を進める。

## 安全機構

1. **フォルト検出** — `robot_config` の `protocol` で判定を選ぶ (`lib/fault_evaluator.hpp`)。
   moteus: フォルトコード 32–48 と通信途絶 (255) で OFF、警告 (96–103) は継続。
   foctive: alarm が 0 以外なら OFF。
2. **Limit クランプ** — 上記のとおり。
3. **ウォッチドッグ** — `watchdog` タイマ入力を配線すると、その周期で `motor_status` の到着を確かめ、
   途絶えていたら SERVO_OFF にする。配線は任意 (`dataflow_mimic.yaml` は配線していない。YAML のコメント参照)。
4. **`run_command` の途絶** — `run_command_timeout` (既定は無効)。
5. **入力サイズの確認** — `motor_status` / `run_command` / `ff_torque` / `gain_command` は軸数ぶんのサイズと一致しなければ捨てる
   (軸数の違う相手と繋がったときに、ゼロ埋めの値で動かないように)。
6. **起動時の config 検証** — 満たさなければ起動しない。検証は dora に繋ぐ前に行うので、dataflow の起動が
   失敗する (他のノードが `robot_info` を待ち続ける状態にならない)。形そのものの検証 (セクションが無い・
   知らないキー・型) は `robot_config.cpp` が行う。以下は RCM の前提:
   - 既定方式で READY 補間する軸の `velocity_limit` / `accel_limit` が NaN (車輪に `ready_hold` を書き忘れた config)。
   - `protocol: foctive` で `rcm_motor_state` が無い / `moteus` で指定している。
   - `rcm_motor_state` 指定時に、`mech_lim_min < mech_lim_max` でない、または `initial_position` がその範囲の外。

**トルクリミット** (`|torque| >= torque_limit` が 100 tick 連続) は現状、発生の記録 (`rcm_status.trip_mask`) が主で、
止め方は未決。既定方式では STOP / READY 中だけ該当軸を OFF にする (RUN 中は `run_command` が指令を上書きするので
止まらない)。`rcm_motor_state` 指定時はどの状態でも OFF にしない。

## robot_config のキー (RCM が使うもの)

RCM の持ち分は `lifecycle` セクション (トップレベルと、各軸の中)。形の全体は `robot_config/README.md`。

| キー | 場所 | 既定 | 意味 |
|------|------|------|------|
| `interpolation_time` | `lifecycle` | 必須 | READY の所要時間 [s] |
| `rcm_motor_state` | `lifecycle` | 未指定 | 上の表。指定できるのは `"PURE_IMPEDANCE"` |
| `run_command_timeout` | `lifecycle` | `0.0` (無効) | RUN でパススルー中に `run_command` がこの秒数途絶えたら STOP |
| `protocol` | `device` | 必須 | 持ち主は DCM。RCM は `rcm_motor_state` との組み合わせの検証とフォルトの読み方に使う |
| `initial_position` | 軸の `lifecycle` | 必須 | READY の目標 |
| `kp_scale` / `kd_scale` | 軸の `lifecycle` | 1.0 / 1.0 | RCM が指令を作る間 (STOP、READY) のゲインの**既定値**。`gain_command` で上書きでき、RUN 中は `run_command` の値が通る |
| `velocity_limit` / `accel_limit` / `torque_limit` | 軸の `lifecycle` | 必須 | 既定値かつ上限。RUN 中は `run_command` で下げられる |
| `ready_hold` | 軸の `lifecycle` | 未指定 | `{"motor_state","kp_scale","kd_scale"}`。READY で補間せずこの指令 (`ref_val` 0) を出す。`motor_state` は `"VELOCITY"` のみ (mimic の車輪) |
| `mech_lim_min` / `mech_lim_max` | 軸の `lifecycle` | 必須 | `rcm_motor_state` 指定時、RUN の位置指令をこの範囲に収める |

## Dora I/O

| 方向 | ID | 型 | 説明 |
|------|----|----|------|
| 入力 | `state_command` | uint8 (StateCommand) | ステート遷移指示 |
| 入力 | `motor_status` | AxisAct[] | 各軸の実測値 — **制御ループのトリガー** |
| 入力 | `run_command` | AxisRef[] | RUN 中の指令 (外部注入) |
| 入力 | `ff_torque` | AxisFeedforward[] | 任意。`rcm_motor_state` 指定時の FF トルク (重力補償など) |
| 入力 | `gain_command` | AxisGain[] | 任意。RCM が指令を作る間のゲインを変える (上の「ゲイン」) |
| 入力 | `watchdog` | dora timer | 任意。`motor_status` 途絶の検出周期 |
| 入力 | `robot_info_tick` | dora timer (1000 ms) | `robot_info` を出し直す周期 |
| 出力 | `robot_info` | UTF-8 の JSON (UInt8 の配列) | 設定 (`robot_config` に既定値を埋めたもの)。起動直後と `robot_info_tick` ごと。他の全ノードがここから設定を受け取る (下の「設定を配る」) |
| 出力 | `motor_commands` | AxisRef[] | DCM へ送る最終コマンド |
| 出力 | `state_status` | uint8 (State) | 現在のステート (変化時 + 約 10 Hz) |
| 出力 | `rcm_status` | RcmStatus (24 B) | 状態の詳細 (変化時 + 約 20 Hz) |

`rcm_status` (`src/data_format/command_data.json` の `RcmStatus`):

| フィールド | 内容 |
|------------|------|
| `state`, `ready_done`, `progress` | 状態、READY の移動完了 (RUN を受理できる)、進捗 0..1 |
| `reject`, `reject_cmd`, `reject_count` | 直近に受理しなかったコマンドと理由 (`RcmReject`)、累計 |
| `cause`, `fault_axis`, `fault_code` | RCM が自分で状態を変えた理由 (`RcmCause`: フォルト / `motor_status` 途絶 / `run_command` 途絶) |
| `trip_mask` | トルクリミットに連続で当たった軸 (SERVO_ON まで残る) |
| `flags` | `rcm_flag`: パススルー中 / `ff_torque` が届いている / 直近の `run_command` を通さなかった / 保持位置を待っている / 直近の `gain_command` を受け付けなかった |

`ff_torque` を出すノードは、RCM の `motor_commands` の指令位置から計算する (サーボ OFF の間は実測位置から)。
RCM は ±`torque_limit` でクランプし、途絶えたら最後の値を使い続ける (止まって保持している間はそれが正しい値)。
RUN でパススルー中は足さない (`run_command` が自分で `ref_val_2` を持つ)。

## 設定を配る (`robot_info`)

`robot_config` のファイルを読むのは RCM だけ (環境変数 `ROBOT_CONFIG`、必須)。シミュレーションでも実機でも
必ずいるノードが RCM だけなので、配る役を持つ。

- 読み込みと検証は `init_dora_node()` の前に行う。不正なら終了コード 1 で終わり、dataflow は Failed になる。
- 既定値を埋めた JSON 全体 (`robot_config::Normalize` の結果) を `robot_info` として、起動直後と 1 秒ごと
  (`robot_info_tick`) に出す。dora には後から繋いだ相手へ最後の値を渡す仕組みが無く、dataflow の外のツール
  (`data_viewer.py` / `web_monitor.py`) も読むので、定期的に出し直す。
- 他のノードは最初の 1 通を受け取ってから動き始める (受け取り方は `robot_config/README.md` の「配り方」)。
  RCM は自分で読んだ設定で動くので、`robot_info` を出すこと以外に RCM の動作は変わらない。

## 起動シーケンス

1. RCM が `robot_info` を出す。DCM はそれを受け取ってから CAN を開き、以後 tick ごとに `motor_status` を出す
   (RCM の状態やコントローラによらない)。
2. SERVO_ON: 既定方式はすぐに STOP の指令を出す。`rcm_motor_state` 指定時は指令を OFF のままにし、
   次に届いた `motor_status` の実測位置を保持位置にしてからサーボを入れる
   (`motor_status` を一度も受けていない、またはフォルト中なら受理しない)。
3. READY → 移動完了 (`rcm_status.ready_done`) → RUN。
4. RUN: コントローラは `state_status` で RUN を知り、`run_command` を出し始める。

## ビルドとテスト

```bash
cd src/cpp && mkdir -p build && cd build && cmake .. && make
```

- ノード: `src/cpp/node/robot_control_manager/build/robot_control_manager`
- テスト: `src/cpp/node/robot_control_manager/build/robot_control_manager_test` (dora 非依存、手動実行)

`robot_control_manager_test` は `RobotControlManager` クラスを `main.cpp` と同じ順序で駆動する。

- **設定の読み取り**: 4 本の `robot_config` を読んだ結果 (`RobotConfig` の全フィールド) を
  `testdata/<robot>.config.golden.txt` と突き合わせる。JSON の形やパーサを変えて、読んだ結果が変わると落ちる。
- **mimic (既定方式)**: 実物の `mimic_v2_5.json` / `mimic_v2.json` で一連の操作を再生し、出力の `motor_commands` を
  `testdata/*.golden.txt` と突き合わせる。RCM を変更して mimic の指令が変わると落ちる。
  意図した変更なら差分を確認してから `--update` で記録し直す。
- **rsarm (`rcm_motor_state` 指定)**: `rsarm_v0.json` で保持位置の固定、最小ジャーク READY、`run_command` の検証、
  `ff_torque`、途絶タイムアウトなどを個別に確かめる。
- **`gain_command`**: 両方の方式で、受け付ける状態・範囲・既定値に戻るタイミングを確かめる。

クラスが通らない部分 (`main.cpp` の dora 接続) は、MuJoCo のヘッドレス実行 (`.claude/memory/mujoco_headless_test.md`) や
`transport: dummy` の config で確かめる。
