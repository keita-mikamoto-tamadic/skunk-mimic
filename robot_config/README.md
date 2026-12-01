# robot_config

ロボット 1 台分の設定。1 ファイル = 1 ロボットで、中は **持ち主ごとのセクション** に区切ってある。
ファイルを読むのは `robot_control_manager` (RCM) だけで、他のノードは RCM が配る `robot_info` を受け取る
(配り方は下の「配り方」)。

| ファイル | ロボット |
|---|---|
| `mimic_v2_5.json` | mimic_v2_5 (現行の車輪付き二脚。moteus、CAN 2 本) |
| `mimic_v2.json` | mimic_v2 (旧機体。MuJoCo の既定モデル用に残している) |
| `rsarm_v0.json` | RSARM (4 軸アーム。FOCTIVE) |
| `fly_wheel.json` | flywheel (リアクションホイール倒立振子の SysID 用) |

## 形

```json
{
  "robot_name": "rsarm_v0",
  "device":     {"transport": "socketcan", "protocol": "foctive", "comm_ch": ["can0"]},
  "lifecycle":  {"interpolation_time": 3.0, "rcm_motor_state": "PURE_IMPEDANCE", "run_command_timeout": 0.1},
  "controller": {"model_urdf": "robot_file/rsarm_v0/rsarm.urdf", "grav_scale": 0.8, "keepout_boxes": [...]},
  "imu":        {"mount_rpy_deg": [180.0, 0.0, 0.0]},
  "perception": {"realsense": {...}},
  "axes": [
    {"name": "shoulder_pitch",
     "device":    {"device_id": 1, "comm_ch": 0, "motdir": 1},
     "lifecycle": {"initial_position": -0.051, "mech_lim_max": 1.745329, "mech_lim_min": -2.356194,
                   "velocity_limit": 20.0, "accel_limit": 500.0, "torque_limit": 5.0,
                   "kp_scale": 0.8, "kd_scale": 0.8}}
  ]
}
```

軸は `axes` の配列で、**並びが軸の番号** (`motor_commands` / `motor_status` の並び)。`index` や `axis_count` は書かない。
軸の中も同じ持ち主で分ける。

## セクションとキー

「必須」以外は省略できる (既定値は表のとおり)。パスはリポジトリルートからの相対。

### 共有 (全員が読む)

| キー | | 内容 |
|---|---|---|
| `robot_name` | 必須 | ロボットの名前 (ログ・画面の表示) |
| `axes[].name` | 必須 | 軸の名前。重複不可。MJCF / URDF の駆動 joint 名と同じにする約束 |

### `device` — device_control_manager とドライバ

どのハードをどう駆動するかなので、**3 つとも必須** (省略したら moteus / can0 になる、という読み方をしない)。

| キー | | 内容 |
|---|---|---|
| `device.transport` | 必須 | `"socketcan"` / `"dummy"` (ハードなし) |
| `device.protocol` | 必須 | `"moteus"` / `"foctive"` |
| `device.comm_ch` | 必須 | SocketCAN の netdev 名の配列 (例 `["can0", "can1"]`)。重複不可 |
| `axes[].device.device_id` | 必須 | モータの ID。チャンネルをまたいでも重複不可 |
| `axes[].device.motdir` | 必須 | 回転方向 (`1` / `-1`) |
| `axes[].device.comm_ch` | 既定 `0` | `device.comm_ch` の何番目のバスにいるか |

### `lifecycle` — robot_control_manager

| キー | | 内容 |
|---|---|---|
| `lifecycle.interpolation_time` | 必須 | READY (初期姿勢への移動) の時間 [s] |
| `lifecycle.rcm_motor_state` | 省略可 | RCM が自分で作る指令 (STOP の保持・READY の移動) の MotorState の名前。省略 = モータ側のプロファイルに任せる (moteus)。FOCTIVE では必須 (例 `"PURE_IMPEDANCE"`) |
| `lifecycle.run_command_timeout` | 既定 `0` | RUN 中に `run_command` がこの秒数途絶えたら STOP へ落とす。`0` = 無効 |
| `axes[].lifecycle.initial_position` | 必須 | READY の目標姿勢 [rad] |
| `axes[].lifecycle.mech_lim_max` / `mech_lim_min` | 必須 | 機械的な可動範囲 [rad] (ストッパー角) |
| `axes[].lifecycle.reset_at` | 既定 `"min"` | ゼロ点セットで押し当てる側 (`"max"` / `"min"`) |
| `axes[].lifecycle.velocity_limit` / `accel_limit` | 必須 | 数値、または `"nan"` (リミットなし。車輪など) |
| `axes[].lifecycle.torque_limit` | 必須 | [Nm] |
| `axes[].lifecycle.kp_scale` / `kd_scale` | 既定 `1.0` | RCM が作る指令のゲインの既定値 (実行時に `gain_command` で上書きできる) |
| `axes[].lifecycle.ready_hold` | 省略可 | `{"motor_state", "kp_scale", "kd_scale"}`。READY でこの軸を補間せず、この指令で保持する (連続回転する車輪用) |

リミットとゲインは **既定値 (リミットは上限)** で、RUN 中は `run_command` の値が使われる。

### `controller` — RUN の中身を作るノード (stabilizer / rsarm_controller)

| キー | | 内容 |
|---|---|---|
| `controller.name` | 既定 `"angle_pid"` | stabilizer の制御則 (`angle_pid` / `lqr` …) |
| `controller.model_mjcf` | 既定 `""` | MuJoCo モデル。stabilizer の姿勢 IK が読む。空なら IK 無効 |
| `controller.model_urdf` | 既定 `""` | URDF。rsarm_controller の IK・重力補償が読む |
| `controller.grav_scale` | 既定 `0` | 重力補償トルクの倍率の初期値 (GUI で変更可) |
| `controller.keepout_boxes` | 既定 `[]` | `{"name", "center": [x,y,z], "size": [x,y,z]}`。肘を入れない直方体 |

### `imu` — imu_node

| キー | | 内容 |
|---|---|---|
| `imu.mount_rpy_deg` | 既定 `[0,0,0]` | IMU の取り付け回転 RPY [deg] |

### `perception` — カメラなどの認識ノード

C++ は読まない (中身を検証せず、そのまま配る)。今あるのは `perception.realsense`
(`cube_config` / `calib_points` / `extrinsic`。`src/python/realsense_box` が読む)。

## 持ち主以外が読んでいる値

区切りは「誰が決める値か」で、読むのを禁じてはいない。今ある越境:

| 読む側 | 読んでいる値 | 用途 |
|---|---|---|
| RCM | `device.protocol` | `rcm_motor_state` との組み合わせの検証 (FOCTIVE は必須、moteus は不可)、フォルトの読み方 |
| stabilizer | 軸の `initial_position`、リミット | hip / knee の基準姿勢、`run_command` に載せるリミット |
| rsarm_controller | `lifecycle.interpolation_time`、軸の `initial_position`、可動範囲、リミット、`kp_scale` / `kd_scale` | 自前の軌道生成、関節範囲、RUN 開始時のゲイン |
| GUI (`foctive_robot_gui` / `robot_web_gui`) | 軸の名前、可動範囲、既定ゲイン、`interpolation_time` | 表示 |
| `mjmodel_converter.py` / `com_comp.py` | 軸の名前と並び、`initial_position`、`torque_limit` | MJCF の生成 (dataflow の外。ファイルを直接読む) |

## 検証

読むのは `src/cpp/lib/robot_config.cpp` の 1 か所 (Python に写しは無い)。

- `device` / `lifecycle` / `axes`、軸ごとの `device` / `lifecycle` が無いファイルは **エラー**。セクションで区切る前の
  古い形のファイルを、黙って既定値で読むことはしない。
- `perception` 以外のセクションの **知らないキーはエラー** (綴り違いに気づける)。型の違う値もエラー。
- 既定値は `robot_config::Normalize` だけが持つ。JSON のまま埋めるので、`"nan"` は文字列のまま残る。

キーを足すとき: `robot_config.{hpp,cpp}` (構造体、`NormalizeDom` の許可リストと既定値、`FromNormalized`)、
この README、`robot_control_manager_test` の `DumpConfig` (記録は `--update` で取り直す)。

確認:

```bash
src/cpp/node/robot_control_manager/build/robot_control_manager_test    # 4 本を読んだ結果が記録と一致するか
cd src/cpp/lib && g++ -std=c++20 robot_config_test.cpp robot_config.cpp -o robot_config_test && ./robot_config_test
```

## 配り方

`ROBOT_CONFIG` (必須。既定のファイルは無い) を読むのは RCM だけ。RCM は dora に繋ぐ前に読み込みと検証を済ませ
(不正なら dataflow の起動が失敗する)、既定値を埋めた JSON 全体を `robot_info` (UTF-8 の JSON を UInt8 の配列で)
として起動直後と 1 秒ごとに出す。他のノードは yaml で `robot_info: robot_control_manager/robot_info` を繋ぎ、
最初の 1 通を受け取ってから動き始める (2 通目以降は使わない。設定は起動中に変わらない)。

| | 受け取り方 |
|---|---|
| C++ のノード | `init_dora_node()` の後に `ReceiveRobotConfig(node, "<名前>")` (`src/cpp/lib/robot_info.hpp`)。中で同じパーサ (`robot_config::Parse`) に通す |
| Python のノード | `Node()` の後に `robot_info.wait(node, "<名前>")` (`src/python/lib/robot_info.py`)。dict から必要な値を取るだけ (既定値は埋まっている。検証も既定値も Python 側には書かない) |
| 止まってはいけない GUI (`foctive_robot_gui` / `robot_web_gui`) | ループの中で受け取る。届くまで `/status` は 503、`/cmd` (緊急停止を含む) は通す |
| dataflow の外から覗くツール (`data_viewer.py` / `web_monitor.py`) | `dora topic echo` で `robot_info` を読む。RCM のいない dataflow では軸を番号で出す |
| dataflow なしで動くツール (`mjmodel_converter.py`、`com_comp.py`、`realsense_box/calibrate*.py`、`lib/il/selftest.py`) | ファイルを直接読む |

RCM のいない dataflow では、DCM を含む全ノードが `robot_info` を待ったまま動かない (5 秒ごとにその旨を出す)。
ノードを足すときは、yaml に `robot_info` の入力を繋ぐ (`env` に `ROBOT_CONFIG` は書かない)。
