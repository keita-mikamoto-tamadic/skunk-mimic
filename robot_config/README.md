# robot_config

ロボット 1 台分の設定。1 ファイル = 1 ロボットで、中は **種類ごとの区画** に区切ってある (ノード別ではない)。
設定は起動前に決まる静的なデータなので、トピックでは配らない: 各ノードが `ROBOT_CONFIG` のファイルを自分で読み、
必要な区画から必要な値を取る (読み方は下の「読み方」)。実行中に変わる値 (ゲイン、状態、指令) は
`gain_command` / `rcm_status` / `motor_commands` で流れている。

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
  "device": {
    "bus":   {"transport": "socketcan", "comm_ch": ["can0"]},
    "motor": {
      "protocol": "foctive",
      "fixed_motor_state": "PURE_IMPEDANCE",
      "axes": [
        {"name": "shoulder_pitch", "device_id": 1, "comm_ch": 0, "motdir": 1,
         "initial_position": -0.051, "mech_lim_max": 1.745329, "mech_lim_min": -2.356194,
         "velocity_limit": 20.0, "accel_limit": 500.0, "torque_limit": 5.0, "kp_scale": 0.8, "kd_scale": 0.8}
      ]
    },
    "camera": {"calib_points": "robot_file/table_coordinate.csv", "extrinsic": "robot_file/rsarm_v0/camera_extrinsic.json"},
    "imu":    {"mount_rpy_deg": [180.0, 0.0, 0.0]}
  },
  "model": {"urdf": "robot_file/rsarm_v0/rsarm.urdf"},
  "motion_task": {
    "interpolation_time": 3.0,
    "run_command_timeout": 0.1,
    "ready_by_run_command": true,
    "tcp_dims": 2,
    "tcp_z_max": 0.0,
    "grav_scale": 0.8,
    "keepout_boxes": [{"name": "table_post", "center": [0.0, 0.083, -0.133], "size": [0.06, 0.03, 0.32]}],
    "cube_config": "robot_file/target_cube/config.json"
  }
}
```

| 区画 | 何を書くか |
|---|---|
| `device` | 付いているデバイス。種類ごとに分ける: `bus` (モータと話すバス)、`motor` (モータと軸)、`camera`、`imu`。力覚センサなどを足すときもここに種類の名前で足す |
| `model` | 機体のモデル (URDF / MJCF)。機体の物理量 (車輪半径、重心高さなど) を config に出すときもここ |
| `motion_task` | デバイスとモデル以外の「何をどう動かすか」。動かし方の設定や作業空間の制約をここに書き足していく |

軸は `device.motor.axes` の配列で、**並びが軸の番号** (`motor_commands` / `motor_status` の並び)。リミットと初期姿勢も
軸のブロックに置く。

## 区画とキー

「必須」以外は省略できる (既定値は表のとおり)。パスはリポジトリルートからの相対。

### トップレベル

| キー | | 内容 |
|---|---|---|
| `robot_name` | 必須 | ロボットの名前 (ログ・画面の表示) |
| `device` / `motion_task` | 必須 | 下の区画 |
| `model` | 省略可 | 下の区画 |

### `device.bus` — モータと話すバス

どのバスで話すかなので、**どちらも必須** (省略したら can0 になる、という読み方をしない)。

| キー | | 内容 |
|---|---|---|
| `transport` | 必須 | `"socketcan"` / `"dummy"` (ハードなし) |
| `comm_ch` | 必須 | SocketCAN の netdev 名の配列 (例 `["can0", "can1"]`)。重複不可。複数チャンネルはここに並べる (PEAK PCAN-M.2 などの複数バス構成用。どの `canX` がどのバスかは `/proc/pcan` で確かめる) |

### `device.motor` — モータと軸

| キー | | 内容 |
|---|---|---|
| `protocol` | 必須 | `"moteus"` / `"foctive"` |
| `fixed_motor_state` | 省略可 | 上位 (RCM) が自分で作る指令 (STOP の保持・READY の移動) の MotorState を 1 つに固定する。MotorState の名前で書く。省略 = モータ側のプロファイルに任せる (moteus)。FOCTIVE は制御モード同士の直接遷移を無視するので必須 (指定できるのは `"PURE_IMPEDANCE"`)。モータ (ファーム) の制約なので `device.motor` に置く。動作の違いは `src/cpp/node/robot_control_manager/README.md` |
| `axes` | 必須 | 軸の配列 (1 本以上) |

軸 (`device.motor.axes[]`):

| キー | | 内容 |
|---|---|---|
| `name` | 必須 | 軸の名前。重複不可。MJCF / URDF の駆動 joint 名と同じにする約束 |
| `device_id` | 必須 | モータの ID。チャンネルをまたいでも重複不可 |
| `motdir` | 必須 | 回転方向 (`1` / `-1`) |
| `comm_ch` | 既定 `0` | `device.bus.comm_ch` の何番目のバスにいるか |
| `initial_position` | 必須 | READY の目標姿勢 [rad] |
| `mech_lim_max` / `mech_lim_min` | 必須 | 機械的な可動範囲 [rad] (ストッパー角) |
| `reset_at` | 既定 `"min"` | ゼロ点セットで押し当てる側 (`"max"` / `"min"`) |
| `velocity_limit` / `accel_limit` | 必須 | 数値、または `"nan"` (リミットなし。車輪など) |
| `torque_limit` | 必須 | [Nm] |
| `kp_scale` / `kd_scale` | 既定 `1.0` | RCM が作る指令のゲインの既定値 (実行時に `gain_command` で上書きできる)。`kd_scale` は `AxisRef.kv_scale` として送られ、moteus の kd_scale / FOCTIVE の imp_kd に掛かる |
| `ready_hold` | 省略可 | `{"motor_state", "kp_scale", "kd_scale"}`。READY でこの軸を補間せず、この指令 (`ref_val` 0) で保持する。連続回転する車輪のように「`initial_position` へ動かす」意味が無い軸に付ける (mimic の車輪: `VELOCITY` / 0 / 20 で速度 0 を保つ) |

リミットとゲインは **既定値 (リミットは上限)** で、RUN 中は `run_command` の値が使われる。

### `device.imu`

| キー | | 内容 |
|---|---|---|
| `mount_rpy_deg` | 既定 `[0,0,0]` | IMU の取り付け回転 RPY [deg]。`v_robot = Rz(yaw)·Ry(pitch)·Rx(roll)·v_imu`。既定はロボット座標系と一致 |

### `device.camera`

C++ は読まない (中身を検証しない)。今あるキー:

| キー | | 内容 |
|---|---|---|
| `extrinsic` | 省略可 | カメラの外部パラメータの JSON (`realsense_box/calibrate.py` が書く) |
| `calib_points` | 省略可 | キャリブ点の CSV |
| `crop` | 省略可 | ページに出すカメラ画像の範囲 `[left, top, right, bottom]` (画像の幅・高さに対する割合 0〜1)。`[0.25, 0, 1, 1]` = 左 1/4 を捨てる。無ければ全体。方策の入力の範囲は別で、変換のときの `convert_demos.py --crop` が決める (`lerobot_ws/README.md`) |

### `model` — 機体のモデル

| キー | | 内容 |
|---|---|---|
| `urdf` | 既定 `""` | URDF。rsarm_controller の IK・重力補償が読む |
| `mjcf` | 既定 `""` | MuJoCo モデル。stabilizer の姿勢 IK が読む。空なら IK 無効 |

### `motion_task` — 何をどう動かすか

| キー | | 内容 |
|---|---|---|
| `interpolation_time` | 必須 | READY (初期姿勢への移動) の時間 [s] |
| `run_command_timeout` | 既定 `0` | RUN 中に `run_command` がこの秒数途絶えたら STOP へ落とす。`0` = 無効 |
| `ready_by_run_command` | 既定 `false` | `true` なら READY の移動を RCM が作らず、`run_command` を出すノードが作る (RSARM: `rsarm_controller` が TCP を直線で運ぶ)。完了の判定は RCM。`fixed_motor_state` 指定時だけ |
| `controller` | 既定 `{"type": "angle_pid"}` | RUN の制御則。`type` = stabilizer の制御則の種類 (`angle_pid` / `lqr`)。今あるキーは `type` だけ |
| `tcp_dims` | 既定 `2` | TCP を動かす次元。`2` = 高さ一定 (XR は握った時点の高さを保つ。高さを出さない方策を使う)、`3` = 高さも動かす (XR の手の上下が高さになる。高さも出す方策を使う)。`src/cpp/node/rsarm_controller/rsarm_controller.md`「高さ (z) の扱い」 |
| `tcp_z_max` | 既定 `0` | TCP ゴールの高さの上限 [m] (ロボット座標系。0 = 肩の高さ)。`tcp_dims` がどちらでも効く。下限は rsarm_controller の `RSARM_Z_MIN` |
| `grav_scale` | 既定 `0` | 重力補償トルクの倍率の初期値 (GUI で変更可) |
| `keepout_boxes` | 既定 `[]` | `{"name", "center": [x,y,z], "size": [x,y,z]}` (中心と辺の長さ [m]、`name` はログ用)。ロボット座標系の軸に平行な直方体で、rsarm_controller が肘を入れない。TCP は制限しない (`src/cpp/node/rsarm_controller/rsarm_controller.md`) |
| `cube_config` | 省略可 | 対象物の定義 (aprilcube の config.json)。`realsense_box` が読む |

模倣学習のタスク定義 (観測・行動・ゴール) は別物で、`src/python/lib/il/tasks/` にある。同じ値を両方に書かない。

制御器の定数を config に出すときの置き場所: 機体の物理量は `model`、現場で調整する値 (目標ピッチ、ゲイン、速度上限
など) は `motion_task.controller`、その制御則のコードとセットでしか意味を持たない値 (不感帯、反復のステップ上限など)
はコードのまま。今はどれもコードにある (`angle_pid_controller.hpp` などの `constexpr`)。

## 今、誰が何を読んでいるか

区画は読むノードと対応していない。下は現状の記録で、区切りの基準ではない。

| 読む側 | 読んでいる値 |
|---|---|
| device_control_manager とドライバ | `device.bus`、`device.motor` の `protocol`、軸の `device_id` / `comm_ch` / `motdir` |
| robot_control_manager (RCM) | `device.motor` の `protocol` / `fixed_motor_state`、軸の全部、`motion_task` の `interpolation_time` / `run_command_timeout` / `ready_by_run_command` |
| stabilizer | 軸の名前・`initial_position`・リミット、`model.mjcf`、`motion_task.controller` |
| rsarm_controller | 軸の名前・`initial_position`・可動範囲・リミット・`kp_scale` / `kd_scale`、`model.urdf`、`motion_task` の `interpolation_time` / `ready_by_run_command` / `tcp_dims` / `tcp_z_max` / `grav_scale` / `keepout_boxes` |
| imu_node | `device.imu` |
| `realsense_box`、`realsense_box/calibrate*.py` | `device.camera`、`motion_task.cube_config` |
| GUI (`foctive_robot_gui` / `robot_web_gui`) | `robot_name`、軸の名前・可動範囲・`initial_position`、`motion_task.interpolation_time` (表示用) |
| `rsarm_web_input` / `rsarm_policy` | 軸の名前と並び、`device.camera.extrinsic`、`device.camera.crop` (`rsarm_web_input` の表示) |
| `data_viewer.py` / `web_monitor.py` | `robot_name`、軸の名前と `device_id` (表示用) |
| `mjmodel_converter.py` / `com_comp.py` / `lib/il/selftest.py` | 軸の名前と並び、`initial_position`、`torque_limit` |

## 読み方

パスは環境変数 `ROBOT_CONFIG` で渡す (**必須**。既定のファイルは無い: 指定し忘れたまま別のロボットの設定で
動かさない)。相対パスはリポジトリルート基準。

C++ のノードは、相対パスがカレントディレクトリにあればそれを使い、無ければ実行ファイルの位置
(`<root>/src/cpp/node/<name>/build/<bin>` という配置が前提) から導いたリポジトリルートを基準に解決する。
そのため、dataflow の yaml にマシン依存の絶対パスを書く必要がなく、カレントディレクトリがリポジトリルート以外で
起動された場合も読める。`model.urdf` / `model.mjcf` などのパスも同じ規則 (`ResolveRepoPath`) で解決する。

- **dataflow の yaml** — パスは 1 か所に書き、アンカーで使い回す:

  ```yaml
  - id: robot_control_manager
    env:
      ROBOT_CONFIG: &robot_config robot_config/rsarm_v0.json   # ここ 1 か所
  - id: rsarm_controller
    env:
      ROBOT_CONFIG: *robot_config
  ```

  dora が起動しないもの (`path: dynamic` のノード、`data_viewer.py` / `web_monitor.py`) には、起動するシェルで
  `ROBOT_CONFIG=robot_config/<robot>.json` を渡す。表示ツールは無くても動く (軸を番号で出す)。
- **C++** — `robot_config::LoadFromFile(robot_config::ResolveConfigPath())` (`src/cpp/lib/robot_config.hpp`)。
  検証・既定値・リミット (`"nan"`) の解釈はここだけにある。各ノードは dora に繋ぐ前に読むので、設定が不正なら
  dataflow の起動そのものが失敗する。
- **Python** — `robot_config_file.load()` (`src/python/lib/robot_config_file.py`)。場所を解決して `json.load`
  するだけで、中身は解釈しない。ノードは必要な区画から、**ファイルに必ず書いてあるキー (上の表の「必須」) だけ**
  を取る。省略できるキーの既定値、リミットの解釈は Python に書かない。「今効いている値」(ゲイン、指令位置、状態)
  が要るときは設定を解釈せず、RCM が出している `motor_commands` / `rcm_status` を見る。
- **dataflow なしで動くツール** (`mjmodel_converter.py`、`com_comp.py`、`realsense_box/calibrate*.py`、
  `lib/il/selftest.py`) — ファイルを直接 `json.load` する。

ノード間で設定が食い違った場合 (yaml のアンカーを使わずに別のファイルを渡したなど)、RCM は軸数の合わない入力を
捨てるので、「ゼロ埋めで動く」ではなく「動かない」側に倒れる。

## 検証

- `device.bus` / `device.motor` / `motion_task` の無いファイルは **エラー**。区切り方の違う古い形のファイルを、
  黙って既定値で読むことはしない (旧形式との互換は持たない)。
- **知らないキーはエラー** (綴り違いで設定が効かないまま動かさない)。型の違う値もエラー。中身を見ないのは
  `device.camera` だけ。
- 既定値を持つのは `src/cpp/lib/robot_config.cpp` の `NormalizeDom` だけ。

キーを足すとき: `robot_config.{hpp,cpp}` (構造体、`NormalizeDom` の許可リストと既定値、`FromNormalized`)、
この README、`robot_control_manager_test` の `DumpConfig` (記録は `--update` で取り直す)。Python だけが読むキーも、
`device.camera` 以外は許可リストに足す。

確認:

```bash
src/cpp/node/robot_control_manager/build/robot_control_manager_test    # 4 本を読んだ結果が記録と一致するか
cd src/cpp/lib && g++ -std=c++20 robot_config_test.cpp robot_config.cpp -o robot_config_test && ./robot_config_test
```
