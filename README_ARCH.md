# アーキテクチャ概要

## Dataflow 構成

本プロジェクトは [dora-rs](https://dora-rs.ai/) を使ったノードグラフ構成です。
ここでは mimic の 2 つの dataflow を例に説明します (dataflow の一覧は README.md と CLAUDE.md)。

| dataflow | 用途 | 通信側 | 制御側 |
|----------|------|--------|--------|
| `dataflow_mimic.yaml` | 実機運用 | `device_control_manager` (C++) | `stabilizer` (C++) |
| `dataflow_mimic_sim.yaml` | シミュレーション | `mujoco_backend` (Python) | `stabilizer` (C++) |

## ノード接続図（実機）

**実機構成** (`dataflow_mimic.yaml`)
```mermaid
graph LR
    dualsense_input -->|state_command| RCM[robot_control_manager]
    dualsense_input -->|drive_command| stabilizer
    imu_node -->|raw_imu| DCM[device_control_manager]
    RCM -->|motor_commands| DCM
    DCM -->|motor_status| RCM
    DCM -->|motor_status| stabilizer
    DCM -->|imu_data| stabilizer
    RCM -->|state_status| stabilizer
    stabilizer -->|run_command| RCM
```

**シミュレーション構成** (`dataflow_mimic_sim.yaml`) — device_control_manager + imu_node を mujoco_backend に差し替え
```mermaid
graph LR
    dualsense_input -->|state_command| RCM[robot_control_manager]
    dualsense_input -->|drive_command| stabilizer
    RCM -->|motor_commands| MJC[mujoco_backend]
    MJC -->|motor_status| RCM
    MJC -->|motor_status| stabilizer
    MJC -->|imu_data| stabilizer
    RCM -->|state_status| stabilizer
    stabilizer -->|run_command| RCM
    style MJC fill:#f96,stroke:#333
```

値の表示は dataflow に入らない pull 型のツール (`src/python/data_viewer.py`、`tools/gui/web_monitor.py`) で行います。

## エントリーポイント

### 1. 通信側（MotorDriver）

`device_control_manager` は `MotorDriver` インターフェースを通じてモーターと通信します。
CAN、moteus プロトコルの知識は `MoteusCanDriver` に閉じ込められています。

```
src/cpp/interface/motor_driver.hpp   ← 抽象インターフェース
src/cpp/driver/moteus_can_driver.*   ← CAN-FD + moteus（実機）
src/cpp/driver/dummy_driver.*        ← テスト用ダミー
```

#### MotorDriver インターフェース

```cpp
class MotorDriver {
public:
    virtual bool Open(const std::string& device) = 0;
    virtual void Close() = 0;
    virtual void SendCommands(const std::vector<AxisRef>& commands,
                              const std::vector<AxisConfig>& axes) = 0;
    virtual void SendQueries(const std::vector<AxisConfig>& axes) = 0;
    virtual std::vector<AxisAct> ReceiveStatus(
                              const std::vector<AxisConfig>& axes,
                              int timeout_ms) = 0;
    virtual void SendAllOff(const std::vector<AxisConfig>& axes) = 0;
};
```

**新しい通信バス（例: RS485）を追加する場合:**
1. `MotorDriver` を継承した新クラスを作成（例: `MoteusRs485Driver`）
2. `device_control_manager/main.cpp` の `CreateDriver()` に分岐を追加
3. `robot_config` の `device.bus.transport` / `device.motor.protocol` で選択

#### Python バックエンド（MuJoCo 等）で差し替える場合

MotorDriver ではなく **dora ノードごと差し替え** ます。
以下の入出力を満たせば `dataflow_mimic_sim.yaml` で接続できます。

| 方向 | 名前 | 型 | 説明 |
|------|------|----|------|
| 入力 | `tick` | dora timer (3ms) | 制御周期トリガー |
| 入力 | `motor_commands` | `AxisRef[]` (72 bytes × N) | モーターコマンド |
| 出力 | `motor_status` | `AxisAct[]` (48 bytes × N) | モーター状態 |
| 出力 | `imu_data` | `ImuData` (112 bytes) | IMU センサーデータ |

### 2. 制御側（Controller）

`stabilizer` ノードは `Controller` インターフェースで制御アルゴリズムを切り替えます。

```
src/cpp/node/stabilizer/controller.hpp              ← 抽象インターフェース
src/cpp/node/stabilizer/angle_pid_controller.*       ← 倒立振子 PID
```

#### Controller インターフェース

```cpp
class Controller {
public:
    virtual void Reset() = 0;
    virtual void Update(const std::vector<AxisAct>& motor_status,
                        const ImuData& imu_data,
                        const BodyStateEkf& ekf) = 0;
    virtual std::vector<AxisRef> Compute(const RobotConfig& config) = 0;
    virtual void SetDriveCommand(const DriveCommand& cmd) {}   // 使わなければ no-op
};
```

`robot_config` の `motion_task.controller.type` で選択されます（デフォルト: `"angle_pid"`）。

**Python で制御アルゴリズムを差し替える場合:**
`stabilizer` ノードごと差し替えます。
以下の入出力を満たしてください。

| 方向 | 名前 | 型 | 説明 |
|------|------|----|------|
| 入力 | `motor_status` | `AxisAct[]` (48 bytes × N) | モーター状態 |
| 入力 | `imu_data` | `ImuData` (112 bytes) | IMU データ |
| 入力 | `state_status` | `State` (1 byte) | ロボット状態 |
| 出力 | `run_command` | `AxisRef[]` (72 bytes × N) | 制御コマンド |

`run_command` は `robot_control_manager` (RCM) が RUN の間だけ `motor_commands` として通します。
RCM は `motor_commands` を出す唯一のノードで、ライフサイクル (OFF / STOP / READY / RUN) と安全ゲートだけを持ち、
制御則もロボット固有の知識も持ちません。ロボットの違いは `robot_config`、タスクの違いは `run_command` を出す
ノードで吸収します。RCM の契約 (状態ごとの動作、`rcm_status` 出力、`ff_torque` 入力、`fixed_motor_state` などの
config キー) は `src/cpp/node/robot_control_manager/README.md` を参照してください。

## データ構造体

構造体の正本は `src/data_format/*.json` で、`tools/gen_data_format.py` が C++ / Python の定義を生成します。
以下は主なものの抜粋です。現在のレイアウトは生成された `src/cpp/lib/*_format.hpp` を見てください。

### AxisRef（コマンド）

```cpp
struct AxisRef {            // 72 bytes
    MotorState motor_state; // uint8_t + 7 bytes padding
    double ref_val;         // 第1値: position (rad) / velocity (rad/s) / torque など
    double ref_val_1;       // 第2値: インピーダンスの速度参照 (rad/s) など
    double ref_val_2;       // 第3値: インピーダンスの FF トルク (Nm) など
    double kp_scale;        // 位置ゲインスケール
    double kv_scale;        // 速度ゲインスケール (= moteus の kd_scale)
    double velocity_limit;  // rad/s
    double accel_limit;     // rad/s²
    double torque_limit;    // Nm
};
```

### AxisAct（フィードバック）

```cpp
struct AxisAct {            // 48 bytes
    double position;        // rad
    double velocity;        // rad/s
    double torque;          // Nm
    double cur_d;           // d 軸電流 A
    double cur_q;           // q 軸電流 A
    uint8_t fault;          // 0 = 正常
    uint8_t mode;           // ドライバの動作モード (未対応ドライバは 0)
    uint8_t silent_ticks;   // 無応答 tick の累積 (DCM が付与)
};
```

### ImuData（IMU センサー）

```cpp
struct ImuData {            // 112 bytes
    double timestamp;       // seconds
    double ax, ay, az;      // 加速度 m/s²
    double gx, gy, gz;      // 角速度 rad/s
    double q0, q1, q2, q3;  // クォータニオン (w, x, y, z)
    double roll, pitch, yaw; // オイラー角 rad
};
```

### MotorState（制御モード）

```cpp
enum class MotorState : uint8_t {
    OFF = 0,            // サーボ無効
    STOP = 1,           // 現在位置保持
    POSITION = 2,       // 位置制御
    VELOCITY = 3,       // 速度制御
    TORQUE = 4,         // トルク制御
    SET_POSITION = 5,   // エンコーダリセット
    CURRENT = 6,        // 電流制御
    VOLTAGE = 7,        // 電圧制御
    POSITION_PD = 8,    // 位置/速度 PD + FF トルク (インピーダンス)
    CASCADE_POS_PID = 9,   // FOCTIVE 専用
    CASCADE_VEL_PID = 10,  // FOCTIVE 専用
    PURE_IMPEDANCE = 11    // 上位の pos / vel / FF トルクをそのまま使う (FOCTIVE 専用)
};
```

### State（ロボット状態マシン）

```cpp
enum class State : uint8_t {
    OFF = 0,    // サーボ OFF
    STOP = 1,   // 停止・位置保持
    READY = 2,  // 初期姿勢移行
    RUN = 3     // 制御実行中
};
```

## Python でのバイナリフォーマット

```python
AXIS_REF_FMT  = "<B7xdddddddd"  # 72 bytes
AXIS_ACT_FMT  = "<dddddBBB5x"   # 48 bytes
IMU_DATA_FMT  = "<14d"           # 112 bytes
```

フォーマット文字列をノードに手書きせず、生成された `src/python/lib/*_format.py` の
`pack_*` / `unpack_*` と名前付きフィールドを使ってください。
dora の `node.send_output()` で `pa.array(list(bytes), type=pa.uint8())` として送信します。

## ノード・ライブラリごとの文書

説明はコードのコメントではなく、コードと同じフォルダの文書に置く (決まりは `CLAUDE.md`「Comments and documents」)。

| 対象 | 文書 |
|------|------|
| dataflow (mimic 実機 / シム) | `dora_dataflow/dataflow_mimic.md` |
| dataflow (rsarm の 6 本) | `dora_dataflow/dataflow_rsarm.md` |
| dataflow (flywheel SysID、RealSense キャリブ) | `dora_dataflow/dataflow_flywheel_sysid.md`、`dataflow_realsense_calib.md` |
| `robot_control_manager` | `src/cpp/node/robot_control_manager/README.md` |
| `device_control_manager` | `src/cpp/node/device_control_manager/device_control_manager.md` |
| `stabilizer` | `src/cpp/node/stabilizer/stabilizer.md`、姿勢 IK は `README_PIN_IK.md` |
| `rsarm_controller` | `src/cpp/node/rsarm_controller/rsarm_controller.md` |
| `imu_node` / Spresense IMU | `src/cpp/node/imu_node/imu_node.md`、`src/cpp/driver/spresense_imu.md` |
| moteus の変換 | `src/cpp/driver/moteus_converter.md` |
| dora の C++ ヘルパー | `src/cpp/lib/dora_helpers.md` |
| `foctive_checker` (FOCTIVE Studio の C++ 側) | `src/cpp/tool/foctive_checker/foctive_checker.md`、GUI は `scripts/foctive_checker_gui/README.md` |
| Python ノード | `src/python/<ノード名>/<ノード名>.md` (`robot_web_gui` だけ `README.md`)、`src/python/data_viewer.md` |
| Web GUI 共通ライブラリ | `src/python/lib/webgui/webgui.md` |
| 模倣学習の共有定義 | `src/python/lib/il/il.md`、手順は `lerobot_ws/README.md` |
| DualSense の割り当て | `src/python/lib/dualsense_map.md`、実測は `scripts/dualsense_monitor/README.md` |
| `robot_config` | `robot_config/README.md` |
| セットアップ用スクリプト | `scripts/pcan_setup.md`、`scripts/dora_rt_damon.md` |
| LQR / A-B 行列の計算 | `scripts/calc_lqr_gain/README.md`、`scripts/calc_ab_matrix/README.md` |
| flywheel の SysID | `src/python/flywheel_sysid/flywheel_sysid.md`、`sysid/flywheel/scripts/sysid_fit.md` |
| モデル生成 | `robot_file/scripts/README.md`、`README_COM_COMP.md` |
| Isaac Lab のパッケージ | `docker_ws/docker_isaaclab/src/<パッケージ>/<パッケージ>.md` (`sim_base`、`fanuc_sim`、`flywheel_sim`、`rsarm_sim`) |
| XR | `docker_ws/xr_control/README.md` |
