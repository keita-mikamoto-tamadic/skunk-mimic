#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "enum_def.hpp"

// robot_config (robot_config/*.json) を読んだ結果。JSON は種類ごとの区画 (device.bus / device.motor /
// device.imu / device.camera / model / motion_task) に区切ってあるが、構造体は平らなまま。
// 各フィールドがどの区画のキーかは [ ] に書く。キーの意味・既定値・読み方は robot_config/README.md

// READY (初期姿勢への移動) の間、この軸を補間せずに保持するための指令 (連続回転する車輪用)
struct ReadyHold {
  MotorState motor_state;   // "motor_state": MotorState の名前 (例 "VELOCITY")
  double kp_scale;
  double kd_scale;
};

// [device.motor.axes[]] 軸 1 本ぶん。配列の並びが軸の番号
struct AxisConfig {
  std::string name;         // 軸の名前
  int device_id;
  int comm_ch;              // RobotConfig::comm_ch (device.bus.comm_ch) のインデックス (default: 0)
  int motdir;
  double initial_position;
  double mech_lim_max;      // 機械的可動範囲の上限 [rad] (ストッパー角)
  double mech_lim_min;      // 機械的可動範囲の下限 [rad]
  bool reset_at_max;        // ゼロ点セットで押し当てる側 ("reset_at": "max" | "min", default "min")
  double velocity_limit;
  double accel_limit;
  double torque_limit;
  double kp_scale;          // 既定の kp_scale (default 1.0)。RCM が自分で指令を作る間に使う
  double kd_scale;          // 既定の kd_scale (default 1.0)。同上 (AxisRef.kv_scale に入る)
  std::optional<ReadyHold> ready_hold;  // "ready_hold" (default: なし)。あれば READY でこの軸を補間しない

  // ゼロ点セット (SET_POSITION) で注入する角度 = 押し当てる側のストッパー角
  double ResetLimit() const { return reset_at_max ? mech_lim_max : mech_lim_min; }
};

struct RobotConfig {
  std::string robot_name;

  // --- [device.bus] モータと話すバス。黙って既定値にしない (どちらも必須) ---
  std::string transport;    // "socketcan" or "dummy"
  std::vector<std::string> comm_ch; // SocketCAN netdev 名リスト。例: ["can0", "can1"]。各軸は
                            //   AxisConfig::comm_ch でこのリストのインデックスを指す

  // --- [device.motor] モータ ---
  std::string protocol;     // "moteus" or "foctive" (必須)
  // "fixed_motor_state": 上位が自分で作る指令 (STOP の保持・READY の移動) の MotorState を 1 つに
  // 固定する。未指定 = モータ側のプロファイルに任せる。protocol: foctive では必須
  // (動作の違いは node/robot_control_manager/README.md)
  std::optional<MotorState> fixed_motor_state;
  std::vector<AxisConfig> axes;   // "axes" (必須、1 本以上)

  // --- [device.imu] ---
  std::array<double, 3> imu_mount_rpy_deg;  // "mount_rpy_deg": IMU 取り付け回転 RPY [deg] (default: {0,0,0})

  // --- [model] 機体のモデル。パスはリポジトリルート相対 (ResolveRepoPath で解決する) ---
  std::string model_urdf;   // "urdf": URDF のパス (default: "")。rsarm_controller の frame_ik 用
  std::string model_mjcf;   // "mjcf": MuJoCo モデル (MJCF) のパス (default: "")。stabilizer の posture IK 用。
                            //   空なら posture IK 無効。MJCF の駆動 joint 名は軸名 (name) と同じにする約束

  // --- [motion_task] 何をどう動かすか ---
  double interpolation_time;  // READY の移動時間 [s] (必須)
  double run_command_timeout; // RUN 中に run_command がこの秒数途絶えたら RCM が STOP へ落とす (default 0 = 無効)
  bool ready_by_run_command;  // READY の移動を RCM が作らず、run_command を通す (default false)。fixed_motor_state 指定時だけ
  std::string controller;   // "controller": {"type": ...}。RUN の制御則の種類 "angle_pid" etc. (default: "angle_pid")
  int tcp_dims;             // TCP を動かす次元: 2 = 高さ一定 (XR は高さを固定)、3 = 高さも動かす (default 2)。rsarm_controller が使う
  double tcp_z_max;         // TCP ゴールの高さの上限 [m] (default 0)。rsarm_controller が使う
  double grav_scale;        // 重力補償トルクの倍率の初期値 (default 0 = なし)。rsarm_controller が使う (GUI で変更可)
  // "keepout_boxes": 肘を入れない直方体 (ロボット座標系 AABB)。rsarm_controller が使う。default: 空
  struct KeepoutBox {
    std::array<double, 3> center{};  // 中心 [m]
    std::array<double, 3> size{};    // 辺長 [m]
    std::string name;                // ログ用
  };
  std::vector<KeepoutBox> keepout_boxes;
  // ("cube_config" = 対象物の定義も motion_task のキーだが、読むのは Python のノードだけ)
};

namespace robot_config {
  // JSON の文字列 → RobotConfig。検証し、省略できるキーに既定値を埋める (既定値を持つのはここだけ)。
  // 問題があれば std::runtime_error。検証の決まりは robot_config/README.md「検証」
  RobotConfig Parse(const std::string& json_str);
  RobotConfig LoadFromFile(const std::string& path);

  // ROBOT_CONFIG 環境変数をパスに解決する。未設定なら std::runtime_error (既定のファイルは持たない)。
  // 相対パスの解決は ResolveRepoPath と同じ
  std::string ResolveConfigPath();

  // リポジトリルート相対のパス (model.mjcf 等) を解決する: 絶対パス / cwd に存在すればそのまま、
  // 無ければ実行ファイルの位置から導いたリポジトリルート基準。未発見なら素通し
  std::string ResolveRepoPath(const std::string& rel);
}
