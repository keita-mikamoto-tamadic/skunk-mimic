#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "enum_def.hpp"

// robot_config (robot_config/*.json) を読んだ結果。JSON は持ち主ごとのセクションに区切ってある
// (形と「誰が何を読むか」は robot_config/README.md):
//
//   robot_name、axes[].name            全員 (軸の名前と並び)
//   device     / axes[].device         device_control_manager とドライバ
//   lifecycle  / axes[].lifecycle      robot_control_manager
//   controller                         RUN の中身を作るノード (stabilizer / rsarm_controller)
//   imu                                imu_node
//   perception                         カメラなどの認識ノード (C++ は読まない。JSON のまま素通し)
//
// 構造体は平らなまま (ノードのコードは config.transport、axis.initial_position のように読む)。
// 各フィールドがどのセクションのキーかはコメントの [ ] に書く。

// READY (初期姿勢への移動) の間、この軸を補間せずに保持するための指令。
// 連続回転する車輪のように「initial_position へ動かす」意味が無い軸に付ける
// (mimic の車輪: VELOCITY / kp 0 / kd 20 で速度 0 を保つ)。
struct ReadyHold {
  MotorState motor_state;   // "motor_state": MotorState の名前 (例 "VELOCITY")
  double kp_scale;
  double kd_scale;
};

struct AxisConfig {
  std::string name;         // [axes[].name] 軸の名前。配列の並びが軸の番号
  // --- [axes[].device] ---
  int device_id;
  int comm_ch;              // RobotConfig::comm_ch のインデックス (default: 0)
  int motdir;
  // --- [axes[].lifecycle] ---
  double initial_position;
  double mech_lim_max;      // 機械的可動範囲の上限 [rad] (ストッパー角)
  double mech_lim_min;      // 機械的可動範囲の下限 [rad]
  bool reset_at_max;        // ゼロ点セットで押し当てる側 ("reset_at": "max" | "min", default "min")
  double velocity_limit;
  double accel_limit;
  double torque_limit;
  double kp_scale;          // 既定の kp_scale (default 1.0)。RCM が SERVO_ON 直後の STOP と READY で使う
                            //   (RUN 中は run_command の値)。rsarm_controller も READY 完了後に使う
  double kd_scale;          // 既定の kd_scale (default 1.0)。同上 (AxisRef.kv_scale = moteus の kd_scale /
                            //   FOCTIVE の imp_kd に乗算)
  std::optional<ReadyHold> ready_hold;  // "ready_hold": {"motor_state","kp_scale","kd_scale"} (default: なし)。
                            //   あれば RCM は READY でこの軸を補間せず、この指令 (ref_val 0) を出す

  // ゼロ点セット (SET_POSITION) で注入する角度 = 押し当てる側のストッパー角
  double ResetLimit() const { return reset_at_max ? mech_lim_max : mech_lim_min; }
};

struct RobotConfig {
  std::string robot_name;
  double interpolation_time;  // [lifecycle] READY の移動時間 [s]
  double grav_scale;        // [controller] 重力補償トルクの倍率の初期値 (default 0 = なし)。rsarm_controller が使う (GUI で変更可)
  std::string transport;    // [device] "socketcan" or "dummy" (必須)
  std::string protocol;     // [device] "moteus" or "foctive" (必須)
  std::string controller;   // [controller.name] "angle_pid" etc. (default: "angle_pid")
  // [lifecycle] RCM が自分で作る指令 (STOP の保持・READY の移動) の MotorState。"rcm_motor_state": MotorState の名前。
  //   未指定 (default): モータ側のプロファイルに任せる。STOP = MotorState::STOP (ドライバの保持)、
  //                     READY = POSITION の線形補間、RUN の run_command は MotorState を問わない
  //   指定 (例 "PURE_IMPEDANCE"): RCM が軌道を持つ。STOP = 入った瞬間の位置をこの MotorState で保持、
  //                     READY = 最小ジャーク軌道 (速度参照つき)、RUN はこの MotorState の run_command
  //                     だけを通す。ff_torque 入力 (重力補償など) を指令に足す
  //   FOCTIVE は制御モード間の直接遷移を無視するので、STOP / READY / RUN を 1 つの MotorState に
  //   揃える必要がある (protocol: foctive では必須)
  std::optional<MotorState> rcm_motor_state;
  double run_command_timeout;  // [lifecycle] RUN でパススルー中に run_command がこの秒数途絶えたら RCM が STOP へ落とす
                            //   (default 0 = 無効)
  std::array<double, 3> imu_mount_rpy_deg;  // [imu.mount_rpy_deg] IMU 取り付け回転 RPY [deg]
                            //   v_robot = Rz(yaw)·Ry(pitch)·Rx(roll) · v_imu
                            //   (default: {0,0,0} = ロボット座標系と一致)
  std::vector<std::string> comm_ch; // [device] SocketCAN netdev 名リスト (必須)
                            //   例: ["can0", "can1"]。各軸は AxisConfig::comm_ch で
                            //   このリストのインデックスを指す (PEAK PCAN-M.2 等の
                            //   複数バス構成用。対応表は /proc/pcan で確認)
  // [controller.keepout_boxes] キープアウト直方体 (ロボット座標系 AABB)。rsarm_controller が肘 (A400) を
  // これに入れない (肘半径ぶん膨張して veto)。TCP は制限しない。default: 空
  struct KeepoutBox {
    std::array<double, 3> center{};  // 中心 [m]
    std::array<double, 3> size{};    // 辺長 [m]
    std::string name;                // ログ用
  };
  std::vector<KeepoutBox> keepout_boxes;
  std::string model_urdf;   // [controller] URDF モデルのパス (default: "")。frame_ik 用。model_mjcf と同じ解決規則
  std::string model_mjcf;   // [controller] MuJoCo モデル (MJCF) のパス (default: "")。リポジトリルート
                            //   相対で書く (例: "robot_file/mimic_v2_5/mimic_v2_5.xml")。stabilizer の posture IK
                            //   が Pinocchio で読む。空なら posture IK 無効。MJCF の駆動 joint 名は
                            //   ここの軸名 (name) と同じにする約束 (mjmodel_converter がそう生成する)
  std::vector<AxisConfig> axes;
};

namespace robot_config {
  // JSON を検証し、省略できるキーに既定値を埋めた JSON (1 行) を返す。既定値を持つのはここだけ。
  //   - セクション (device / lifecycle / axes、軸ごとの device / lifecycle) が無ければエラー
  //     (セクションで区切る前の古い形のファイルを、黙って既定値で読まない)
  //   - C++ が読むセクションの知らないキー・型の違う値はエラー。perception は中身を見ない
  //   - 2 回通しても同じ結果になる (配られた JSON をそのまま Parse に渡せる)
  // リミットの "nan" は文字列のまま残す (構造体から書き戻すと null になり読み戻せないため、
  // 既定値を埋める処理は JSON のまま行う)。問題があれば std::runtime_error。
  std::string Normalize(const std::string& json_str);

  // JSON (ファイルの中身でも、Normalize の結果でも) → RobotConfig。中で Normalize を通す
  RobotConfig Parse(const std::string& json_str);
  RobotConfig LoadFromFile(const std::string& path);
  // ファイルを読んで Normalize した JSON を返す (設定を他のノードへ配る側が使う)
  std::string LoadNormalized(const std::string& path);

  // ROBOT_CONFIG 環境変数をパスに解決する。未設定なら std::runtime_error
  // (既定のファイルは持たない: 指定し忘れたまま別のロボットの設定で動かさない)。
  // 呼ぶのは robot_control_manager だけ (他のノードは robot_info で受け取る)。
  // 相対パスが cwd に無い場合は、実行ファイル位置から導出したリポジトリルート
  // (<root>/src/cpp/node/<name>/build/<bin> 前提) を基準に解決するので、
  // dataflow yaml にマシン依存の絶対パスを書く必要はない
  // (cwd がリポジトリルート以外で spawn された場合の対策)。
  std::string ResolveConfigPath();

  // リポジトリルート相対のパス (model_mjcf 等) を ResolveConfigPath と同じ規則で
  // 解決する: 絶対パス/ cwd に存在すればそのまま、無ければ実行ファイル位置から
  // 導出したリポジトリルート基準。未発見なら素通し
  std::string ResolveRepoPath(const std::string& rel);
}

