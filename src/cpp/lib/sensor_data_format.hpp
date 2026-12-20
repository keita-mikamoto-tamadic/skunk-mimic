#pragma once
// Do not edit!
// AUTO-GENERATED from src/data_format/sensor_data.json by tools/gen_data_format.py
// DO NOT EDIT. 再生成: python3 tools/gen_data_format.py
#include <cstdint>
#include <cstddef>
#include "enum_def.hpp"

// imu_node / mujoco_backend → stabilizer, data_viewer: IMU 姿勢・加速度・角速度
struct ImuData {
    double timestamp;  // 秒
    double ax;  // 加速度 X
    double ay;  // 加速度 Y
    double az;  // 加速度 Z
    double gx;  // 角速度 X
    double gy;  // 角速度 Y
    double gz;  // 角速度 Z
    double q0;  // クォータニオン w
    double q1;  // クォータニオン x
    double q2;  // クォータニオン y
    double q3;  // クォータニオン z
    double roll;  // rad (X軸回転)
    double pitch;  // rad (Y軸回転)
    double yaw;  // rad (Z軸回転)
};
static_assert(sizeof(ImuData) == 112, "ImuData size mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, timestamp) == 0, "ImuData.timestamp offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, ax) == 8, "ImuData.ax offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, ay) == 16, "ImuData.ay offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, az) == 24, "ImuData.az offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, gx) == 32, "ImuData.gx offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, gy) == 40, "ImuData.gy offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, gz) == 48, "ImuData.gz offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, q0) == 56, "ImuData.q0 offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, q1) == 64, "ImuData.q1 offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, q2) == 72, "ImuData.q2 offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, q3) == 80, "ImuData.q3 offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, roll) == 88, "ImuData.roll offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, pitch) == 96, "ImuData.pitch offset mismatch vs sensor_data.json");
static_assert(offsetof(ImuData, yaw) == 104, "ImuData.yaw offset mismatch vs sensor_data.json");

// device_control_manager → data_viewer: レイテンシ計測結果
struct LatencyData {
    double can_avg_us;  // CAN 送受信の平均レイテンシ (us)
    double can_max_us;  // CAN 送受信の最大レイテンシ (us)
    double ctrl_avg_us;  // 制御側の平均レイテンシ (us)
    double ctrl_max_us;  // 制御側の最大レイテンシ (us)
    double send_avg_us;  // motor_status の send_output 所要 (呼び出し→戻り) の平均 us。zenoh put の同期部分
    double send_max_us;  // 同 最大 us (1 秒窓)。transit の max スパイクと一致すれば送信側、しなければ受信側/経路
};
static_assert(sizeof(LatencyData) == 48, "LatencyData size mismatch vs sensor_data.json");
static_assert(offsetof(LatencyData, can_avg_us) == 0, "LatencyData.can_avg_us offset mismatch vs sensor_data.json");
static_assert(offsetof(LatencyData, can_max_us) == 8, "LatencyData.can_max_us offset mismatch vs sensor_data.json");
static_assert(offsetof(LatencyData, ctrl_avg_us) == 16, "LatencyData.ctrl_avg_us offset mismatch vs sensor_data.json");
static_assert(offsetof(LatencyData, ctrl_max_us) == 24, "LatencyData.ctrl_max_us offset mismatch vs sensor_data.json");
static_assert(offsetof(LatencyData, send_avg_us) == 32, "LatencyData.send_avg_us offset mismatch vs sensor_data.json");
static_assert(offsetof(LatencyData, send_max_us) == 40, "LatencyData.send_max_us offset mismatch vs sensor_data.json");

// stabilizer → data_viewer: EKF 推定状態 (body_state_ekf: 状態 [p, v]、観測 v_body = r*ω_avg + L*cos(φ)*φ̇)
struct EstimatedState {
    double velocity;  // s' [m/s] ボディ前進速度
    double yaw;  // alpha [rad] ヨー角
    double yaw_rate;  // alpha' [rad/s] ヨーレート
    double position;  // s [m] ボディ前進距離 (EKF の位置状態。RUN 開始からの積分なので原点は起動時、ドリフト観察用)
};
static_assert(sizeof(EstimatedState) == 32, "EstimatedState size mismatch vs sensor_data.json");
static_assert(offsetof(EstimatedState, velocity) == 0, "EstimatedState.velocity offset mismatch vs sensor_data.json");
static_assert(offsetof(EstimatedState, yaw) == 8, "EstimatedState.yaw offset mismatch vs sensor_data.json");
static_assert(offsetof(EstimatedState, yaw_rate) == 16, "EstimatedState.yaw_rate offset mismatch vs sensor_data.json");
static_assert(offsetof(EstimatedState, position) == 24, "EstimatedState.position offset mismatch vs sensor_data.json");

// rsarm_controller → rsarm_web_input: TCP 状態と作業空間 (GUI 描画用。幾何の正本はコントローラ)
struct TcpState {
    double timestamp;  // 送信時刻 [s] (steady clock)
    double x;  // TCP 実測 x [m] (指令角の FK)
    double y;  // TCP 実測 y [m]
    double z;  // TCP 実測 z [m]
    double goal_x;  // TCP 目標 x [m]
    double goal_y;  // TCP 目標 y [m]
    double goal_z;  // TCP 目標 z [m]
    double center_x;  // 作業球中心 (肩交点 P) x [m]
    double center_y;  // P y [m]
    double center_z;  // P z [m]
    double r_max;  // 作業球半径 [m] (肘伸び切りマージン込み)
    uint8_t tcp_dims;  // TCP を動かす次元: 2 = 高さ一定、3 = 高さも動かす (robot_config の motion_task.tcp_dims)
};
static_assert(sizeof(TcpState) == 96, "TcpState size mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, timestamp) == 0, "TcpState.timestamp offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, x) == 8, "TcpState.x offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, y) == 16, "TcpState.y offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, z) == 24, "TcpState.z offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, goal_x) == 32, "TcpState.goal_x offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, goal_y) == 40, "TcpState.goal_y offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, goal_z) == 48, "TcpState.goal_z offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, center_x) == 56, "TcpState.center_x offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, center_y) == 64, "TcpState.center_y offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, center_z) == 72, "TcpState.center_z offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, r_max) == 80, "TcpState.r_max offset mismatch vs sensor_data.json");
static_assert(offsetof(TcpState, tcp_dims) == 88, "TcpState.tcp_dims offset mismatch vs sensor_data.json");

// 操作対象 (箱) のロボット基底座標での位置: isaac_sim は真値、実機は realsense_box の推定。受け口 (box_pose 入力) は両者で共通
struct BoxPose {
    double timestamp;  // 送信時刻 [s] (シム: sim 時刻, 実機: steady clock)
    double x;  // 箱中心 x [m]
    double y;  // 箱中心 y [m]
    double z;  // 箱中心 z [m]
    double yaw;  // z 軸まわりの向き [rad] (正方形の箱では mod π/2 の意味しかない)
    uint8_t valid;  // 1 = 有効。実機で検出ロスト/カメラ未接続の間は 0
};
static_assert(sizeof(BoxPose) == 48, "BoxPose size mismatch vs sensor_data.json");
static_assert(offsetof(BoxPose, timestamp) == 0, "BoxPose.timestamp offset mismatch vs sensor_data.json");
static_assert(offsetof(BoxPose, x) == 8, "BoxPose.x offset mismatch vs sensor_data.json");
static_assert(offsetof(BoxPose, y) == 16, "BoxPose.y offset mismatch vs sensor_data.json");
static_assert(offsetof(BoxPose, z) == 24, "BoxPose.z offset mismatch vs sensor_data.json");
static_assert(offsetof(BoxPose, yaw) == 32, "BoxPose.yaw offset mismatch vs sensor_data.json");
static_assert(offsetof(BoxPose, valid) == 40, "BoxPose.valid offset mismatch vs sensor_data.json");

