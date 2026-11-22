#pragma once
// Do not edit!
// AUTO-GENERATED from src/data_format/command_data.json by tools/gen_data_format.py
// DO NOT EDIT. 再生成: python3 tools/gen_data_format.py
#include <cstdint>
#include <cstddef>
#include "enum_def.hpp"

// dualsense_input → stabilizer: 走行指令。バランス制御の外側ループの目標速度に入る (PID 出力への直接加算ではない — 出力に足しても外側ループに打ち消される)。受け側は 300ms 途絶で 0 扱いにするので、送り側は ~50Hz で送り続けること
struct DriveCommand {
    double timestamp;  // 送信時刻 [s] (参考。staleness 判定は受信側の単調時計)
    double forward;  // 前後: 正規化操作量 -1..1 (前進が正)。物理速度 [m/s] へのスケールは制御側 (angle_pid の kMaxDriveVel) が持つ — 送り側は物理単位を知らない。制御側は EKF の並進速度 [m/s] と比較する
    double yaw;  // 旋回: 正規化操作量 -1..1 (右に倒すと正 = 右旋回のつもり。実機の回転方向は要確認)。左右ホイールへの差動 [rad/s] へのスケールは制御側 (kMaxYawWheelDiff) が持つ
    double height;  // 姿勢 (重心高さ) の変化レート: 正規化操作量 -1..1 (上げるが正)。制御側 (angle_pid の posture IK) が積分して目標の重心高さにし、倒立点を変えずに hip/knee を動かす。物理スケール [m/s] は制御側 (kMaxComHeightVel) が持つ
};
static_assert(sizeof(DriveCommand) == 32, "DriveCommand size mismatch vs command_data.json");
static_assert(offsetof(DriveCommand, timestamp) == 0, "DriveCommand.timestamp offset mismatch vs command_data.json");
static_assert(offsetof(DriveCommand, forward) == 8, "DriveCommand.forward offset mismatch vs command_data.json");
static_assert(offsetof(DriveCommand, yaw) == 16, "DriveCommand.yaw offset mismatch vs command_data.json");
static_assert(offsetof(DriveCommand, height) == 24, "DriveCommand.height offset mismatch vs command_data.json");

// xr_input → rsarm_controller: TCP 絶対位置指令 (クラッチテレオペ)。engaged=0 の間は無視される
struct TcpCommand {
    double timestamp;  // 送信時刻 [s] (参考。staleness は受信側の単調時計)
    double x;  // TCP 目標 x [m] (ロボット座標系)
    double y;  // TCP 目標 y [m]
    double z;  // TCP 目標 z [m]
    uint8_t engaged;  // 1 = クラッチ係合中 (この指令でゴールを上書き)、0 = 解放
};
static_assert(sizeof(TcpCommand) == 40, "TcpCommand size mismatch vs command_data.json");
static_assert(offsetof(TcpCommand, timestamp) == 0, "TcpCommand.timestamp offset mismatch vs command_data.json");
static_assert(offsetof(TcpCommand, x) == 8, "TcpCommand.x offset mismatch vs command_data.json");
static_assert(offsetof(TcpCommand, y) == 16, "TcpCommand.y offset mismatch vs command_data.json");
static_assert(offsetof(TcpCommand, z) == 24, "TcpCommand.z offset mismatch vs command_data.json");
static_assert(offsetof(TcpCommand, engaged) == 32, "TcpCommand.engaged offset mismatch vs command_data.json");

// foctive_robot_gui → rsarm_controller: 操作 1 件 (イベント送信)。状態機械と補間軌道は rsarm_controller が持ち、GUI は操作を送るだけ。受け側が遷移ガードを再検証し、拒否したら ArmStatus.error=2
struct ArmCommand {
    uint8_t op;  // 1=SERVO_OFF, 2=SERVO_ON, 3=STOP, 4=READY_STEP1, 5=READY_STEP2, 6=RUN, 7=SET_MODE, 8=SET_GAIN, 9=SET_TARGET, 10=SIN_START, 11=SIN_STOP, 12=SET_GRAV_SCALE
    uint8_t mode;  // SET_MODE: 0=run (テレオペ), 1=debug (軸ごとの数値指令), 2=debug-sin (軸ごとのサイン波テストモーション)
    uint8_t axis;  // SET_GAIN / SET_TARGET / SIN_START / SIN_STOP の対象軸 (255 = 全軸)
    double kp_scale;  // SET_GAIN: kp_scale (0.1 刻みに丸め、0..2)。NaN = 変更しない
    double kd_scale;  // SET_GAIN: kd_scale (0.1 刻みに丸め、0..2)。NaN = 変更しない
    double pos;  // SET_TARGET: 目標位置 [rad] (機械リミットにクランプ)。NaN = 変更しない。SIN_START: 往復範囲の反対側の端 [rad] (もう片側は開始時の指令位置)
    double torq;  // SET_TARGET: FF トルク [Nm]。NaN = 変更しない
    double grav_scale;  // SET_GRAV_SCALE: 重力補償トルクに掛ける倍率 (0.01 刻みに丸め、0..2。負は不可)。NaN = 変更しない
    double move_time;  // SET_TARGET: 目標までの最小ジャーク軌道の所要時間 [s] (ピーク速度が上限を超えるなら受け側で延長)。SIN_START: 1 往復の周期 [s] (同じく延長)
};
static_assert(sizeof(ArmCommand) == 56, "ArmCommand size mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, op) == 0, "ArmCommand.op offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, mode) == 1, "ArmCommand.mode offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, axis) == 2, "ArmCommand.axis offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, kp_scale) == 8, "ArmCommand.kp_scale offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, kd_scale) == 16, "ArmCommand.kd_scale offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, pos) == 24, "ArmCommand.pos offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, torq) == 32, "ArmCommand.torq offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, grav_scale) == 40, "ArmCommand.grav_scale offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, move_time) == 48, "ArmCommand.move_time offset mismatch vs command_data.json");

// rsarm_controller → foctive_robot_gui: 状態と現在の指令 (~20Hz + 状態変化時)。配列は先頭 axis_count 軸が有効
struct ArmStatus {
    uint8_t state;  // State (enum_def): 0=OFF, 1=STOP, 2=READY, 3=RUN
    uint8_t ready_stage;  // READY の段: 0=READY 外, 1=STEP1, 2=STEP2
    uint8_t step1_done;  // 1 = READY STEP1 (初期姿勢到達) 完了
    uint8_t ready_done;  // 1 = READY STEP2 完了 (初期姿勢遷移完了、RUN 可)
    uint8_t mode;  // 0=run, 1=debug, 2=debug-sin
    uint8_t error;  // 直近のエラー: 0=なし, 1=fault 検出で OFF, 2=操作を拒否 (遷移ガード)。次の受理された操作で 0 に戻る
    uint8_t axis_count;  // 有効軸数 (配列の先頭から)
    uint8_t sin_mask;  // debug-sin: サイン波を再生中の軸 (bit i = 軸 i)
    double progress;  // READY の現在の段の進捗 0..1
    double grav_scale;  // 重力補償トルクに掛けている倍率 (0 = 補償なし)
    double cmd_pos[8];  // 送信中の位置指令 [rad]
    double cmd_kp[8];  // 送信中の kp_scale
    double cmd_kd[8];  // 送信中の kd_scale
    double kp_set[8];  // 設定 kp_scale (READY 完了後・STOP・RUN で使う値)
    double kd_set[8];  // 設定 kd_scale
    double target[8];  // debug mode の目標位置 [rad]
    double torq_ff[8];  // debug mode の FF トルク [Nm]
    double grav_torq[8];  // 送信中の重力補償トルク [Nm] (倍率を掛けた後。指令位置でのモデルの重力トルク × grav_scale)
};
static_assert(sizeof(ArmStatus) == 536, "ArmStatus size mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, state) == 0, "ArmStatus.state offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, ready_stage) == 1, "ArmStatus.ready_stage offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, step1_done) == 2, "ArmStatus.step1_done offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, ready_done) == 3, "ArmStatus.ready_done offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, mode) == 4, "ArmStatus.mode offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, error) == 5, "ArmStatus.error offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, axis_count) == 6, "ArmStatus.axis_count offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, sin_mask) == 7, "ArmStatus.sin_mask offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, progress) == 8, "ArmStatus.progress offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, grav_scale) == 16, "ArmStatus.grav_scale offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, cmd_pos) == 24, "ArmStatus.cmd_pos offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, cmd_kp) == 88, "ArmStatus.cmd_kp offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, cmd_kd) == 152, "ArmStatus.cmd_kd offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, kp_set) == 216, "ArmStatus.kp_set offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, kd_set) == 280, "ArmStatus.kd_set offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, target) == 344, "ArmStatus.target offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, torq_ff) == 408, "ArmStatus.torq_ff offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, grav_torq) == 472, "ArmStatus.grav_torq offset mismatch vs command_data.json");

