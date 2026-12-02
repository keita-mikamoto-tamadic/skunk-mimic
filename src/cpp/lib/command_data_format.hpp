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

// foctive_robot_gui → rsarm_controller: RUN の中身への操作 1 件 (イベント送信)。状態 (OFF / STOP / READY / RUN) は robot_control_manager が持つので、状態の操作は state_command、ゲインは gain_command (AxisGain) で送る。ここで送るのは rsarm_controller の RUN の動き方だけ。受け付けなかった操作は ArmStatus.error に出る
struct ArmCommand {
    uint8_t op;  // 1=SET_MODE, 2=SET_TARGET, 3=SIN_START, 4=SIN_STOP, 5=SET_GRAV_SCALE
    uint8_t mode;  // SET_MODE (RUN 以外で受け付ける): 0=run (テレオペ), 1=debug (軸ごとの数値指令), 2=debug-sin (軸ごとのサイン波テストモーション)
    uint8_t axis;  // SET_TARGET / SIN_START / SIN_STOP の対象軸 (255 = 全軸)
    double pos;  // SET_TARGET: 目標位置 [rad] (機械リミットにクランプ)。NaN = 変更しない。SIN_START: 往復範囲の反対側の端 [rad] (もう片側は開始時の指令位置)
    double torq;  // SET_TARGET: FF トルク [Nm]。NaN = 変更しない
    double grav_scale;  // SET_GRAV_SCALE: 重力補償の倍率 (0 以上、0.01 刻みに丸め)。NaN = 変更しない
    double move_time;  // SET_TARGET: 所要時間 [s]。SIN_START: 周期 [s]。NaN / 短すぎる値は最短時間に、速すぎる値は上限速度に合わせて延ばす
};
static_assert(sizeof(ArmCommand) == 40, "ArmCommand size mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, op) == 0, "ArmCommand.op offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, mode) == 1, "ArmCommand.mode offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, axis) == 2, "ArmCommand.axis offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, pos) == 8, "ArmCommand.pos offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, torq) == 16, "ArmCommand.torq offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, grav_scale) == 24, "ArmCommand.grav_scale offset mismatch vs command_data.json");
static_assert(offsetof(ArmCommand, move_time) == 32, "ArmCommand.move_time offset mismatch vs command_data.json");

// rsarm_controller → foctive_robot_gui: RUN の中身の状態 (~20Hz + 変化時)。ロボットの状態・READY の進捗は robot_control_manager の rcm_status、送信中の指令位置とゲインは motor_commands にあるので、ここには rsarm_controller だけが知っている値を載せる。配列は先頭 axis_count 個が有効
struct ArmStatus {
    uint8_t mode;  // RUN の動き方: 0=run (テレオペ), 1=debug, 2=debug-sin
    uint8_t error;  // 0=なし, 1=直近の arm_command / gain_command を受け付けなかった (理由はノードのログ)
    uint8_t axis_count;  // 有効な軸数
    uint8_t sin_mask;  // debug-sin で再生中の軸 (bit i = 軸 i)
    double grav_scale;  // 重力補償の倍率 (0 = なし)
    double target[8];  // debug mode の目標位置 [rad]
    double torq_ff[8];  // debug mode の FF トルク [Nm]
    double grav_torq[8];  // いま足されている重力補償トルク [Nm] (基準にしている指令位置でのモデルの重力トルク × grav_scale。サーボ OFF 中は 0)
};
static_assert(sizeof(ArmStatus) == 208, "ArmStatus size mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, mode) == 0, "ArmStatus.mode offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, error) == 1, "ArmStatus.error offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, axis_count) == 2, "ArmStatus.axis_count offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, sin_mask) == 3, "ArmStatus.sin_mask offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, grav_scale) == 8, "ArmStatus.grav_scale offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, target) == 16, "ArmStatus.target offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, torq_ff) == 80, "ArmStatus.torq_ff offset mismatch vs command_data.json");
static_assert(offsetof(ArmStatus, grav_torq) == 144, "ArmStatus.grav_torq offset mismatch vs command_data.json");

// robot_control_manager → GUI / 操作ノード: RCM の状態の詳細 (rcm_status、変化時 + 約 20 Hz)。1 バイトの state_status と同じ state に、READY の進捗・コマンドを受理しなかった理由・自分で状態を変えた理由を足したもの。遷移の可否は RCM だけが決めるので、GUI はこれを表示すればよく、ガードを複製したり進捗を時間で推定したりしなくてよい
struct RcmStatus {
    uint8_t state;  // State (enum_def): 0=OFF, 1=STOP, 2=READY, 3=RUN
    uint8_t ready_done;  // 1 = READY で初期姿勢への移動が完了 (RUN を受理できる)
    uint8_t cause;  // RcmCause (enum_def): RCM が自分で状態を変えた直近の理由。0=なし, 1=FAULT (→OFF), 2=MOTOR_STATUS_TIMEOUT (watchdog →OFF), 3=RUN_COMMAND_TIMEOUT (→STOP)。SERVO_ON の受理で 0 に戻る
    uint8_t reject;  // RcmReject (enum_def): 直近に受理しなかった state_command の理由。0=なし, 1=WRONG_STATE, 2=READY_NOT_DONE, 3=NO_MOTOR_STATUS, 4=FAULT_ACTIVE。次にコマンドを受理すると 0 に戻る
    uint8_t reject_cmd;  // reject != 0 のとき、受理しなかった StateCommand の値
    uint8_t fault_axis;  // cause=FAULT のとき、フォルトを出した軸の番号 (255 = なし)
    uint8_t fault_code;  // cause=FAULT のとき、その軸の AxisAct.fault の生値
    uint8_t flags;  // ビットフラグ (enum_def の rcm_flag)。bit0 = RUN で run_command をパススルー中 (RUN なのに 0 = この RUN でまだ通しておらず、READY の最終姿勢を保持している)。以下は robot_config に fixed_motor_state があるときだけ: bit1 = ff_torque が届いている, bit2 = 直近の run_command を通さなかった, bit3 = SERVO_ON 受理後、保持位置にする motor_status を待っている。bit4 = 直近の gain_command を受け付けなかった (fixed_motor_state によらない)
    uint32_t trip_mask;  // トルクリミットに連続で当たった軸 (bit i = 軸 i)。|torque| >= torque_limit が 100 tick 続くと立ち、SERVO_ON の受理まで残る
    uint32_t reject_count;  // 受理しなかった state_command の累計 (同じ拒否が続いても変化で検出できるように)
    double progress;  // READY の初期姿勢移動の進捗 0..1 (READY 以外: RUN は 1、それ以外は 0)
};
static_assert(sizeof(RcmStatus) == 24, "RcmStatus size mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, state) == 0, "RcmStatus.state offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, ready_done) == 1, "RcmStatus.ready_done offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, cause) == 2, "RcmStatus.cause offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, reject) == 3, "RcmStatus.reject offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, reject_cmd) == 4, "RcmStatus.reject_cmd offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, fault_axis) == 5, "RcmStatus.fault_axis offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, fault_code) == 6, "RcmStatus.fault_code offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, flags) == 7, "RcmStatus.flags offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, trip_mask) == 8, "RcmStatus.trip_mask offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, reject_count) == 12, "RcmStatus.reject_count offset mismatch vs command_data.json");
static_assert(offsetof(RcmStatus, progress) == 16, "RcmStatus.progress offset mismatch vs command_data.json");

