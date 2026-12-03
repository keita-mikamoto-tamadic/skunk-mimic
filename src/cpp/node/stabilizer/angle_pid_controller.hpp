#pragma once
#include <vector>
#include "controller.hpp"
#include "../../lib/pid.hpp"
#include "kalman_filter/kalman_filter.h"
#include "posture_ik.hpp"

// 倒立振子の二重ループ PID (外側: 速度 PI → 目標ピッチ、内側: 角度 PID → 車輪の速度指令)。
// 定数の意味と決め方は stabilizer.md「angle_pid」
class AnglePidController : public Controller {
public:
    explicit AnglePidController(const RobotConfig& config);

    void Reset() override;
    void Update(const std::vector<AxisAct>& motor_status,
                const ImuData& imu_data,
                const BodyStateEkf& ekf) override;
    std::vector<AxisRef> Compute(const RobotConfig& config) override;
    void SetDriveCommand(const DriveCommand& cmd) override;

private:
    // PID 定数
    static constexpr double kTargetPitch = 0.165;
    // 内側ループのゲインは重心高さで Min→Max を線形補間する (姿勢 IK 無効時は常に Min)
    static constexpr double kAngleKpMin = 60.0;
    static constexpr double kAngleKpMax = 95.0;
    static constexpr double kAngleKiMin = 400.0;
    static constexpr double kAngleKiMax = 555.0;
    static constexpr double kAngleKd = 0.0;
    // I 項の積分クランプ (Min ゲイン時の値)。実行時は ki に反比例させて渡す
    static constexpr double kAngleMaxIntegral = 0.1;
    static constexpr double kAngleDDeadZone = 0.03;

    // 外側ループ (速度 → 目標角オフセット)。偏差は [m/s]
    static constexpr double kVelKp = 0.03;            // [rad/(m/s)] 速度 P。EKF が滑らかなので上げられる余地あり
    static constexpr double kVelKi = 0.006;          // [rad/m]  (= 位置帰還)
    static constexpr double kVelMaxIntegral = 0.39;  // [m] = 積分 (走行距離) の上限
    // 外側ループのエンコーダ帰還 ω → m/s の換算半径 (main.cpp の EKF と同じ値)
    static constexpr double kFeedbackWheelRadius = 0.07795;

    static constexpr double kMaxAngleOffset = 0.05;
    static constexpr double kMaxWheelSpeed = 30.0;
    // 前後の走行指令のフルスケール [m/s]。正規化 -1..1 から物理速度への変換はここだけ
    static constexpr double kMaxDriveVel = 0.6;
    // 旋回のフルスケール [rad/s]: 左右ホイールに ±この値まで差動で足す
    static constexpr double kMaxYawWheelDiff = 0.5;
    static constexpr double kTickSec = 0.003;
    // 姿勢 (重心高さ): レートのフルスケール [m/s] と、初期姿勢からの上昇量の上限 [m]
    static constexpr double kMaxComHeightVel = 0.015;
    static constexpr double kMaxComRise = 0.08;
    static constexpr double kPostureMaxStep = 0.02;   // IK 1 反復あたりの関節角ステップ上限 [rad]

    Pid angle_pid_;
    Pid velocity_pid_;

    size_t wheel_r_ = SIZE_MAX;
    size_t wheel_l_ = SIZE_MAX;

    std::vector<AxisAct> motor_status_;
    double pitch_ = 0.0;
    double pitch_rate_ = 0.0;
    double est_velocity_ = 0.0;    // EKF の並進速度 [m/s] (外側ループの帰還)
    double drive_forward_ = 0.0;   // 外側ループの目標並進速度 [m/s]
    double drive_yaw_ = 0.0;       // 左右ホイールへの差動 [rad/s] (右旋回が正のつもり)
    std::vector<AxisRef> run_command_;

    // 姿勢 (重心高さ)。posture_ik_ が読めていれば有効。無効なら hip/knee は initial_position 固定
    bool posture_enabled_ = false;
    PostureIk posture_ik_;
    size_t hip_r_ = SIZE_MAX, knee_r_ = SIZE_MAX, hip_l_ = SIZE_MAX, knee_l_ = SIZE_MAX;
    double hip_init_ = 0.0, knee_init_ = 0.0;   // initial_position (左右同じ前提)
    double h0_ = 0.0;              // 初期姿勢での重心高さ (車軸基準) [m] = 指令の下限
    double h_cmd_ = 0.0;           // 目標重心高さ [m]
    double height_rate_ = 0.0;     // [m/s]
    double hip_cmd_ = 0.0, knee_cmd_ = 0.0;   // IK 解 (左右同じ値を出す)
    int posture_log_countdown_ = 0;
};
