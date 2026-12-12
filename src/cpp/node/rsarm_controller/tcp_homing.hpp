#pragma once
// tcp_homing — 初期姿勢への移動 (READY と、run mode の home_command)。TCP を初期姿勢の TCP 位置へ直線・
// 最小ジャークで運び、毎周期 frame_ik を 1 反復する。余った自由度はヌル空間で初期姿勢の関節角へ寄せ、関節角まで
// 一致してから到達とする。関節角を直接補間しない理由は rsarm_controller.md「初期姿勢への移動」

#include <algorithm>

#include <Eigen/Core>

#include "../../lib/frame_ik.hpp"

class TcpHoming {
public:
    enum class Result { kMoving, kArrived, kFailed };

    // from: 今の指令姿勢の TCP、to: 初期姿勢の TCP、duration: TCP の移動時間 [s]
    void Start(const Eigen::Vector3d& from, const Eigen::Vector3d& to, double duration) {
        from_ = from;
        to_ = to;
        T_ = std::max(duration, 1e-3);
        t_ = 0.0;
    }

    // 1 周期進める: q (指令関節角) を更新し、v にその時間微分を入れる。
    // kArrived で q は q_home に一致 (v = 0)。kFailed は移動時間 + kSettleTime を過ぎても関節角が
    // q_home に合わないとき (関節リミットに掛かった等)。q はその時点の指令のまま
    Result Step(FrameIk& ik, const Eigen::VectorXd& q_home, double dt,
                Eigen::VectorXd& q, Eigen::VectorXd& v) {
        t_ += dt;
        const double s = std::min(t_ / T_, 1.0);
        const double shape = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
        const Eigen::Vector3d target = from_ + (to_ - from_) * shape;

        Eigen::VectorXd q_new = q;
        ik.Step(target, q_new, std::min(kMaxStep, kMaxJointVel * dt), kDamping,
                &q_home, shape * std::min(dt / kRestTime, 1.0));
        if (dt > 1e-4) v = (q_new - q) / dt;
        else v.setZero();
        q = q_new;

        if (s >= 1.0 && (q - q_home).cwiseAbs().maxCoeff() < kArriveTol) {
            q = q_home;
            v.setZero();
            return Result::kArrived;
        }
        return (t_ > T_ + kSettleTime) ? Result::kFailed : Result::kMoving;
    }

private:
    static constexpr double kMaxStep = 0.05;      // [rad] IK 1 反復のステップ上限 (テレオペと同じ)
    static constexpr double kDamping = 1e-4;      // IK の減衰 (同上)
    static constexpr double kMaxJointVel = 2.0;   // [rad/s] 関節速度 (4 軸のノルム) の上限。超える分は TCP が経路に遅れて追う
    static constexpr double kRestTime = 0.25;     // [s] 余った自由度を初期姿勢へ寄せる時定数
    static constexpr double kArriveTol = 1e-3;    // [rad] 全軸がこれ以内で到達 (残りは指令をそろえる)
    static constexpr double kSettleTime = 2.0;    // [s] 移動時間の後、到達を待つ上限

    Eigen::Vector3d from_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d to_ = Eigen::Vector3d::Zero();
    double T_ = 1.0;
    double t_ = 0.0;
};
