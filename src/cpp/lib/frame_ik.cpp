#include "frame_ik.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include <pinocchio/parsers/urdf.hpp>
#include <pinocchio/parsers/mjcf.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>

namespace {

bool EndsWith(const std::string& s, const std::string& suf) {
    return s.size() >= suf.size() && s.compare(s.size() - suf.size(), suf.size(), suf) == 0;
}

}  // namespace

bool FrameIk::Load(const Config& cfg, std::string* err) {
    loaded_ = false;
    try {
        model_ = pinocchio::Model();
        if (EndsWith(cfg.model_path, ".urdf")) {
            pinocchio::urdf::buildModel(cfg.model_path, model_);       // 固定ベース
        } else {
            pinocchio::mjcf::buildModel(cfg.model_path, model_);       // 固定ベース MJCF
        }
    } catch (const std::exception& e) {
        if (err) *err = "failed to parse model '" + cfg.model_path + "': " + e.what();
        return false;
    }

    joint_ids_.clear(); idx_q_.clear(); idx_v_.clear(); lower_.clear(); upper_.clear();
    for (const auto& name : cfg.joints) {
        if (!model_.existJointName(name)) {
            if (err) *err = "joint '" + name + "' not found in model (robot_config の軸名 = モデル関節名 規約を確認)";
            return false;
        }
        const auto j = model_.getJointId(name);
        if (model_.nqs[j] != 1 || model_.nvs[j] != 1) {
            if (err) *err = "joint '" + name + "' is not a 1-DoF joint";
            return false;
        }
        joint_ids_.push_back(j);
        idx_q_.push_back(model_.idx_qs[j]);
        idx_v_.push_back(model_.idx_vs[j]);
        double lo = model_.lowerPositionLimit[model_.idx_qs[j]];
        double hi = model_.upperPositionLimit[model_.idx_qs[j]];
        if (!std::isfinite(lo) || std::abs(lo) > 1e6) lo = -std::numeric_limits<double>::infinity();
        if (!std::isfinite(hi) || std::abs(hi) > 1e6) hi = std::numeric_limits<double>::infinity();
        lower_.push_back(lo);
        upper_.push_back(hi);
    }

    if (!model_.existFrame(cfg.frame)) {
        if (err) *err = "frame '" + cfg.frame + "' not found in model";
        return false;
    }
    frame_id_ = model_.getFrameId(cfg.frame);

    data_ = pinocchio::Data(model_);
    q_full_ = pinocchio::neutral(model_);
    J6_.setZero(6, model_.nv);
    loaded_ = true;
    return true;
}

void FrameIk::SetQ(const Eigen::VectorXd& q) {
    for (size_t i = 0; i < idx_q_.size(); ++i) q_full_[idx_q_[i]] = q[static_cast<int>(i)];
}

Eigen::Vector3d FrameIk::FramePos(const Eigen::VectorXd& q) {
    SetQ(q);
    pinocchio::forwardKinematics(model_, data_, q_full_);
    pinocchio::updateFramePlacement(model_, data_, frame_id_);
    return data_.oMf[frame_id_].translation();
}

bool FrameIk::FramePosByName(const std::string& name, const Eigen::VectorXd& q,
                             Eigen::Vector3d* out) {
    if (!model_.existFrame(name)) return false;
    const auto fid = model_.getFrameId(name);
    SetQ(q);
    pinocchio::forwardKinematics(model_, data_, q_full_);
    pinocchio::updateFramePlacement(model_, data_, fid);
    *out = data_.oMf[fid].translation();
    return true;
}

Eigen::VectorXd FrameIk::GravityTorque(const Eigen::VectorXd& q) {
    SetQ(q);
    const Eigen::VectorXd& g = pinocchio::computeGeneralizedGravity(model_, data_, q_full_);
    Eigen::VectorXd out(joint_count());
    for (int i = 0; i < joint_count(); ++i) out[i] = g[idx_v_[static_cast<size_t>(i)]];
    return out;
}

double FrameIk::Step(const Eigen::Vector3d& target, Eigen::VectorXd& q,
                     double max_step, double damping,
                     const Eigen::VectorXd* q_rest, double rest_gain) {
    SetQ(q);
    // フレーム位置 + ヤコビアン (LOCAL_WORLD_ALIGNED = world 軸基準の並進行)
    pinocchio::forwardKinematics(model_, data_, q_full_);
    pinocchio::updateFramePlacement(model_, data_, frame_id_);
    J6_.setZero();
    pinocchio::computeFrameJacobian(model_, data_, q_full_, frame_id_,
                                    pinocchio::LOCAL_WORLD_ALIGNED, J6_);

    const int n = joint_count();
    Eigen::Matrix<double, 3, Eigen::Dynamic> J(3, n);
    for (int i = 0; i < n; ++i) J.col(i) = J6_.block<3, 1>(0, idx_v_[i]);

    const Eigen::Vector3d r = target - data_.oMf[frame_id_].translation();
    // Δq = Jᵀ (J Jᵀ + λI)⁻¹ r — 3x3 の逆なので関節数によらず安価。
    // λ は特異姿勢 (伸び切り等) 近くでステップが暴れないための減衰
    const Eigen::Matrix3d A = J * J.transpose() + damping * Eigen::Matrix3d::Identity();
    const auto A_ldlt = A.ldlt();
    Eigen::VectorXd dq = J.transpose() * A_ldlt.solve(r);
    if (q_rest != nullptr && rest_gain > 0.0) {
        // 余った自由度 (フレーム位置を動かさない向き) だけで q_rest へ寄せる
        const Eigen::VectorXd z = rest_gain * (*q_rest - q);
        dq += z - J.transpose() * A_ldlt.solve(J * z);
    }

    const double norm = dq.norm();
    if (norm > max_step) dq *= max_step / norm;
    for (int i = 0; i < n; ++i) {
        q[i] = std::clamp(q[i] + dq[i], lower_[i], upper_[i]);
    }
    return r.norm();
}
