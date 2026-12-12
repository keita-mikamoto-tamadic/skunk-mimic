#pragma once
// frame_ik — 汎用フレーム位置 IK (Pinocchio)。stabilizer/posture_ik の汎用版。
// モデル (URDF / MJCF、拡張子で判別) の 1 自由度関節の集合を未知数、指定フレームの 3D 位置を拘束として、
// 毎制御周期 1 反復の減衰付き最小二乗で解く:  Δq = Jᵀ (J Jᵀ + λI)⁻¹ (target − pos)
// 冗長自由度 (関節数 > 3) は最小ノルム解になる (Isaac Lab の Newton IK / diff IK と同系)。
// 前提は固定ベース。使い方は rsarm_controller (Load → q を実測で初期化 → 毎周期 Step)

#include <string>
#include <vector>
#include <algorithm>

#include <Eigen/Core>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>

class FrameIk {
public:
    struct Config {
        std::string model_path;            // 解決済みパス (.urdf / .xml = MJCF)
        std::vector<std::string> joints;   // 未知数にする 1 自由度関節 (軸順)
        std::string frame;                 // 目標フレーム名 (URDF link / MJCF body)
    };

    // モデルを読み込み関節・フレームを解決する。失敗時 false + err
    bool Load(const Config& cfg, std::string* err);
    bool loaded() const { return loaded_; }
    int joint_count() const { return static_cast<int>(joint_ids_.size()); }

    // q (joints 順) でのフレーム位置 [m]
    Eigen::Vector3d FramePos(const Eigen::VectorXd& q);
    // 任意フレームの位置 (作業空間の幾何計算用。存在しなければ false)
    bool FramePosByName(const std::string& name, const Eigen::VectorXd& q,
                        Eigen::Vector3d* out);

    // 減衰付き LS 1 反復: q を target へ近づけて更新し、更新前の残差ノルム [m] を返す。
    // ステップは max_step [rad] でクランプ、各関節はモデルのリミットでクランプ。
    // q_rest を渡すと、余った自由度 (フレーム位置に効かない向き) を q_rest へ寄せる項を足す:
    //   Δq += (I − Jᵀ (J Jᵀ + λI)⁻¹ J) · rest_gain · (q_rest − q)      (rest_gain: 1 反復で縮める割合 0..1)
    double Step(const Eigen::Vector3d& target, Eigen::VectorXd& q,
                double max_step = 0.05, double damping = 1e-4,
                const Eigen::VectorXd* q_rest = nullptr, double rest_gain = 0.0);

    // q (joints 順) で姿勢を保持するのに要る重力トルク [Nm] (joints 順、モデルの関節の向き)。
    // モデルの質量・重心 (URDF の <inertial>) から計算する
    Eigen::VectorXd GravityTorque(const Eigen::VectorXd& q);

    // 関節 i のリミットを [lo, hi] との共通部分に狭める (robot_config の機械リミットを IK に効かせる。
    // URDF 側のリミットが広い / 無いモデルでも Step がストッパー角を超えた解を出さないように)
    void NarrowLimit(int i, double lo, double hi) {
        lower_[i] = std::max(lower_[i], lo);
        upper_[i] = std::min(upper_[i], hi);
    }

    // 関節リミット (モデルの値を NarrowLimit で狭めたもの。無ければ ±inf)
    double lower(int i) const { return lower_[i]; }
    double upper(int i) const { return upper_[i]; }

private:
    void SetQ(const Eigen::VectorXd& q);

    bool loaded_ = false;
    pinocchio::Model model_;
    pinocchio::Data data_;
    Eigen::VectorXd q_full_;
    pinocchio::FrameIndex frame_id_ = 0;
    std::vector<pinocchio::JointIndex> joint_ids_;
    std::vector<int> idx_q_, idx_v_;
    std::vector<double> lower_, upper_;
    Eigen::MatrixXd J6_;   // 作業用 (6 x nv)
};
