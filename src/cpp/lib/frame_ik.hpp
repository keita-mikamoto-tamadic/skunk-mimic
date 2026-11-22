#pragma once
// frame_ik — 汎用フレーム位置 IK (Pinocchio、減衰付き最小二乗)。
//
// stabilizer/posture_ik (重心拘束・2 未知数の専用 IK) の汎用版: 任意のモデル
// (URDF / MuJoCo MJCF、拡張子で判別) を読み、指定した 1 自由度関節集合を未知数、
// 指定フレームの 3D 位置を拘束として、毎制御周期 1 反復の減衰付き LS で解く。
//   Δq = Jᵀ (J Jᵀ + λI)⁻¹ (target − pos)
// 冗長自由度 (関節数 > 3) は最小ノルム解に落ちる (Isaac Lab の Newton IK / diff IK と
// 同系)。関節リミットはモデルから読んでクランプ、1 反復のステップ幅も制限する。
//
// 前提: 固定ベース (ベースが動くロボットはモデル側でベースを world 固定にしておく)。
// 使い方 (rsarm_controller 参照):
//   FrameIk ik;
//   ik.Load({.model_path=..., .joints={"shoulder_pitch",...}, .frame="tcp"}, &err);
//   Eigen::VectorXd q = ...;                 // 実測で初期化 (warm start)
//   ik.Step(target, q);                      // 毎周期 1 反復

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
    // ステップは max_step [rad] でクランプ、各関節はモデルのリミットでクランプ
    double Step(const Eigen::Vector3d& target, Eigen::VectorXd& q,
                double max_step = 0.05, double damping = 1e-4);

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
