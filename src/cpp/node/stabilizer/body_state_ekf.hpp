#pragma once
#include "kalman_filter/kalman_filter.h"

// 車体の並進状態の推定 (カルマンフィルタ)。状態 [p, v]、入力 ax_forward、観測 v_body。
// 観測の式は stabilizer.md「並進速度の推定 (EKF)」
class BodyStateEkf {
public:
    static constexpr size_t DIM_X = 2;  // [p, v]
    static constexpr size_t DIM_Z = 1;  // [v_body]

    void Init();
    void Predict(float dt, float ax_forward);
    void Correct(float v_body);

    float est_position() const { return kf_.vecX()(0); }
    float est_velocity() const { return kf_.vecX()(1); }

private:
    kf::KalmanFilter<DIM_X, DIM_Z> kf_;
    kf::Matrix<DIM_X, DIM_X> matQ_;
    kf::Matrix<DIM_Z, DIM_Z> matR_;
};
