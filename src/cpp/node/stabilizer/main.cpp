// src/cpp/node/stabilizer/main.cpp
// バランス制御ノード: IMU + モーター状態から run_command を生成
// state_status が RUN の時のみ制御計算＋送信
// Controller 実装は robot_config の motion_task.controller.type で選択
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>
#include <cstdlib>
#include "dora-node-api.h"
#include "../../lib/shm_data_format.hpp"
#include "../../lib/enum_def.hpp"
#include "../../lib/robot_config.hpp"
#include "../../lib/dora_helpers.hpp"
#include "controller.hpp"
#include "angle_pid_controller.hpp"
#include "lqr_controller.hpp"
#include "body_state_ekf.hpp"

// config パスは環境変数 ROBOT_CONFIG で指定する (必須)。読むのは device.motor の軸、model.mjcf、
// motion_task.controller。相対パスは robot_config::ResolveConfigPath がリポジトリルート基準で解決する。

// 入出力ID
constexpr const char* kInputMotorStatus  = "motor_status";
constexpr const char* kInputImuData      = "imu_data";
constexpr const char* kInputStateStatus  = "state_status";
constexpr const char* kInputDriveCommand = "drive_command";
constexpr const char* kOutputRunCommand  = "run_command";
constexpr const char* kOutputEstState    = "estimated_state";

// コントローラ生成
static std::unique_ptr<Controller> CreateController(
    const std::string& name, const RobotConfig& config) {
    if (name == "angle_pid") {
        return std::make_unique<AnglePidController>(config);
    }
    if (name == "lqr") {
        return std::make_unique<LqrController>(config);
    }
    std::cerr << "unknown controller: " << name
              << ", falling back to angle_pid" << std::endl;
    return std::make_unique<AnglePidController>(config);
}

int main() {
    // config は dora 接続前に読む (設定の誤りで dataflow の起動そのものを失敗させる)
    RobotConfig config;
    try {
        config = robot_config::LoadFromFile(robot_config::ResolveConfigPath());
    } catch (const std::exception& e) {
        std::cerr << "config rejected: " << e.what() << std::endl;
        return 1;
    }

    auto node = init_dora_node();
    std::cout << "started" << std::endl;

    const size_t axis_count = config.axes.size();
    std::cout << config.robot_name
              << " (" << axis_count << " axes)" << std::endl;

    auto controller = CreateController(config.controller, config);
    std::cout << "controller: " << config.controller << std::endl;

    // 状態
    State state = State::OFF;
    State prev_state = State::OFF;
    ImuData imu_data = {};

    // 走行指令 (dualsense_input など)。300ms 途絶で 0 扱い — 送り側が
    // 生きていれば ~50Hz で来る。パッド切断時は送り側が 0 を送るが、
    // プロセスごと死んだ場合 (SIGKILL 等) はそれも来ないため受け側でも守る
    DriveCommand drive_command = {};
    auto last_drive_rx = std::chrono::steady_clock::time_point{};
    constexpr auto kDriveTimeout = std::chrono::milliseconds(300);

    // EKF: コントローラ非依存のボディ状態推定
    BodyStateEkf ekf;
    ekf.Init();
    constexpr uint8_t kNoResponse = 255;   // DCM の無応答マーカー (fault/mode/drops = 255)
    unsigned ekf_reject_count = 0;
    constexpr double kWheelRadius = 0.07795;
    constexpr double kCoMHeight = 0.2484;
    constexpr double kTickSec = 0.003;

    // ホイール軸インデックス
    size_t wheel_r = SIZE_MAX, wheel_l = SIZE_MAX;
    for (size_t i = 0; i < axis_count; i++) {
        if (config.axes[i].name == "wheel_r") wheel_r = i;
        if (config.axes[i].name == "wheel_l") wheel_l = i;
    }

    while (true) {
        auto event = node.events->next();
        auto type = event_type(event);

        if (type == DoraEventType::Stop ||
            type == DoraEventType::AllInputsClosed) {
            std::cout << "stopping" << std::endl;
            break;
        }

        if (type == DoraEventType::Input) {
            struct ArrowArray c_array;
            struct ArrowSchema c_schema;
            auto info = event_as_arrow_input_with_info(
                std::move(event),
                reinterpret_cast<uint8_t*>(&c_array),
                reinterpret_cast<uint8_t*>(&c_schema));
            std::string id(info.id);

            auto import_result = arrow::ImportArray(&c_array, &c_schema);
            if (!import_result.ok()) continue;
            auto arr = std::static_pointer_cast<arrow::UInt8Array>(
                import_result.ValueOrDie());

            if (id == kInputStateStatus) {
                state = ReceiveValue<State>(arr);
                if (state == State::RUN && prev_state != State::RUN) {
                    controller->Reset();
                    std::cout << "RUN: controller reset" << std::endl;
                }
                prev_state = state;
            }
            else if (id == kInputDriveCommand) {
                drive_command = ReceiveStructArray<DriveCommand>(arr, 1)[0];
                last_drive_rx = std::chrono::steady_clock::now();
            }
            else if (id == kInputImuData) {
                auto imu_vec = ReceiveStructArray<ImuData>(arr, 1);
                imu_data = imu_vec[0];
            }
            else if (id == kInputMotorStatus) {
                auto motor_status = ReceiveStructArray<AxisAct>(arr, axis_count);

                // EKF 更新 (コントローラ非依存、状態にもよらず常時)。
                // 入力は IMU (常時) とホイール速度 (moteus はサーボ OFF でもエンコーダを
                // 返す) なので、OFF/STOP で止める理由がない。静止時のドリフト観察にも
                // 常時更新が要る。CAN 無応答の軸は「観測なし」として Correct を飛ばす
                if (wheel_r != SIZE_MAX) {
                    double pitch = imu_data.pitch;
                    double pitch_rate = imu_data.gy;
                    double ax_forward = imu_data.ax * std::cos(pitch)
                                      + imu_data.az * std::sin(pitch);
                    // 非有限値は EKF を永久に汚染する (NaN は Predict/Correct で消えない)。
                    // 入力を検査し、それでも状態が壊れたら Init で立て直す
                    const bool imu_ok = std::isfinite(pitch) && std::isfinite(pitch_rate)
                                     && std::isfinite(ax_forward);
                    const bool wheels_ok =
                        std::isfinite(motor_status[wheel_r].velocity) &&
                        std::isfinite(motor_status[wheel_l].velocity) &&
                        motor_status[wheel_r].fault != kNoResponse &&
                        motor_status[wheel_l].fault != kNoResponse;
                    if (!imu_ok) {
                        if (ekf_reject_count++ % 333 == 0)
                            std::cerr << "EKF: non-finite IMU input rejected (pitch=" << pitch
                                      << " gy=" << pitch_rate << " ax_f=" << ax_forward << ")" << std::endl;
                    } else {
                        ekf.Predict(static_cast<float>(kTickSec),
                                    static_cast<float>(ax_forward));

                        // 観測: 重心の対地前進速度 (前 = +ω の向き = PID と同じ frame)。
                        //   motor_status.velocity はエンコーダ値 = 車体に対するホイールの
                        //   相対角速度なので、対地では車体のピッチ回転 φ̇ が加わる:
                        //     車軸の対地速度  = r * (ω + φ̇)
                        //     重心はさらに    + L * cosφ * φ̇  (ピッチで重心が前後に動く分)
                        //   → v_body = r*ω + (r + L*cosφ) * φ̇
                        //   (以前は r*φ̇ が抜けていて、1 rad/s あたり 7.8 cm/s の系統誤差だった)
                        //
                        //   φ̇ = -gy。IMU の gy は d(pitch)/dt と符号が逆 (Spresense firmware の
                        //   角速度と quaternion の軸規約の違い。取り付け回転は両方に同じく掛かるので
                        //   config では直らない)。実機で確認済み (2026-08-29): +gy のまま入れると
                        //   車体を前に倒したとき vel が負に振れる。angle_pid が D 項に -pitch_rate_ を
                        //   渡しているのも同じ理由と思われる
                        double wheel_vel_avg =
                            (motor_status[wheel_r].velocity + motor_status[wheel_l].velocity) / 2.0;
                        const double pitch_dot = -pitch_rate;
                        double v_body = kWheelRadius * wheel_vel_avg
                                      + (kWheelRadius + kCoMHeight * std::cos(pitch)) * pitch_dot;
                        // ホイールが CAN 無応答 (fault=255, velocity=0) のときは「静止観測」
                        // ではなく「観測なし」。Predict だけで繋ぐ
                        if (wheels_ok) ekf.Correct(static_cast<float>(v_body));
                    }
                    if (!std::isfinite(ekf.est_velocity()) || !std::isfinite(ekf.est_position())) {
                        std::cerr << "EKF: state became non-finite, re-initializing" << std::endl;
                        ekf.Init();
                    }
                }

                // EstimatedState は常に送信
                EstimatedState est_state = {};
                est_state.velocity = static_cast<double>(ekf.est_velocity());
                est_state.position = static_cast<double>(ekf.est_position());
                SendStruct(node, kOutputEstState, est_state);

                // RUNのみ: 制御出力
                if (state != State::RUN) continue;

                if (std::chrono::steady_clock::now() - last_drive_rx > kDriveTimeout) {
                    drive_command = {};
                }
                controller->SetDriveCommand(drive_command);
                controller->Update(motor_status, imu_data, ekf);
                auto run_command = controller->Compute(config);
                ZeroCopySendStructArray(node, kOutputRunCommand, run_command);
            }
        }
    }

    std::cout << "finished" << std::endl;
    return 0;
}
