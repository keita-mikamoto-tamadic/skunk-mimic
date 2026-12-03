// stabilizer: IMU とモータ状態から run_command を作るバランス制御ノード (RUN の間だけ出す)。
// 詳細は stabilizer.md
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

    // 走行指令。300 ms 途絶えたら 0 として扱う (stabilizer.md「走行指令の途絶」)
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

                // EKF は状態によらず常に更新する (stabilizer.md「並進速度の推定 (EKF)」)
                if (wheel_r != SIZE_MAX) {
                    double pitch = imu_data.pitch;
                    double pitch_rate = imu_data.gy;
                    double ax_forward = imu_data.ax * std::cos(pitch)
                                      + imu_data.az * std::sin(pitch);
                    // 非有限値は EKF を壊したままにするので、入力を確かめ、壊れたら Init で立て直す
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

                        // 観測 = 重心の対地前進速度: v_body = r*ω + (r + L*cosφ)*φ̇、φ̇ = -gy
                        // (式の導出と符号の根拠は stabilizer.md「観測の式」)
                        double wheel_vel_avg =
                            (motor_status[wheel_r].velocity + motor_status[wheel_l].velocity) / 2.0;
                        const double pitch_dot = -pitch_rate;
                        double v_body = kWheelRadius * wheel_vel_avg
                                      + (kWheelRadius + kCoMHeight * std::cos(pitch)) * pitch_dot;
                        // 車輪が無応答 (fault=255) なら「観測なし」。Predict だけで繋ぐ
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
