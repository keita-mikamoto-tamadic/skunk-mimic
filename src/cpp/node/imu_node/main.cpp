// src/cpp/node/imu_node/main.cpp
#include "dora-node-api.h"
#include "../../driver/spresense_imu.hpp"
#include "../../lib/robot_config.hpp"
#include "../../lib/shm_data_format.hpp"
#include "../../lib/dora_helpers.hpp"
#include "../../lib/robot_info.hpp"
#include <iostream>

static constexpr const char* kOutputImuData = "raw_imu";

int main() {
    auto node = init_dora_node();
    std::cout << "started" << std::endl;

    // 取り付け回転 (imu.mount_rpy_deg) は robot_control_manager が配る設定から取る。
    // 届くまで待つ (入力 robot_info を yaml で繋ぐこと)
    const auto received = ReceiveRobotConfig(node, "imu_node");
    if (!received.config) return received.exit_code;
    const std::array<double, 3> mount_rpy = received.config->imu_mount_rpy_deg;
    std::cout << received.config->robot_name << std::endl;

    // IMU 初期化
    SpresenseImu imu("/dev/ttyUSB0", 921600);
    imu.SetMountRotation(mount_rpy[0], mount_rpy[1], mount_rpy[2]);
    if (!imu.Open("/dev/ttyUSB0")) {
        std::cerr << "Failed to open IMU, continuing without sensor" << std::endl;
    } else {
        std::cout << "IMU initialized successfully" << std::endl;
    }

    // イベントループ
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

            // Arrow C Data Interface の規約で c_array/c_schema の解放責務は
            // 受け取ったこちら側にある。他ノードは ImportArray が所有権ごと
            // 引き取るが、ここは tick の中身 (タイムスタンプ) を使わないので
            // 直接 release を呼ぶ。呼ばないと 1 イベント ~190B が毎回漏れ、
            // 333Hz で ~3.7MB/分 → 長時間運転で OOM (実測で特定済み)
            if (c_array.release)  c_array.release(&c_array);
            if (c_schema.release) c_schema.release(&c_schema);

            if (id == "tick") {
                // 最新の IMU データを取得して送信
                ImuData data = imu.GetLatestData();
                ZeroCopySendStruct(node, kOutputImuData, data);
            }
        }
    }

    // クリーンアップ
    imu.Close();
    std::cout << "finished" << std::endl;
    return 0;
}
