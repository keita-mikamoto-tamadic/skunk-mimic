// src/cpp/lib/robot_info.hpp
#pragma once

#include <chrono>
#include <exception>
#include <iostream>
#include <optional>
#include <string>

#include "dora-node-api.h"
#include "robot_config.hpp"

// robot_info: robot_control_manager が配る設定 (robot_config の JSON)。
//
// ROBOT_CONFIG を読むのは robot_control_manager だけで、既定値を埋めた JSON 全体を
// robot_info (UTF-8 の JSON を UInt8 の配列で) として起動直後と 1 秒ごとに出す
// (dora には後から繋いだ相手へ最後の値を渡す仕組みが無いので、定期的に出し直す)。
// 他のノードは dataflow の yaml で
//     inputs:
//       robot_info: robot_control_manager/robot_info
// を繋ぎ、init_dora_node() の後に ReceiveRobotConfig で最初の 1 通を受け取ってから動き始める。
// 2 通目以降はふつうの入力として届くが、使わない (設定は起動中に変わらない)。
constexpr const char* kRobotInfo = "robot_info";

// 最初の robot_info が届くまで待ち、その JSON 文字列を返す。
//   - 待っている間に届いた他の入力は読み捨てる (設定が無いと解釈できないため)
//   - 停止要求、全入力の終了、robot_control_manager の異常終了なら nullopt (呼び側は終了する)
//   - 待ちが続くときは 5 秒ごとにその旨を出す (robot_control_manager のいない dataflow の発見用)
// who はログに出すノード名。
inline std::optional<std::string> WaitRobotInfo(DoraNode& node, const char* who)
{
    using Clock = std::chrono::steady_clock;
    auto next_log = Clock::now() + std::chrono::seconds(5);
    while (true) {
        // 入力が流れ続けるノード (タイマーを持つ DCM など) でも出るよう、イベントの種類に関係なく時刻で出す
        if (Clock::now() >= next_log) {
            next_log += std::chrono::seconds(5);
            std::cerr << who << ": robot_info を待っています (robot_control_manager が動いていて、"
                      << "yaml で robot_info が繋がっていますか)" << std::endl;
        }
        auto event = next_event_timeout(node.events, 500);
        const auto type = event_type(event);
        if (type == DoraEventType::Input) {
            try {
                DoraInput input = event_as_input(std::move(event));
                if (std::string(input.id) == kRobotInfo) {
                    return std::string(input.data.begin(), input.data.end());
                }
            } catch (const std::exception&) {
                // UInt8 以外の入力 (このリポジトリには無い) は捨てる
            }
            continue;
        }
        if (type == DoraEventType::Stop || type == DoraEventType::AllInputsClosed) {
            std::cerr << who << ": robot_info を受け取る前に停止しました" << std::endl;
            return std::nullopt;
        }
        if (type == DoraEventType::NodeFailed) {
            try {
                DoraNodeFailed failed = event_as_node_failed(std::move(event));
                for (const auto& id : failed.affected_input_ids) {
                    if (std::string(id) == kRobotInfo) {
                        std::cerr << who << ": robot_info を出すノード ("
                                  << std::string(failed.source_node_id) << ") が異常終了しました: "
                                  << std::string(failed.error) << std::endl;
                        return std::nullopt;
                    }
                }
            } catch (const std::exception&) {
            }
            continue;
        }
    }
}

// robot_info を待って RobotConfig にする (ノードの起動時に 1 回呼ぶ)。
// config が空のときは exit_code で終了する: 0 = 停止要求など (正常)、1 = 受け取った設定を読めない
struct ReceivedRobotConfig {
    std::optional<RobotConfig> config;
    int exit_code = 0;
};

inline ReceivedRobotConfig ReceiveRobotConfig(DoraNode& node, const char* who)
{
    ReceivedRobotConfig out;
    const auto text = WaitRobotInfo(node, who);
    if (!text) return out;
    try {
        out.config = robot_config::Parse(*text);
    } catch (const std::exception& e) {
        std::cerr << who << ": robot_info を読めません: " << e.what() << std::endl;
        out.exit_code = 1;
    }
    return out;
}
