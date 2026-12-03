#include <algorithm>
#include <chrono>
#include <cstring>
#include <ctime>
#include <exception>
#include <iostream>
#include <string>
#include <vector>
#include <cstdlib>
#include "dora-node-api.h"
#include "robot_control_manager.hpp"
#include "../../lib/robot_config.hpp"
#include "../../lib/fault_evaluator.hpp"
#include "../../lib/dora_helpers.hpp"

// RCM は RT 化しない (試して戻した。README.md「実装上の決めごと」)

// 入出力ID
constexpr const char* kInputStateCommand  = "state_command";
constexpr const char* kInputWatchdog      = "watchdog";
constexpr const char* kInputMotorStatus   = "motor_status";
constexpr const char* kInputRunCommand    = "run_command";
constexpr const char* kInputFfTorque      = "ff_torque";    // AxisFeedforward[] (fixed_motor_state 指定時)
constexpr const char* kInputGainCommand   = "gain_command"; // AxisGain[] (RCM が作る指令のゲインを変える)
constexpr const char* kOutputMotorCommands  = "motor_commands";
constexpr const char* kOutputStateStatus    = "state_status";
constexpr const char* kOutputRcmStatus      = "rcm_status";   // RcmStatus (state_status の詳細版)


static const char* StateName(State s) {
    switch (s) {
        case State::OFF:   return "OFF";
        case State::STOP:  return "STOP";
        case State::READY: return "READY";
        case State::RUN:   return "RUN";
    }
    return "?";
}

int main() {
    // 設定の読み込みと検証は dora に繋ぐ前に行う (不正なら dataflow の起動が失敗する)
    RobotConfig config;
    RobotControlManager sm;
    try {
        config = robot_config::LoadFromFile(robot_config::ResolveConfigPath());
        sm.Configure(config, MakeFaultEvaluator(config.protocol));
    } catch (const std::exception& e) {
        std::cerr << "config rejected: " << e.what() << std::endl;
        return 1;
    }
    std::cout << "loaded config: "
              << config.robot_name << " ("
              << config.axes.size() << " axes)" << std::endl;

    auto node = init_dora_node();
    std::cout << "started" << std::endl;

    // Step() に渡す dt = 前の motor_status からの実経過時間 (DCM の tick を仮定しない)。上限は kDtMax
    constexpr double kDtMax = 0.02;
    bool have_step_time = false;
    auto last_step_time = std::chrono::steady_clock::now();

    // state_status の送信間引き (変化時 + キープアライブ)
    State last_sent_state = State::OFF;
    int status_decim = 0;

    // rcm_status: 中身が変わったとき + 50 ms ごと。毎 tick 変わる progress は変化の判定から外す
    RcmStatus last_rcm_status{};
    bool rcm_status_sent = false;
    auto last_rcm_status_time = std::chrono::steady_clock::now();
    auto publish_rcm_status = [&]() {
        const RcmStatus status = sm.GetStatus();
        RcmStatus now_key = status, last_key = last_rcm_status;
        now_key.progress = 0.0;
        last_key.progress = 0.0;
        const bool changed = !rcm_status_sent ||
            std::memcmp(&now_key, &last_key, sizeof(RcmStatus)) != 0;
        const auto now = std::chrono::steady_clock::now();
        if (!changed && now - last_rcm_status_time < std::chrono::milliseconds(50)) return;
        last_rcm_status = status;
        rcm_status_sent = true;
        last_rcm_status_time = now;
        ZeroCopySendStruct(node, kOutputRcmStatus, status);
    };

    // サイズの合わない入力は捨てる (ゼロ埋めで受けない)。ログは初回と 1000 件ごと
    long size_mismatch_count = 0;
    auto warn_size_mismatch = [&](const std::string& id, long got, size_t expected) {
        if (size_mismatch_count++ % 1000 == 0) {
            std::cerr << "dropped " << id << ": size " << got << " B, expected "
                      << expected << " B (" << sm.GetAxisCount()
                      << " axes) — ROBOT_CONFIG が送信側と違う?" << std::endl;
        }
    };

    // 受信計測 (診断用): 1 秒ごとに "motor_status rx:" をログに出す。gap / proc / wait / transit の
    // 定義と読み方は docs/rt_meas.md §1-1。transit に使う metadata.timestamp は uhlc の NTP64
    // (上位 32 bit = UNIX 秒、下位 32 bit = 秒の 1/2^32)
    long rx_count = 0;
    long rx_gap_max_us = 0;
    long proc_max_us = 0, proc_sum_us = 0;
    long wait_max_us = 0, wait_sum_us = 0;
    long transit_max_us = 0, transit_sum_us = 0;
    auto rx_last = std::chrono::steady_clock::now();
    auto rx_window_start = rx_last;
    auto proc_end = rx_last;  // 直前の motor_status 処理が終わった時刻
    auto ntp64_now_us = []() -> long {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        return static_cast<long>(ts.tv_sec) * 1000000L + ts.tv_nsec / 1000L;
    };
    auto ntp64_to_us = [](uint64_t ntp) -> long {
        uint64_t sec = ntp >> 32;
        uint64_t frac = ntp & 0xffffffffULL;
        return static_cast<long>(sec) * 1000000L
             + static_cast<long>((frac * 1000000ULL) >> 32);
    };

    while (true) {
        auto event = node.events->next();
        auto type = event_type(event);
        auto t_recv = std::chrono::steady_clock::now();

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

            if (id == kInputStateCommand) {
                if (arr->length() < 1) {
                    warn_size_mismatch(id, arr->length(), 1);
                    continue;
                }
                auto cmd = ReceiveValue<StateCommand>(arr);

                const State old_state = sm.GetState();
                const RcmReject reject = sm.HandleStateCommand(cmd);
                if (reject == RcmReject::READY_NOT_DONE) {
                    std::cout << "RUN rejected: READY not complete"
                              << std::endl;
                } else {
                    std::cout << "cmd=" << (int)arr->Value(0)
                              << ": " << StateName(old_state)
                              << " -> " << StateName(sm.GetState()) << std::endl;
                }

                // 起動シーケンス: SERVO_ON 直後に初回 motor_commands を出力
                // （DCM が motor_status を返す → 以降 motor_status 駆動ループ）
                if (sm.GetState() == State::STOP) {
                    sm.Step(0.0);
                    ZeroCopySendStructArray(node, kOutputMotorCommands, sm.GetCommands());
                    ZeroCopySendStruct(node, kOutputStateStatus, sm.GetState());
                }
                publish_rcm_status();   // 受理・拒否の結果をすぐ返す
            }
            else if (id == kInputMotorStatus) {
                const auto acts = ReceiveStructArrayExact<AxisAct>(arr, sm.GetAxisCount());
                if (!acts) {
                    warn_size_mismatch(id, arr->length(), sm.GetAxisCount() * sizeof(AxisAct));
                    continue;
                }
                // 受信レート計測 (gap / wait / transit)
                {
                    long gap = std::chrono::duration_cast<std::chrono::microseconds>(t_recv - rx_last).count();
                    long wait = std::chrono::duration_cast<std::chrono::microseconds>(t_recv - proc_end).count();
                    if (rx_count > 0) {
                        if (gap > rx_gap_max_us) rx_gap_max_us = gap;
                        if (wait > wait_max_us) wait_max_us = wait;
                        wait_sum_us += wait;
                    }
                    long transit = ntp64_now_us() - ntp64_to_us(info.metadata->timestamp());
                    if (transit > transit_max_us) transit_max_us = transit;
                    transit_sum_us += transit;
                    rx_last = t_recv;
                    ++rx_count;
                }
                // motor_status 駆動: ステータス更新 → 制御計算 → コマンド出力
                const double dt = have_step_time
                    ? std::clamp(std::chrono::duration<double>(t_recv - last_step_time).count(),
                                 0.0, kDtMax)
                    : 0.0;
                last_step_time = t_recv;
                have_step_time = true;
                sm.UpdateMotorStatus(*acts);
                sm.Step(dt);
                ZeroCopySendStructArray(node, kOutputMotorCommands, sm.GetCommands());
                // 処理時間 (取り出し → motor_commands 送信完了)
                {
                    proc_end = std::chrono::steady_clock::now();
                    long proc = std::chrono::duration_cast<std::chrono::microseconds>(proc_end - t_recv).count();
                    proc_sum_us += proc;
                    if (proc > proc_max_us) proc_max_us = proc;
                    long win = std::chrono::duration_cast<std::chrono::milliseconds>(proc_end - rx_window_start).count();
                    if (win >= 1000) {
                        long n = rx_count ? rx_count : 1;
                        std::cout << "motor_status rx: " << rx_count << "/s"
                                  << "  gap max " << rx_gap_max_us
                                  << "  proc avg " << proc_sum_us / n << " max " << proc_max_us
                                  << "  wait avg " << wait_sum_us / n << " max " << wait_max_us
                                  << "  transit avg " << transit_sum_us / n << " max " << transit_max_us
                                  << " (us)" << std::endl;
                        rx_count = 0; rx_gap_max_us = 0; proc_max_us = 0; proc_sum_us = 0;
                        wait_max_us = 0; wait_sum_us = 0; transit_max_us = 0; transit_sum_us = 0;
                        rx_window_start = proc_end;
                    }
                }
                // state_status は変化時 + 約 10 Hz だけ送る (毎回送ると daemon が詰まる。
                // README.md「実装上の決めごと」)
                if (sm.GetState() != last_sent_state || ++status_decim >= 33) {
                    last_sent_state = sm.GetState();
                    status_decim = 0;
                    ZeroCopySendStruct(node, kOutputStateStatus, sm.GetState());
                }
                publish_rcm_status();
            }
            else if (id == kInputWatchdog) {
                // ウォッチドッグ: 前回の watchdog 以降 motor_status が途絶えていたら OFF
                if (sm.OnWatchdog()) {
                    std::cerr << "watchdog: motor_status timeout -> OFF"
                              << std::endl;
                    ZeroCopySendStructArray(node, kOutputMotorCommands, sm.GetCommands());
                    ZeroCopySendStruct(node, kOutputStateStatus, sm.GetState());
                    publish_rcm_status();
                }
            }
            else if (id == kInputRunCommand) {
                const auto refs = ReceiveStructArrayExact<AxisRef>(arr, sm.GetAxisCount());
                if (!refs) {
                    warn_size_mismatch(id, arr->length(), sm.GetAxisCount() * sizeof(AxisRef));
                    continue;
                }
                sm.UpdateRunCommand(*refs);
            }
            else if (id == kInputFfTorque) {
                const auto ff = ReceiveStructArrayExact<AxisFeedforward>(arr, sm.GetAxisCount());
                if (!ff) {
                    warn_size_mismatch(id, arr->length(),
                                       sm.GetAxisCount() * sizeof(AxisFeedforward));
                    continue;
                }
                sm.UpdateFfTorque(*ff);
            }
            else if (id == kInputGainCommand) {
                const auto gains = ReceiveStructArrayExact<AxisGain>(arr, sm.GetAxisCount());
                if (!gains) {
                    warn_size_mismatch(id, arr->length(), sm.GetAxisCount() * sizeof(AxisGain));
                    continue;
                }
                sm.UpdateGainCommand(*gains);  // 次の motor_status の指令から反映
                publish_rcm_status();          // 受け付けなかった場合をすぐ返す
            }
        }
    }

    return 0;
}
