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
#include "../../lib/robot_info.hpp"

// RCM は RT 化しない (試して戻した): proc は安定するが wait (motor_status の
// 配送待ち 4〜7ms) は縮まず制御遅延は変わらない一方、RT 優先度が daemon の
// 配送スレッドを追い出して CAN 周期側を遅らせる要因にしかならないため。
//
// robot_config を読むのはこのノードだけ。config パスは環境変数 ROBOT_CONFIG で指定する (必須)。
// 相対パスは robot_config::ResolveConfigPath がリポジトリルート基準で解決する。
// 読んだ設定 (既定値を埋めた JSON 全体) は robot_info として起動直後と 1 秒ごとに配り、
// 他のノードはそれを受け取ってから動き始める (dora には後から繋いだ相手へ最後の値を渡す
// 仕組みが無く、dataflow の外のツールも読むので、定期的に出す)。

// 入出力ID
constexpr const char* kInputStateCommand  = "state_command";
constexpr const char* kInputWatchdog      = "watchdog";
constexpr const char* kInputMotorStatus   = "motor_status";
constexpr const char* kInputRunCommand    = "run_command";
constexpr const char* kInputFfTorque      = "ff_torque";    // AxisFeedforward[] (rcm_motor_state 指定時)
constexpr const char* kInputGainCommand   = "gain_command"; // AxisGain[] (RCM が作る指令のゲインを変える)
constexpr const char* kInputRobotInfoTick = "robot_info_tick"; // robot_info を出し直すタイマー (1 秒)
constexpr const char* kOutputMotorCommands  = "motor_commands";
constexpr const char* kOutputStateStatus    = "state_status";
constexpr const char* kOutputRcmStatus      = "rcm_status";   // RcmStatus (state_status の詳細版)
// 出力 robot_info (kRobotInfo、lib/robot_info.hpp): 設定の JSON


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
    // 設定の読み込みと検証は dora に繋ぐ前に行う。不正なら (ファイルが無い、形が違う、RCM の
    // 前提を満たさない = 例: 車輪に ready_hold が無い) ここで終了し、dataflow の起動そのものが
    // 失敗する (他のノードが robot_info を待ち続ける状態にしない)。
    std::string robot_info;   // 既定値を埋めた JSON (他のノードへ配る)
    RobotConfig config;
    RobotControlManager sm;
    try {
        robot_info = robot_config::LoadNormalized(robot_config::ResolveConfigPath());
        config = robot_config::Parse(robot_info);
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
    SendText(node, kRobotInfo, robot_info);

    // Step() に渡す dt = 前の motor_status からの実経過時間。DCM の tick (mimic 3 ms /
    // rsarm 2 ms) を仮定しないので、READY の所要時間は tick によらず interpolation_time になる。
    // 配送が詰まって間が空いても一度に進む量は kDtMax まで (指令の飛び防止)。
    constexpr double kDtMax = 0.02;
    bool have_step_time = false;
    auto last_step_time = std::chrono::steady_clock::now();

    // state_status の送信間引き (変化時 + キープアライブ)
    State last_sent_state = State::OFF;
    int status_decim = 0;

    // rcm_status: 中身が変わったとき + 50 ms ごと (READY の進捗表示用)。
    // 進捗は毎 tick 変わるので変化判定からは外す (毎 tick 送ると state_status と同じく
    // WiFi 越しの購読者への転送で daemon が詰まる)。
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
                      << " axes) — 送信側の軸数がこの設定と違う?" << std::endl;
        }
    };

    // 受信レート計測 (診断用): motor_status を実際に何件/秒受け取れているかを
    // 1 秒ごとにログ出力する。DCM は 333Hz で送っているので、それを大きく
    // 下回れば daemon での配送落ち (queue 溢れ) が起きている。
    // 補間は motor_status の到着回数で進むため、落ちると補間が遅く/カクつく。
    // gap = 「前の motor_status 到着 → 次の到着」の最大。これを
    //   proc = 制御計算〜送信完了 (RCM 自身の処理時間) と
    //   wait = 送信完了 → 次イベント取り出し (next() で待っていた時間 = 配送 + スケジューリング)
    // に分解して、どちらが gap を作っているかを見る。
    // transit = 送信側 (DCM) が付けた HLC タイムスタンプ → RCM が next() で
    // 手にした時刻。同一ホストなので CLOCK_REALTIME 共通で直接引ける。
    // wait と違い「経路にかかった時間」だけを切り出す (RCM の処理や起床の待ちを
    // 含まない)。metadata.timestamp は uhlc の NTP64 (上位 32bit = UNIX 秒、
    // 下位 32bit = 秒の 1/2^32)。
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
                // state_status は変化時 + キープアライブ (~10Hz) のみ。
                // 毎イベント (333Hz) 送ると、WiFi 越しの購読者 (robot_web_gui)
                // への転送が daemon を詰まらせ motor_status に 30ms 超の穴が開き、
                // 下の watchdog が誤発動する (実測 max 48ms)。
                if (sm.GetState() != last_sent_state || ++status_decim >= 33) {
                    last_sent_state = sm.GetState();
                    status_decim = 0;
                    ZeroCopySendStruct(node, kOutputStateStatus, sm.GetState());
                }
                publish_rcm_status();
            }
            else if (id == kInputRobotInfoTick) {
                SendText(node, kRobotInfo, robot_info);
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
