// device_control_manager: tick ごとにモータと送受信して motor_status を出す。
// IMU の中継と FOCTIVE の設定・キャプチャ要求も受け持つ。詳細は device_control_manager.md
#include <iostream>
#include <map>
#include <memory>
#include <vector>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include "dora-node-api.h"
#include <pthread.h>
#include <sched.h>

#include "../../lib/robot_config.hpp"
#include "../../lib/shm_data_format.hpp"
#include "../../lib/dora_helpers.hpp"
#include "../../interface/motor_driver.hpp"
#include "../../driver/moteus_can_driver.hpp"
#include "../../driver/foctive_can_driver.hpp"
#include "../../driver/dummy_driver.hpp"

// 入出力ID
constexpr const char* kInputTick          = "tick";
constexpr const char* kInputMotorCommands = "motor_commands";
constexpr const char* kInputImuData       = "raw_imu";
constexpr const char* kInputSettingsRequest = "settings_request";
constexpr const char* kInputCaptureRequest  = "capture_request";
constexpr const char* kOutputMotorStatus  = "motor_status";
constexpr const char* kOutputImuData      = "imu_data";
constexpr const char* kOutputLatency      = "latency";
constexpr const char* kOutputSettingsResult = "settings_result";
constexpr const char* kOutputParamDump      = "param_dump";
constexpr const char* kOutputCaptureResult  = "capture_result";

// メインスレッドだけを SCHED_FIFO にする。init_dora_node() の後で呼ぶこと
// (device_control_manager.md「リアルタイム設定」)
static void SetRealtimePriority(int32_t priority) {
    struct sched_param param;
    param.sched_priority = priority;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) != 0) {
        std::cerr << "Warning: Failed to set RT priority (check limits.conf rtprio)" << std::endl;
    }
}

static std::unique_ptr<MotorDriver> CreateDriver(const std::string& transport,
                                                 const std::string& protocol) {
    if (transport == "dummy") {
        return std::make_unique<DummyDriver>();
    }
    if (protocol == "foctive") {
        return std::make_unique<FoctiveCanDriver>();
    }
    return std::make_unique<MoteusCanDriver>();
}

// CAN チャンネル 1 本ぶんのドライバと所属軸 (device_control_manager.md「複数チャンネル」)
struct ChannelBundle {
    std::string netdev;
    std::unique_ptr<MotorDriver> driver;
    std::vector<AxisConfig> axes;       // このチャネル所属の軸。ドライバには常にこの並びを渡す
    std::vector<size_t> global_index;   // per-ch 位置 j → config.axes の index
    std::vector<AxisRef> cmd_buf;       // SendCommands 用の再利用バッファ
};

int main() {
    // config は dora 接続前に読む (不正なら dataflow の起動を失敗させる)
    RobotConfig config;
    try {
        config = robot_config::LoadFromFile(robot_config::ResolveConfigPath());
    } catch (const std::exception& e) {
        std::cerr << "config rejected: " << e.what() << std::endl;
        return 1;
    }
    std::cout << config.robot_name
              << " (" << config.axes.size() << " axes)" << std::endl;

    auto node = init_dora_node();
    std::cout << "started" << std::endl;

    // dora ランタイム生成後にメインスレッドだけ RT 化
    SetRealtimePriority(80);

    // ドライバ初期化: comm_ch 毎に 1 インスタンス
    std::vector<ChannelBundle> channels(config.comm_ch.size());
    for (size_t ch = 0; ch < channels.size(); ++ch) {
        channels[ch].netdev = config.comm_ch[ch];
        channels[ch].driver = CreateDriver(config.transport, config.protocol);
    }
    for (size_t i = 0; i < config.axes.size(); ++i) {
        auto& b = channels[config.axes[i].comm_ch];  // 範囲は Parse で検証済み
        b.axes.push_back(config.axes[i]);
        b.global_index.push_back(i);
    }
    std::map<int, MotorDriver*> driver_by_device;  // settings dispatch 用
    for (auto& b : channels) {
        b.cmd_buf.resize(b.axes.size());
        if (b.axes.empty()) {
            std::cerr << "Warning: comm_ch " << b.netdev
                      << " has no axes" << std::endl;
        }
        for (const auto& ax : b.axes) {
            driver_by_device[ax.device_id] = b.driver.get();
        }
        std::string device =
            (config.transport == "dummy") ? "dummy" : b.netdev;
        if (!b.driver->Open(device)) {
            std::cerr << "failed to open " << device << std::endl;
            return 1;
        }
        std::cout << config.transport << " opened: " << device
                  << " (" << b.axes.size() << " axes)" << std::endl;
    }

    const size_t axis_count = config.axes.size();

    // コマンドバッファ
    std::vector<AxisRef> latest_commands(axis_count);
    bool has_new_commands = false;
    bool have_commands = false;            // 一度でも指令を受けたか
    std::vector<uint8_t> logged_states;    // 変化検出してログを間引く用 (motor_state のみ)

    // moteus は指令が途切れると watchdog で止まるので、毎 tick 最新の指令を送り直す
    const bool resend_commands = (config.protocol != "foctive");

    // 通信途絶の判定 (device_control_manager.md「通信途絶の判定」): 軸ごとに連続無応答を数え、
    // 閾値未満は直前の値で埋める。全軸が閾値以上ならバス途絶として指令を全 OFF にする
    constexpr int kNoResponseTicks = 33;  // ≒ 100ms @3ms tick
    std::vector<int> axis_silent_ticks(axis_count, 0);   // 連続無応答 (安全判定用、応答で 0 に戻る)
    std::vector<int> axis_dropped_total(axis_count, 0);  // 累積無応答回数 (観測用、戻らない)
    std::vector<AxisAct> last_good_acts(axis_count);
    bool bus_lost = false;

    // レイテンシ計測
    int can_count = 0;
    long can_sum = 0;
    long can_max = 0;
    // motor_status の send_output の所要時間 (1 秒窓の avg / max を latency に載せる)
    long send_sum = 0, send_max = 0;
    int send_count = 0;
    double send_avg_last = 0, send_max_last = 0;
    auto send_window_start = std::chrono::steady_clock::now();
    std::chrono::steady_clock::time_point status_send_time;
    bool status_pending = false;
    int ctrl_count = 0;
    long ctrl_sum = 0;
    long ctrl_max = 0;

    while (true) {
        auto event = node.events->next();
        auto type = event_type(event);

        if (type == DoraEventType::Stop ||
            type == DoraEventType::AllInputsClosed) {
            for (auto& b : channels) {
                if (!b.axes.empty()) b.driver->SendAllOff(b.axes);
            }
            std::cout << "stopping (all axes OFF)" << std::endl;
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

            // 以下は Arrow Import が必要
            auto import_result = arrow::ImportArray(&c_array, &c_schema);
            if (!import_result.ok()) continue;
            auto arr = std::static_pointer_cast<arrow::UInt8Array>(
                import_result.ValueOrDie());

            // IMU の中継: コピーしてから再送する (受信した Arrow をそのまま戻すと中身がゼロになる)
            if (id == kInputImuData) {
                ImuData imu = ReceiveStructArray<ImuData>(arr, 1)[0];
                ZeroCopySendStruct(node, kOutputImuData, imu);
            }
            else if (id == kInputMotorCommands) {
                // 制御側計測: motor_status 送信 → motor_commands 受信
                if (status_pending) {
                    long us = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - status_send_time).count();
                    status_pending = false;
                    ctrl_sum += us;
                    if (us > ctrl_max) ctrl_max = us;
                    ctrl_count++;
                }
                latest_commands = ReceiveStructArray<AxisRef>(arr, axis_count);
                has_new_commands = true;
                have_commands = true;
                if (bus_lost) {
                    // 途絶中は何が来ても OFF (復帰時の初回フレームを OFF に保つ)
                    for (auto& c : latest_commands) {
                        c = AxisRef{};
                        c.motor_state = MotorState::OFF;
                    }
                }
                // 指令が届いたことの確認ログ。motor_state が変わったときだけ出す
                {
                    std::vector<uint8_t> states(latest_commands.size());
                    for (size_t i = 0; i < states.size(); ++i)
                        states[i] = static_cast<uint8_t>(latest_commands[i].motor_state);
                    if (states != logged_states) {
                        logged_states = states;
                        std::cout << "recv motor_commands: states=[";
                        for (size_t i = 0; i < states.size(); ++i)
                            std::cout << (i ? "," : "") << static_cast<int>(states[i]);
                        std::cout << "] ref0=" << latest_commands[0].ref_val << std::endl;
                    }
                }
            }
            else if (id == kInputTick) {
                auto t0 = std::chrono::steady_clock::now();

                // 送信は全チャネル先出し (バス往復をオーバーラップさせる)
                const bool send_cmd =
                    has_new_commands || (resend_commands && have_commands);
                for (auto& b : channels) {
                    if (b.axes.empty()) continue;
                    if (send_cmd) {
                        for (size_t j = 0; j < b.axes.size(); ++j) {
                            b.cmd_buf[j] = latest_commands[b.global_index[j]];
                        }
                        b.driver->SendCommands(b.cmd_buf, b.axes);
                    } else {
                        b.driver->SendQueries(b.axes);
                    }
                }
                has_new_commands = false;

                // 受信: 全チャネル共通の 2 ms 締め切り + 各チャネル最低 1 ms
                std::vector<AxisAct> acts(axis_count);  // 未返信軸はゼロのまま
                const auto rx_deadline = t0 + std::chrono::milliseconds(2);
                for (auto& b : channels) {
                    if (b.axes.empty()) continue;
                    long remaining_ms =
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            rx_deadline - std::chrono::steady_clock::now()).count();
                    if (remaining_ms < 1) remaining_ms = 1;
                    auto part = b.driver->ReceiveStatus(
                        b.axes, static_cast<int>(remaining_ms));
                    for (size_t j = 0; j < b.axes.size(); ++j) {
                        acts[b.global_index[j]] = part[j];  // 全体順に再構成
                    }
                }

                // 途絶判定: 閾値未満の無応答は直前の値で埋め、閾値以上で fault=255 を通す
                size_t axes_lost = 0;
                for (size_t i = 0; i < axis_count; ++i) {
                    if (acts[i].fault == MotorDriver::kFaultNoResponse) {
                        ++axis_dropped_total[i];
                        if (++axis_silent_ticks[i] < kNoResponseTicks) {
                            acts[i] = last_good_acts[i];  // 取りこぼし: 前回値
                        } else {
                            ++axes_lost;                  // 本当に途絶
                        }
                    } else {
                        axis_silent_ticks[i] = 0;
                        last_good_acts[i] = acts[i];
                    }
                    // 観測用: 無応答の累積回数 (255 で飽和)。安全判定には使わない
                    acts[i].silent_ticks = static_cast<uint8_t>(
                        axis_dropped_total[i] > 255 ? 255 : axis_dropped_total[i]);
                }
                if (axes_lost == axis_count && axis_count > 0) {
                    if (!bus_lost) {
                        bus_lost = true;
                        for (auto& c : latest_commands) {
                            c = AxisRef{};
                            c.motor_state = MotorState::OFF;
                        }
                        std::cerr << "CAN bus lost (all axes silent for "
                                  << kNoResponseTicks << " ticks) -> holding ALL OFF"
                                  << std::endl;
                    }
                } else if (bus_lost && axes_lost == 0) {
                    bus_lost = false;
                    std::cout << "CAN bus recovered (commands held at OFF until "
                                 "new motor_commands arrive)" << std::endl;
                }

                // CAN レイテンシ計測
                long us = std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - t0).count();
                can_sum += us;
                if (us > can_max) can_max = us;
                can_count++;

                // latency データ送信
                LatencyData latency;
                latency.can_avg_us = (can_count > 0) ? static_cast<double>(can_sum) / can_count : 0;
                latency.can_max_us = static_cast<double>(can_max);
                latency.ctrl_avg_us = (ctrl_count > 0) ? static_cast<double>(ctrl_sum) / ctrl_count : 0;
                latency.ctrl_max_us = static_cast<double>(ctrl_max);
                latency.send_avg_us = send_avg_last;   // 直前 1 秒窓の値
                latency.send_max_us = send_max_last;
                ZeroCopySendStruct(node, kOutputLatency, latency);

                auto t_send0 = std::chrono::steady_clock::now();
                ZeroCopySendStructArray(node, kOutputMotorStatus, acts);
                status_send_time = std::chrono::steady_clock::now();
                status_pending = true;
                {
                    long su = std::chrono::duration_cast<std::chrono::microseconds>(
                        status_send_time - t_send0).count();
                    send_sum += su; if (su > send_max) send_max = su; ++send_count;
                    if (std::chrono::duration_cast<std::chrono::milliseconds>(
                            status_send_time - send_window_start).count() >= 1000) {
                        send_avg_last = send_count ? static_cast<double>(send_sum) / send_count : 0;
                        send_max_last = static_cast<double>(send_max);
                        send_sum = 0; send_max = 0; send_count = 0;
                        send_window_start = status_send_time;
                    }
                }
            }
            else if (id == kInputCaptureRequest) {
                // RAM キャプチャ (FOCTIVE の電流ステップ応答)。サーボ OFF 前提で、終わるまでループは止まる
                CaptureRequest req = ReceiveStructArray<CaptureRequest>(arr, 1)[0];
                CaptureResult res{};
                res.channel = req.channel;
                auto it = driver_by_device.find(req.device_id);
                if (it == driver_by_device.end()) {
                    std::cerr << "capture_request: unknown device_id "
                              << static_cast<int>(req.device_id) << std::endl;
                } else {
                    constexpr size_t kCap = sizeof(res.data) / sizeof(res.data[0]);
                    const uint16_t num = static_cast<uint16_t>(
                        req.num_samples < kCap ? req.num_samples : kCap);
                    bool ok = it->second->RamCapture(
                        req.device_id, req.channel, num, req.cur_d, req.cur_q,
                        res.data, kCap, &res.count, 2000);
                    res.ok = ok ? 1 : 0;
                    // ドライバが Idle を送った軸は保持指令も OFF に揃える
                    for (size_t i = 0; i < axis_count; ++i) {
                        if (config.axes[i].device_id == req.device_id) {
                            latest_commands[i] = AxisRef{};
                            latest_commands[i].motor_state = MotorState::OFF;
                        }
                    }
                    std::cout << "ram capture: device " << static_cast<int>(req.device_id)
                              << " ch=" << static_cast<int>(req.channel)
                              << " got " << res.count << "/" << num
                              << (ok ? "" : " (incomplete)") << " -> idle" << std::endl;
                }
                ZeroCopySendStruct(node, kOutputCaptureResult, res);
            }
            else if (id == kInputSettingsRequest) {
                // 設定モード要求(サーボOFF前提)。cmd で dispatch。
                SettingsRequest req = ReceiveStructArray<SettingsRequest>(arr, 1)[0];
                SettingsResult res{};
                res.cmd = req.cmd;
                res.param_index = req.param_index;

                // device_id からチャンネルのドライバを解決
                auto it = driver_by_device.find(req.device_id);
                if (it == driver_by_device.end()) {
                    std::cerr << "settings_request: unknown device_id "
                              << req.device_id << std::endl;
                    res.ok = 0;
                    ZeroCopySendStruct(node, kOutputSettingsResult, res);
                    continue;
                }
                MotorDriver* driver = it->second;

                switch (req.cmd) {
                    case 1: {  // 電気角キャリブ (モータが回る)。volt_d は req.value に float ビットで載る
                        // 待ち時間 30 s の根拠は device_control_manager.md「設定・キャプチャ要求」
                        float volt_d;
                        std::memcpy(&volt_d, &req.value, 4);
                        float pos = 0;
                        bool ok = driver->Calibrate(
                            req.device_id, volt_d, &pos, 30000);
                        res.ok = ok ? 1 : 0;
                        std::memcpy(&res.value, &pos, 4);  // 完了時の機械角
                        break;
                    }
                    case 3: {  // 摩擦キャリブ (無負荷・自由回転で約 40 秒)。推定値は応答に載らない
                        bool ok = driver->FrictionCalibrate(req.device_id, 60000);
                        res.ok = ok ? 1 : 0;
                        break;
                    }
                    case 110: {  // 現在位置を任意の値として設定
                        // target_pos は req.value に float ビットで載っている
                        float target;
                        std::memcpy(&target, &req.value, 4);
                        float offset = 0;
                        bool ok = driver->AnyValPosOffset(
                            req.device_id, target, &offset, 50);
                        res.ok = ok ? 1 : 0;
                        std::memcpy(&res.value, &offset, 4);  // 適用 offset
                        break;
                    }
                    case 111:    // 現在位置を pos_out_mx として設定 (上端ストッパー)
                    case 112: {  // 現在位置を pos_out_mn として設定 (下端ストッパー)
                        float offset = 0;
                        bool ok = driver->PosOutOffset(
                            req.device_id, req.cmd == 111, &offset, 50);
                        res.ok = ok ? 1 : 0;
                        std::memcpy(&res.value, &offset, 4);  // 適用 offset
                        break;
                    }
                    case 104: {  // 個別パラメータ読み出し
                        uint8_t val[4] = {0};
                        bool ok = driver->ReadParam(
                            req.device_id, req.param_index, val, 10);
                        res.ok = ok ? 1 : 0;
                        std::memcpy(&res.value, val, 4);
                        break;
                    }
                    case 102: {  // 全パラメータ読み出し(マルチフレーム)
                        // 全 scalar + LUT を ParamScalarsに受け取り param_dump で送る
                        ParamScalars dump{};
                        bool ok = driver->ReadAllParams(
                            req.device_id, reinterpret_cast<uint8_t*>(&dump), 100);
                        res.ok = ok ? 1 : 0;
                        if (ok) ZeroCopySendStruct(node, kOutputParamDump, dump);
                        break;
                    }
                    case 103: {  // 個別パラメータ設定(書き込み)
                        uint8_t oldval[4] = {0};
                        uint8_t newval[4] = {0};
                        bool ok = driver->WriteParam(
                            req.device_id, req.param_index,
                            reinterpret_cast<const uint8_t*>(&req.value),
                            oldval, newval, 10);
                        res.ok = ok ? 1 : 0;
                        std::memcpy(&res.value, newval, 4);      // after (new)
                        std::memcpy(&res.old_value, oldval, 4);  // before (old)
                        break;
                    }
                    case 100: {  // 全パラメータセーブ(EEPROM)
                        // EEPROM 書込で時間がかかるので長めの timeout
                        bool ok = driver->SaveAllParams(req.device_id, 200);
                        res.ok = ok ? 1 : 0;
                        break;
                    }
                    case 101: {  // 全パラメータ初期値ロード(返信は初期値, cmd=102と同形)
                        ParamScalars dump{};
                        bool ok = driver->LoadDefaultParams(
                            req.device_id, reinterpret_cast<uint8_t*>(&dump), 100);
                        res.ok = ok ? 1 : 0;
                        if (ok) ZeroCopySendStruct(node, kOutputParamDump, dump);
                        break;
                    }
                    default:
                        res.ok = 0;  // 未対応 cmd
                        break;
                }
                ZeroCopySendStruct(node, kOutputSettingsResult, res);
            }
        }
    }

    return 0;
}
