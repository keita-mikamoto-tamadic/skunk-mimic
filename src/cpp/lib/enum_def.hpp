#pragma once
#include <cstdint>
#include <optional>
#include <functional>
#include <string_view>

// モータ制御モード (通信先非依存)
enum class MotorState : uint8_t {
    OFF = 0,           // サーボ無効
    STOP = 1,          // 現在位置保持
    POSITION = 2,      // 位置制御
    VELOCITY = 3,      // 速度制御
    TORQUE = 4,        // トルク制御
    SET_POSITION = 5,  // エンコーダ位置リセット（OFF時のみ）
    CURRENT = 6,       // 電流制御
    VOLTAGE = 7,       // 電圧制御
    POSITION_PD = 8,   // 位置/速度PDゲイン+FFトルク（インピーダンス制御）
    // POSITION/VELOCITY は driver 層でインピーダンス系にマップ(moteus 互換)。
    // 下は FOCTIVE ネイティブのカスケードPID(moteus 非対応 → moteus では停止)。
    CASCADE_POS_PID = 9,   // 位置カスケードPID (FOCTIVE 専用)
    CASCADE_VEL_PID = 10,  // 速度カスケードPID (FOCTIVE 専用)
    // 上位の pos/vel/FFトルクをそのまま使うインピーダンス (FOCTIVE msg_bit 8、モータ側の
    // プロファイルなし。kd 項の基準 = ref_val_1)。補間を上位が持つノード用。moteus 非対応
    PURE_IMPEDANCE = 11
};

// MotorState の名前 (robot_config の JSON に書く綴り = enum 名) → 値。未知の名前は nullopt
inline std::optional<MotorState> MotorStateFromName(std::string_view name) {
    if (name == "OFF") return MotorState::OFF;
    if (name == "STOP") return MotorState::STOP;
    if (name == "POSITION") return MotorState::POSITION;
    if (name == "VELOCITY") return MotorState::VELOCITY;
    if (name == "TORQUE") return MotorState::TORQUE;
    if (name == "SET_POSITION") return MotorState::SET_POSITION;
    if (name == "CURRENT") return MotorState::CURRENT;
    if (name == "VOLTAGE") return MotorState::VOLTAGE;
    if (name == "POSITION_PD") return MotorState::POSITION_PD;
    if (name == "CASCADE_POS_PID") return MotorState::CASCADE_POS_PID;
    if (name == "CASCADE_VEL_PID") return MotorState::CASCADE_VEL_PID;
    if (name == "PURE_IMPEDANCE") return MotorState::PURE_IMPEDANCE;
    return std::nullopt;
}

// ステートマシンの状態
enum class State : uint8_t {
    OFF = 0,
    STOP = 1,
    READY = 2,
    RUN = 3
};

// 状態遷移コマンド (ref/ と同じ番号体系)
enum class StateCommand : uint8_t {
    STOP = 0,
    RUN = 1,
    SERVO_OFF = 2,
    SERVO_ON = 3,
    INIT_POSITION_RESET = 4,
    READY = 5
};

// RCM が state_command を受理しなかった理由 (RcmStatus.reject)
enum class RcmReject : uint8_t {
    NONE = 0,            // 受理
    WRONG_STATE = 1,     // 今の状態では受け付けないコマンド (未知のコマンド値を含む)
    READY_NOT_DONE = 2,  // RUN: READY の初期姿勢移動が終わっていない
    // 以下は robot_config に fixed_motor_state があるとき (RCM が保持位置を実測から取る) だけ
    NO_MOTOR_STATUS = 3, // SERVO_ON: motor_status を一度も受けていない /
                         // READY: SERVO_ON の後まだ motor_status が来ておらず保持位置が無い
    FAULT_ACTIVE = 4     // SERVO_ON: フォルト中の軸がある
};

// RCM が自分で状態を変えた理由 (RcmStatus.cause)
enum class RcmCause : uint8_t {
    NONE = 0,
    FAULT = 1,                 // 軸のフォルト → OFF (軸と生値は RcmStatus.fault_axis / fault_code)
    MOTOR_STATUS_TIMEOUT = 2,  // watchdog: motor_status が途絶えた → OFF
    RUN_COMMAND_TIMEOUT = 3    // RUN でパススルー中に run_command が途絶えた → STOP
};

// RcmStatus.flags のビット
namespace rcm_flag {
    // RUN で run_command をパススルー中。RUN なのに 0 = この RUN に入ってから
    // run_command がまだ届いておらず、READY の最終姿勢を保持している
    constexpr uint8_t kPassThrough = 1 << 0;
    // 以下は robot_config に fixed_motor_state があるときだけ立つ
    // ff_torque が届いている (直近 0.1 s 以内)。0 = 未受信か途絶 (途絶時は最後の値を使い続ける)
    constexpr uint8_t kFfFresh = 1 << 1;
    // 直近に届いた run_command を通さなかった (MotorState 違い・非有限値・RUN 最初の位置が
    // 保持位置から遠い)。通せるものが届くと落ちる
    constexpr uint8_t kRunCommandRejected = 1 << 2;
    // SERVO_ON を受理したが、保持位置にする motor_status をまだ待っている (指令は OFF のまま)
    constexpr uint8_t kHoldPending = 1 << 3;
    // 直近に届いた gain_command を受け付けなかった (OFF・READY の移動中・範囲外の値)。
    // 受け付けられるものが届くと落ちる
    constexpr uint8_t kGainCommandRejected = 1 << 4;
}

// フォルト判定関数型 (外部から注入)
// fault コードを受け取り、遷移先を返す。遷移不要なら nullopt。
using FaultEvaluator = std::function<std::optional<State>(uint8_t fault)>;

// 各軸のステータス
struct MotorStatus {
    double position;
    double velocity;
    double torque;
    uint8_t mode;
    uint8_t fault;
};