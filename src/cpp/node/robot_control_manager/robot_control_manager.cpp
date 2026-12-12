#include "robot_control_manager.hpp"
#include <cmath>
#include <iostream>
#include <algorithm>
#include <stdexcept>

namespace {

// |torque| >= torque_limit がこの tick 数続いたら「トルクリミットに当たった」とみなす
constexpr int kTorqueLimitThreshold = 100;

// fixed_motor_state 指定時: RUN で最初に通す run_command の位置が、保持中の指令位置から
// これより離れていたら通さない [rad] (位置指令の飛びがそのままトルクになるため)
constexpr double kRunEntryMaxJump = 0.05;

// ff_torque がこの秒数届かなければ「途絶」とみなす (RcmStatus.flags の kFfFresh が落ちる)。
// 値は最後に届いたものを使い続ける (README.md「Dora I/O」)
constexpr double kFfStaleSec = 0.1;

// gain_command で設定できる kp / kd scale の上限 (下限は 0)。run_command のゲインには掛けない
constexpr double kGainScaleMax = 2.0;

// ready_by_run_command 指定時: 通した run_command が全軸で initial_position からこれ以内 [rad]、
// 速度参照がこれ以内 [rad/s] なら、READY の移動完了とする
constexpr double kReadyArriveTol = 1e-6;
// 同: 移動中に出す進捗の上限 (1.0 は完了の意味なので、着くまでは届かせない)
constexpr double kReadyProgressCap = 0.99;
// 同: READY に入ってから run_command がこの秒数届かなければ、待っていることをログに出す (1 回)
constexpr double kReadyWaitLogSec = 1.0;

// RCM がこの config で安全に動けるかを起動時に確かめる。満たさなければ例外。
void ValidateConfig(const RobotConfig& config) {
    const bool host = config.fixed_motor_state.has_value();
    const std::string who = "robot_control_manager: ";

    if (config.protocol == "foctive" && !host) {
        // FOCTIVE ドライバは MotorState::STOP を idle (脱力) として送る。保持にならない
        throw std::runtime_error(
            who + "protocol \"foctive\" needs \"fixed_motor_state\" (e.g. \"PURE_IMPEDANCE\"): "
            "the FOCTIVE driver sends MotorState::STOP as idle, so STOP would not hold");
    }
    if (config.protocol == "moteus" && host) {
        // moteus 変換は PURE_IMPEDANCE などを電流カットにする
        throw std::runtime_error(
            who + "\"fixed_motor_state\" is not supported with protocol \"moteus\"");
    }
    if (host && *config.fixed_motor_state != MotorState::PURE_IMPEDANCE) {
        throw std::runtime_error(
            who + "\"fixed_motor_state\" must be \"PURE_IMPEDANCE\" (the only supported value)");
    }

    if (config.ready_by_run_command && !host) {
        // 既定方式の READY はモータ側のプロファイルに任せる。外から軌道を入れる経路は無い
        throw std::runtime_error(
            who + "\"ready_by_run_command\" needs \"fixed_motor_state\"");
    }

    for (const auto& ax : config.axes) {
        if (host) {
            if (ax.ready_hold) {
                throw std::runtime_error(
                    who + "axis '" + ax.name + "': \"ready_hold\" cannot be used with "
                    "\"fixed_motor_state\" (every axis must use the one MotorState)");
            }
            // RUN の位置指令をこの範囲に収めるので、範囲として成立していること
            if (!(ax.mech_lim_min < ax.mech_lim_max) ||
                ax.initial_position < ax.mech_lim_min ||
                ax.initial_position > ax.mech_lim_max) {
                throw std::runtime_error(
                    who + "axis '" + ax.name + "': needs mech_lim_min < mech_lim_max with "
                    "initial_position inside (run_command positions are clamped to it)");
            }
            if (!(ax.torque_limit > 0.0)) {  // NaN もここで落ちる
                throw std::runtime_error(
                    who + "axis '" + ax.name + "': torque_limit must be > 0 "
                    "(feed-forward torque is clamped to it)");
            }
            continue;
        }
        if (ax.ready_hold) {
            // READY の保持は ref_val 0 を出す。POSITION だと「0 rad へ動け」になってしまうので
            // 速度 0 の保持だけを受け付ける
            if (ax.ready_hold->motor_state != MotorState::VELOCITY) {
                throw std::runtime_error(
                    who + "axis '" + ax.name +
                    "' ready_hold.motor_state must be \"VELOCITY\"");
            }
            continue;
        }
        // READY で initial_position へ補間する軸。速度・加速度の上限はモータ側の
        // プロファイルが使うので、NaN (= 無制限) のまま位置指令を出さない。
        // 車輪のような連続回転軸に ready_hold を書き忘れた config もここで止まる。
        if (std::isnan(ax.velocity_limit) || std::isnan(ax.accel_limit)) {
            throw std::runtime_error(
                who + "axis '" + ax.name +
                "' is moved to initial_position in READY but has no velocity_limit / "
                "accel_limit (NaN). Set finite limits, or add \"ready_hold\" if the "
                "axis must not be interpolated (e.g. a wheel)");
        }
    }
}

} // namespace

RobotControlManager::RobotControlManager()
    : state_(State::OFF), interp_progress_(0.0),
      position_reset_pending_(false), run_command_fresh_(false),
      status_since_watchdog_(false), ff_age_(kFfStaleSec * 1e6) {}

void RobotControlManager::Configure(
    const RobotConfig& config, FaultEvaluator fault_evaluator) {
    ValidateConfig(config);
    config_ = config;
    axes_status_.resize(config.axes.size());
    fault_evaluator_ = std::move(fault_evaluator);
    start_positions_.resize(config.axes.size(), 0.0);
    torque_limit_count_.resize(config.axes.size(), 0);
    host_trajectory_ = config.fixed_motor_state.has_value();
    if (host_trajectory_) fixed_motor_state_ = *config.fixed_motor_state;
    ff_torque_.assign(config.axes.size(), 0.0);
    kp_set_.resize(config.axes.size());
    kd_set_.resize(config.axes.size());
    for (size_t i = 0; i < config.axes.size(); i++) {
        kp_set_[i] = config.axes[i].kp_scale;
        kd_set_[i] = config.axes[i].kd_scale;
    }

    // commands_ を config の値で初期化する。config は既定値で、固定値ではない (README.md「ゲイン」)
    commands_.resize(config.axes.size());
    for (size_t i = 0; i < config.axes.size(); i++) {
        commands_[i].velocity_limit = config.axes[i].velocity_limit;
        commands_[i].accel_limit = config.axes[i].accel_limit;
        commands_[i].torque_limit = config.axes[i].torque_limit;
        commands_[i].kp_scale = config.axes[i].kp_scale;
        commands_[i].kv_scale = config.axes[i].kd_scale;
        commands_[i].motor_state = MotorState::OFF;
        commands_[i].ref_val = 0.0;
    }

    run_command_.resize(config.axes.size());
}

RcmReject RobotControlManager::HandleStateCommand(StateCommand cmd) {
    const RcmReject reject = ApplyStateCommand(cmd);
    last_reject_ = reject;
    if (reject != RcmReject::NONE) {
        last_reject_cmd_ = static_cast<uint8_t>(cmd);
        ++reject_count_;
    } else if (cmd == StateCommand::SERVO_ON) {
        // サーボを入れ直した = 前回の停止理由は確認済み。記録を消す
        cause_ = RcmCause::NONE;
        fault_axis_ = 255;
        fault_code_ = 0;
        trip_mask_ = 0;
        gain_command_rejected_ = false;
    }
    return reject;
}

RcmReject RobotControlManager::ApplyStateCommand(StateCommand cmd) {
    switch (cmd) {
        case StateCommand::SERVO_ON:
            if (state_ != State::OFF) return RcmReject::WRONG_STATE;
            if (host_trajectory_) {
                // 保持位置は実測から取るので、実測が無い・フォルト中なら入れない
                if (!have_status_) return RcmReject::NO_MOTOR_STATUS;
                if (fault_active_) return RcmReject::FAULT_ACTIVE;
                state_ = State::STOP;
                // 指令は OFF のまま。次に届く motor_status の実測位置を保持位置にしてから
                // サーボを入れる (UpdateMotorStatus)。手元の実測は古いかもしれないので使わない
                hold_pending_ = true;
                for (size_t i = 0; i < commands_.size(); i++) {
                    SetAxisOff(i);
                    commands_[i].kp_scale = config_.axes[i].kp_scale;
                    commands_[i].kv_scale = config_.axes[i].kd_scale;
                }
                AdoptCommandedGains();  // サーボを入れ直したらゲインは既定値から
                // 途絶えた ff_torque は前の姿勢の値なので使わない (0 = 補償なしから始める)
                if (!FfFresh()) std::fill(ff_torque_.begin(), ff_torque_.end(), 0.0);
                return RcmReject::NONE;
            }
            state_ = State::STOP;
            for (size_t i = 0; i < commands_.size(); i++) {
                commands_[i].motor_state = MotorState::STOP;
                commands_[i].kp_scale = config_.axes[i].kp_scale;
                commands_[i].kv_scale = config_.axes[i].kd_scale;
            }
            AdoptCommandedGains();  // サーボを入れ直したらゲインは既定値から
            return RcmReject::NONE;
        case StateCommand::SERVO_OFF:
            state_ = State::OFF;
            hold_pending_ = false;
            for (size_t i = 0; i < commands_.size(); i++) {
                SetAxisOff(i);
                commands_[i].kp_scale = config_.axes[i].kp_scale;
                commands_[i].kv_scale = config_.axes[i].kd_scale;
            }
            return RcmReject::NONE;
        case StateCommand::STOP:
            if (state_ == State::OFF) return RcmReject::WRONG_STATE;
            state_ = State::STOP;
            if (host_trajectory_) {
                // 保持位置 = 直前の指令位置 (commands_[i].ref_val をそのまま使い続ける)。
                // ゲインも直前のまま。位置も硬さも跳ねない。
                // SERVO_ON 直後でまだ保持位置を固定していなければ、OFF のまま待ち続ける
                if (!hold_pending_) {
                    for (size_t i = 0; i < commands_.size(); i++) {
                        commands_[i].motor_state = fixed_motor_state_;
                        commands_[i].ref_val_1 = 0.0;  // 止まって保持: 速度参照 0
                    }
                    AdoptCommandedGains();
                }
                return RcmReject::NONE;
            }
            for (size_t i = 0; i < commands_.size(); i++) {
                // motor_state だけ落とし、kp_scale/kv_scale は直前まで使っていた値を
                // そのまま送る。1.0 に書き戻すと、RUN 中に kv_scale=20 で回っていた
                // ホイールがゲイン 1/20 に落ちてブレーキが急に変わる。
                commands_[i].motor_state = MotorState::STOP;
                // RUN 中に run_command が入れていた速度参照・FF トルクは引き継がない
                commands_[i].ref_val_1 = 0.0;
                commands_[i].ref_val_2 = 0.0;
            }
            AdoptCommandedGains();  // 以後のゲイン設定はここから (gain_command で変えられる)
            return RcmReject::NONE;
        case StateCommand::READY:
            if (state_ != State::STOP) return RcmReject::WRONG_STATE;
            if (host_trajectory_) {
                // まだ保持位置が無い (SERVO_ON の後 motor_status が来ていない)
                if (hold_pending_) return RcmReject::NO_MOTOR_STATUS;
                interp_progress_ = 0.0;
                for (size_t i = 0; i < commands_.size(); i++) {
                    // 実測ではなく保持中の指令位置から始める (指令が連続する)
                    start_positions_[i] = commands_[i].ref_val;
                    commands_[i].motor_state = fixed_motor_state_;
                    commands_[i].kp_scale = config_.axes[i].kp_scale;
                    commands_[i].kv_scale = config_.axes[i].kd_scale;
                }
                AdoptCommandedGains();  // READY は既定値のゲインで動かす
                // ready_by_run_command: この READY に入ってから届いた run_command だけを通す
                run_command_fresh_ = false;
                run_command_rejected_ = false;
                run_command_age_ = 0.0;
                ready_wait_ = 0.0;
                state_ = State::READY;
                return RcmReject::NONE;
            }
            interp_progress_ = 0.0;
            for (size_t i = 0; i < axes_status_.size(); i++) {
                start_positions_[i] = axes_status_[i].position;
            }
            state_ = State::READY;
            for (size_t i = 0; i < commands_.size(); i++) {
                const auto& ax = config_.axes[i];
                if (ax.ready_hold) {
                    // 補間しない軸 (mimic の車輪: VELOCITY / kp 0 / kd 20 で速度 0 を保つ)
                    commands_[i].motor_state = ax.ready_hold->motor_state;
                    commands_[i].kp_scale = ax.ready_hold->kp_scale;
                    commands_[i].kv_scale = ax.ready_hold->kd_scale;
                } else {
                    commands_[i].motor_state = MotorState::POSITION;
                    commands_[i].kp_scale = ax.kp_scale;
                    commands_[i].kv_scale = ax.kd_scale;
                }
            }
            AdoptCommandedGains();  // READY は既定値のゲインで動かす
            return RcmReject::NONE;
        case StateCommand::RUN:
            // 初期姿勢への移動が終わるまで RUN に入れない。状態より先に見る
            // (READY 以外で送られた RUN も、未完了ならこの理由で返す)
            if (!IsReadyComplete()) return RcmReject::READY_NOT_DONE;
            if (state_ != State::READY) return RcmReject::WRONG_STATE;
            state_ = State::RUN;
            // この RUN に入ってから届いた run_command だけを通す。届くまでは
            // READY の最終姿勢の指令を出し続ける
            run_command_fresh_ = false;
            run_command_rejected_ = false;
            run_command_age_ = 0.0;
            return RcmReject::NONE;
        case StateCommand::INIT_POSITION_RESET:
            if (state_ != State::OFF) return RcmReject::WRONG_STATE;
            position_reset_pending_ = true;
            return RcmReject::NONE;
    }
    return RcmReject::WRONG_STATE;  // 未知のコマンド値
}

void RobotControlManager::UpdateMotorStatus(const std::vector<AxisAct>& status) {
    if (status.size() != config_.axes.size()) return;
    axes_status_ = status;
    status_since_watchdog_ = true;
    have_status_ = true;

    // フォルト検出: evaluator が注入されていれば使用
    fault_active_ = false;
    if (fault_evaluator_) {
        for (size_t a = 0; a < axes_status_.size(); a++) {
            auto result = fault_evaluator_(axes_status_[a].fault);
            if (result.has_value()) {
                fault_active_ = true;
                state_ = result.value();
                hold_pending_ = false;
                for (size_t i = 0; i < commands_.size(); i++) SetAxisOff(i);
                cause_ = RcmCause::FAULT;
                fault_axis_ = static_cast<uint8_t>(a);
                fault_code_ = axes_status_[a].fault;
                break;
            }
        }
    }

    // トルクリミット連続ヒット監視 (軸ごと)。発生は trip_mask に記録する。
    // OFF にするかは方式と状態による (README.md「安全機構」)
    for (size_t i = 0; i < axes_status_.size(); i++) {
        if (std::abs(axes_status_[i].torque) >= config_.axes[i].torque_limit) {
            torque_limit_count_[i]++;
            const bool cuts_axis = !host_trajectory_;
            if (cuts_axis && torque_limit_count_[i] >= kTorqueLimitThreshold) SetAxisOff(i);
            if (torque_limit_count_[i] == kTorqueLimitThreshold) {
                if (i < 32) trip_mask_ |= (1u << i);
                std::cerr << "axis " << i << " (" << config_.axes[i].name
                          << "): |torque| >= torque_limit for "
                          << kTorqueLimitThreshold << " consecutive ticks"
                          << (!cuts_axis ? " (reported only)"
                              : state_ == State::RUN
                                  ? " (RUN: run_command keeps driving the axis)"
                                  : " -> axis OFF")
                          << std::endl;
            }
        } else {
            torque_limit_count_[i] = 0;
        }
    }

    // fixed_motor_state 指定時: SERVO_ON の後に届いた最初の実測位置を保持位置にしてサーボを入れる
    if (host_trajectory_ && state_ == State::STOP && hold_pending_) {
        bool finite = true;
        for (const auto& s : axes_status_) finite = finite && std::isfinite(s.position);
        if (finite) {
            for (size_t i = 0; i < commands_.size(); i++) {
                commands_[i].motor_state = fixed_motor_state_;
                commands_[i].ref_val = axes_status_[i].position;
                commands_[i].ref_val_1 = 0.0;
            }
            ApplyGainSet();  // SERVO_ON で既定値に戻してある
            hold_pending_ = false;
        }
    }
}

const char* RobotControlManager::CheckRunCommand(
    const std::vector<AxisRef>& run_command) const {
    for (size_t i = 0; i < run_command.size(); i++) {
        const auto& ref = run_command[i];
        // FOCTIVE は制御モードを切り替えないまま新しいフレームの値を取り込むので、
        // 違う MotorState の指令は「無視」ではなく別の意味の指令として効いてしまう
        if (ref.motor_state != fixed_motor_state_) return "motor_state differs from fixed_motor_state";
        if (!std::isfinite(ref.ref_val) || !std::isfinite(ref.ref_val_1) ||
            !std::isfinite(ref.ref_val_2) || !std::isfinite(ref.kp_scale) ||
            !std::isfinite(ref.kv_scale)) {
            return "non-finite value";
        }
        if (ref.kp_scale < 0.0 || ref.kv_scale < 0.0) return "negative gain scale";
        // この RUN で最初に通すフレームは、保持中の指令位置の近くから始まること
        if (!run_command_fresh_ &&
            std::abs(ref.ref_val - commands_[i].ref_val) > kRunEntryMaxJump) {
            return "first position is too far from the held position";
        }
    }
    return nullptr;
}

void RobotControlManager::UpdateRunCommand(const std::vector<AxisRef>& run_command) {
    // RUN 以外で届いたものは捨てる。保持しておくと、次に RUN へ入った瞬間に
    // 前回の RUN の最後の指令 (車輪の速度など) が流れてしまう。
    // 例外は ready_by_run_command 指定時の READY の移動中 (移動そのものを run_command で受ける)
    if (state_ != State::RUN && !ReadyPassThrough()) return;
    if (run_command.size() != config_.axes.size()) return;
    if (host_trajectory_) {
        // フレーム単位で確かめ、1 軸でも通せなければ全体を捨てる (直前の指令を出し続ける)
        if (const char* why = CheckRunCommand(run_command)) {
            if (!run_command_rejected_) {
                std::cerr << "run_command rejected: " << why << std::endl;
            }
            run_command_rejected_ = true;
            return;
        }
    }
    run_command_ = run_command;
    run_command_fresh_ = true;
    run_command_rejected_ = false;
    run_command_age_ = 0.0;
}

void RobotControlManager::UpdateFfTorque(const std::vector<AxisFeedforward>& ff_torque) {
    if (!host_trajectory_) return;  // 既定方式は ref_val_2 を使わない
    if (ff_torque.size() != config_.axes.size()) return;
    for (const auto& f : ff_torque) {
        if (!std::isfinite(f.torque)) return;  // 壊れた値は捨てる (前の値を使い続ける)
    }
    for (size_t i = 0; i < ff_torque_.size(); i++) {
        const double limit = config_.axes[i].torque_limit;
        ff_torque_[i] = std::clamp(ff_torque[i].torque, -limit, limit);
    }
    ff_age_ = 0.0;
}

bool RobotControlManager::FfFresh() const { return ff_age_ <= kFfStaleSec; }

void RobotControlManager::UpdateGainCommand(const std::vector<AxisGain>& gains) {
    if (gains.size() != config_.axes.size()) return;
    // RUN でパススルー中は run_command のゲインがそのまま出ていて、STOP に戻るときも
    // それを引き継ぐ。ここで受けても何にも効かないので、受け流す (拒否扱いにもしない:
    // 同じ設定を run_command 側のノードにも送る使い方で、誤って拒否表示が立たないように)
    if (state_ == State::RUN && run_command_fresh_) return;

    // サーボが入っていて、READY の移動中でないときだけ受け付ける
    const bool editable = (state_ == State::STOP && !hold_pending_) ||
                          (state_ == State::READY && IsReadyComplete()) ||
                          state_ == State::RUN;
    bool in_range = true;
    for (const auto& g : gains) {
        for (const double v : {g.kp_scale, g.kd_scale}) {
            if (std::isnan(v)) continue;  // NaN = 変えない
            if (!(v >= 0.0 && v <= kGainScaleMax)) in_range = false;  // 無限大もここで落ちる
        }
    }
    if (!editable || !in_range) {
        if (!gain_command_rejected_) {
            if (!editable) {
                std::cerr << "gain_command rejected: not accepted in this state" << std::endl;
            } else {
                std::cerr << "gain_command rejected: scale must be within 0.." << kGainScaleMax
                          << std::endl;
            }
        }
        gain_command_rejected_ = true;
        return;
    }
    for (size_t i = 0; i < gains.size(); i++) {
        if (!std::isnan(gains[i].kp_scale)) kp_set_[i] = gains[i].kp_scale;
        if (!std::isnan(gains[i].kd_scale)) kd_set_[i] = gains[i].kd_scale;
    }
    gain_command_rejected_ = false;  // 次の Step() で指令に反映される
}

void RobotControlManager::AdoptCommandedGains() {
    for (size_t i = 0; i < commands_.size(); i++) {
        kp_set_[i] = commands_[i].kp_scale;
        kd_set_[i] = commands_[i].kv_scale;
    }
}

void RobotControlManager::ApplyGainSet() {
    for (size_t i = 0; i < commands_.size(); i++) {
        commands_[i].kp_scale = kp_set_[i];
        commands_[i].kv_scale = kd_set_[i];
    }
}

void RobotControlManager::SetAxisOff(size_t i) {
    commands_[i].motor_state = MotorState::OFF;
    commands_[i].ref_val = 0.0;
    commands_[i].ref_val_1 = 0.0;
    commands_[i].ref_val_2 = 0.0;
}

bool RobotControlManager::OnWatchdog() {
    const bool timed_out = !status_since_watchdog_ && state_ != State::OFF;
    status_since_watchdog_ = false;
    if (timed_out) {
        ApplyStateCommand(StateCommand::SERVO_OFF);
        cause_ = RcmCause::MOTOR_STATUS_TIMEOUT;
    }
    return timed_out;
}

State RobotControlManager::GetState() const { return state_; }
size_t RobotControlManager::GetAxisCount() const { return config_.axes.size(); }

const std::vector<AxisRef>& RobotControlManager::GetCommands() const {
    return commands_;
}

bool RobotControlManager::IsReadyComplete() const {
    return interp_progress_ >= 1.0;
}

bool RobotControlManager::ReadyPassThrough() const {
    return config_.ready_by_run_command && state_ == State::READY && !IsReadyComplete();
}

RcmStatus RobotControlManager::GetStatus() const {
    RcmStatus s{};
    s.state = static_cast<uint8_t>(state_);
    s.ready_done = (state_ == State::READY && IsReadyComplete()) ? 1 : 0;
    s.cause = static_cast<uint8_t>(cause_);
    s.reject = static_cast<uint8_t>(last_reject_);
    s.reject_cmd = (last_reject_ != RcmReject::NONE) ? last_reject_cmd_ : 0;
    s.fault_axis = fault_axis_;
    s.fault_code = fault_code_;
    s.flags = 0;
    const bool passing = state_ == State::RUN || ReadyPassThrough();
    if (passing && run_command_fresh_) s.flags |= rcm_flag::kPassThrough;
    if (host_trajectory_ && FfFresh()) s.flags |= rcm_flag::kFfFresh;
    if (passing && run_command_rejected_) s.flags |= rcm_flag::kRunCommandRejected;
    if (hold_pending_) s.flags |= rcm_flag::kHoldPending;
    if (gain_command_rejected_) s.flags |= rcm_flag::kGainCommandRejected;
    s.trip_mask = trip_mask_;
    s.reject_count = reject_count_;
    s.progress = (state_ == State::READY) ? interp_progress_
               : (state_ == State::RUN) ? 1.0 : 0.0;
    return s;
}

void RobotControlManager::ApplyRunLimits(size_t i, const AxisRef& ref) {
    const auto& ax = config_.axes[i];
    // limits をコンフィグ上限でクランプ（NaN の場合はもう一方を使用）
    commands_[i].velocity_limit = std::isnan(ref.velocity_limit)
        ? ax.velocity_limit
        : (std::isnan(ax.velocity_limit)
            ? ref.velocity_limit
            : std::min(ref.velocity_limit, ax.velocity_limit));
    commands_[i].accel_limit = std::isnan(ref.accel_limit)
        ? ax.accel_limit
        : (std::isnan(ax.accel_limit)
            ? ref.accel_limit
            : std::min(ref.accel_limit, ax.accel_limit));
    commands_[i].torque_limit = std::isnan(ref.torque_limit)
        ? ax.torque_limit
        : std::min(ref.torque_limit, ax.torque_limit);
}

void RobotControlManager::Step(double dt) {
    ff_age_ += dt;

    // run_command の途絶 (config の run_command_timeout、0 = 無効)。パススルーを始めた後に
    // 途絶えたら STOP へ落とす: 出している最後の指令が速度やトルクだと出し続けてしまう。
    // RUN に入って最初の 1 件を待っている間は READY の最終姿勢を保持しているので対象外。
    // ready_by_run_command 指定時の READY の移動中も同じ扱い (速度参照を持ったまま止まらないように)
    if ((state_ == State::RUN || ReadyPassThrough()) && run_command_fresh_) {
        run_command_age_ += dt;
        if (config_.run_command_timeout > 0.0 &&
            run_command_age_ > config_.run_command_timeout) {
            std::cerr << "run_command timeout (" << run_command_age_ << " s) -> STOP"
                      << std::endl;
            ApplyStateCommand(StateCommand::STOP);
            cause_ = RcmCause::RUN_COMMAND_TIMEOUT;
        }
    }

    if (host_trajectory_) {
        StepHostTrajectory(dt);
    } else {
        StepMotorProfiled(dt);
    }
}

// fixed_motor_state 未指定: モータ側のプロファイルに任せる (mimic / moteus)
void RobotControlManager::StepMotorProfiled(double dt) {
    const auto& axes = config_.axes;

    switch (state_) {
        case State::OFF:
            if (position_reset_pending_) {
                for (size_t i = 0; i < axes.size(); i++) {
                    commands_[i].motor_state = MotorState::SET_POSITION;
                    commands_[i].ref_val = axes[i].ResetLimit();
                }
                position_reset_pending_ = false;
            }
            break;

        case State::STOP:
            for (size_t i = 0; i < axes.size(); i++) {
                commands_[i].ref_val = axes_status_[i].position;
            }
            ApplyGainSet();
            break;

        case State::READY:
            ApplyGainSet();
            for (size_t i = 0; i < axes.size(); i++) {
                if (axes[i].ready_hold) {
                    commands_[i].ref_val = 0.0;
                } else {
                    double target;
                    if (interp_progress_ < 1.0) {
                        // 線形補間 (速度・加速度はモータ側が limit で整える)
                        target = start_positions_[i]
                            + (axes[i].initial_position - start_positions_[i])
                            * interp_progress_;
                    } else {
                        target = axes[i].initial_position;
                    }
                    commands_[i].ref_val = target;
                }
            }
            // 補間進捗更新
            if (interp_progress_ < 1.0) {
                interp_progress_ += dt / config_.interpolation_time;
                if (interp_progress_ > 1.0) interp_progress_ = 1.0;
            }
            break;

        case State::RUN: {
            // この RUN でまだ run_command が届いていない: READY の最終姿勢のまま待つ
            if (!run_command_fresh_) {
                ApplyGainSet();
                break;
            }

            // run_command をパススルー（安全管理付き）
            for (size_t i = 0; i < axes.size(); i++) {
                const auto& ref = run_command_[i];

                // SET_POSITION / OFF は RUN 中に許可しない
                if (ref.motor_state == MotorState::SET_POSITION ||
                    ref.motor_state == MotorState::OFF) {
                    continue;
                }

                commands_[i].motor_state = ref.motor_state;
                commands_[i].ref_val = ref.ref_val;
                commands_[i].ref_val_1 = ref.ref_val_1;
                commands_[i].ref_val_2 = ref.ref_val_2;
                commands_[i].kp_scale = ref.kp_scale;
                commands_[i].kv_scale = ref.kv_scale;
                ApplyRunLimits(i, ref);
            }
            // 以降 run_command が届かない tick は、最後に届いたものを出し続ける
            break;
        }
    }
}

// fixed_motor_state 指定: RCM が軌道を持つ (rsarm / FOCTIVE の PURE_IMPEDANCE)。
// サーボが入っている間、commands_[i].ref_val は常に「今の指令位置」で、状態が変わっても連続する。
void RobotControlManager::StepHostTrajectory(double dt) {
    const auto& axes = config_.axes;

    switch (state_) {
        case State::OFF:
            // 既定方式と同じ (FOCTIVE ドライバは SET_POSITION を idle として送る)
            if (position_reset_pending_) {
                for (size_t i = 0; i < axes.size(); i++) {
                    commands_[i].motor_state = MotorState::SET_POSITION;
                    commands_[i].ref_val = axes[i].ResetLimit();
                }
                position_reset_pending_ = false;
            }
            break;

        case State::STOP:
            if (hold_pending_) break;  // 保持位置がまだ無い: OFF のまま
            for (size_t i = 0; i < axes.size(); i++) {
                commands_[i].ref_val_1 = 0.0;
                commands_[i].ref_val_2 = ff_torque_[i];
            }
            ApplyGainSet();
            break;

        case State::READY: {
            if (config_.ready_by_run_command) {
                StepReadyByRunCommand(dt);
                break;
            }
            // 最小ジャーク (始点・終点で速度・加速度 0)。先に進めてから出すので、
            // IsReadyComplete() が真になる tick には initial_position そのものを出している
            if (interp_progress_ < 1.0) {
                interp_progress_ += dt / config_.interpolation_time;
                if (interp_progress_ > 1.0) interp_progress_ = 1.0;
            }
            const double s = interp_progress_;
            const double shape = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
            const double dshape =
                30.0 * s * s * (1.0 - s) * (1.0 - s) / config_.interpolation_time;
            for (size_t i = 0; i < axes.size(); i++) {
                const double delta = axes[i].initial_position - start_positions_[i];
                if (s < 1.0) {
                    commands_[i].ref_val = start_positions_[i] + delta * shape;
                    commands_[i].ref_val_1 = delta * dshape;  // kd 項の基準 = 軌道の速度
                } else {
                    commands_[i].ref_val = axes[i].initial_position;
                    commands_[i].ref_val_1 = 0.0;
                }
                commands_[i].ref_val_2 = ff_torque_[i];
            }
            ApplyGainSet();
            break;
        }

        case State::RUN:
            if (!run_command_fresh_) {
                // この RUN でまだ run_command を通していない: READY の最終姿勢を保持
                for (size_t i = 0; i < axes.size(); i++) {
                    commands_[i].ref_val_1 = 0.0;
                    commands_[i].ref_val_2 = ff_torque_[i];
                }
                ApplyGainSet();
                break;
            }
            // run_command をパススルー (UpdateRunCommand で検証済み)。ff_torque は足さない:
            // FF トルクは run_command が自分で持つ
            for (size_t i = 0; i < axes.size(); i++) {
                const auto& ref = run_command_[i];
                const auto& ax = axes[i];
                // FOCTIVE には速度・トルクのリミットが届かない (PURE_IMPEDANCE のフレームは
                // 位置・速度・トルク・ゲインだけ) ので、位置と FF トルクはここで収める
                double position = ref.ref_val;
                double velocity = ref.ref_val_1;
                if (position > ax.mech_lim_max) {
                    position = ax.mech_lim_max;
                    velocity = 0.0;
                } else if (position < ax.mech_lim_min) {
                    position = ax.mech_lim_min;
                    velocity = 0.0;
                }
                commands_[i].motor_state = ref.motor_state;
                commands_[i].ref_val = position;
                commands_[i].ref_val_1 = velocity;
                commands_[i].ref_val_2 =
                    std::clamp(ref.ref_val_2, -ax.torque_limit, ax.torque_limit);
                commands_[i].kp_scale = ref.kp_scale;
                commands_[i].kv_scale = ref.kv_scale;
                ApplyRunLimits(i, ref);
            }
            break;
    }
}

// ready_by_run_command 指定時の READY: 移動は run_command を出すノードが作り、RCM は位置と速度参照だけを通す
// (ゲインと FF トルクは RCM のもの)。着いたかどうかは RCM が initial_position と比べて決める。
// 届くまでは保持中の指令位置のまま、着いた後は initial_position を出し続ける (README.md「READY を run_command で動かす」)
void RobotControlManager::StepReadyByRunCommand(double dt) {
    const auto& axes = config_.axes;

    if (!IsReadyComplete() && !run_command_fresh_) {
        // まだ 1 件も通していない: 保持したまま待つ
        if (ready_wait_ < kReadyWaitLogSec && ready_wait_ + dt >= kReadyWaitLogSec) {
            std::cerr << "READY: no run_command yet (ready_by_run_command: the node that sends "
                         "run_command moves the robot to initial_position) -> holding" << std::endl;
        }
        ready_wait_ += dt;
        for (size_t i = 0; i < axes.size(); i++) commands_[i].ref_val_1 = 0.0;
    } else if (!IsReadyComplete()) {
        // UpdateRunCommand で検証済みのフレーム。位置は機械リミットに収める (RUN のパススルーと同じ)
        bool arrived = true;
        double remain2 = 0.0, total2 = 0.0;
        for (size_t i = 0; i < axes.size(); i++) {
            const auto& ax = axes[i];
            double position = run_command_[i].ref_val;
            double velocity = run_command_[i].ref_val_1;
            if (position > ax.mech_lim_max) {
                position = ax.mech_lim_max;
                velocity = 0.0;
            } else if (position < ax.mech_lim_min) {
                position = ax.mech_lim_min;
                velocity = 0.0;
            }
            commands_[i].ref_val = position;
            commands_[i].ref_val_1 = velocity;
            const double remain = position - ax.initial_position;
            const double total = start_positions_[i] - ax.initial_position;
            arrived = arrived && std::abs(remain) <= kReadyArriveTol &&
                      std::abs(velocity) <= kReadyArriveTol;
            remain2 += remain * remain;
            total2 += total * total;
        }
        if (arrived) {
            interp_progress_ = 1.0;
        } else {
            // 進捗 = 関節空間で残りの距離が縮んだ割合 (表示用。経路は run_command 側が決める)
            interp_progress_ = (total2 > 0.0)
                ? std::clamp(1.0 - std::sqrt(remain2 / total2), 0.0, kReadyProgressCap)
                : 0.0;
        }
    }

    if (IsReadyComplete()) {
        // 着いた後は RCM が持つ。以後の run_command は RUN に入るまで見ない
        for (size_t i = 0; i < axes.size(); i++) {
            commands_[i].ref_val = axes[i].initial_position;
            commands_[i].ref_val_1 = 0.0;
        }
    }
    for (size_t i = 0; i < axes.size(); i++) commands_[i].ref_val_2 = ff_torque_[i];
    ApplyGainSet();
}
