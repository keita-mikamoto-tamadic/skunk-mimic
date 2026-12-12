#pragma once
#include <vector>
#include "../../lib/enum_def.hpp"
#include "../../lib/shm_data_format.hpp"
#include "../../lib/robot_config.hpp"

// ステートマシン + 安全ゲート (dora 非依存)。main.cpp がイベントを渡し、GetCommands() を
// motor_commands として送る。robot_control_manager_test.cpp が同じ順序で駆動して確かめる。
// RCM が自分で作る指令 (STOP の保持・READY の移動) の作り方は fixed_motor_state の有無で 2 通り
// (README.md「ステートマシン」)。RUN の中身 (制御則) は持たず、外のノードが run_command で入れる。
// ready_by_run_command 指定時は READY の移動も run_command で受ける (到達の判定は RCM)
class RobotControlManager {
public:
    RobotControlManager();

    // 設定。config が RCM の前提を満たさなければ std::runtime_error を投げる
    void Configure(const RobotConfig& config,
                   FaultEvaluator fault_evaluator = nullptr);

    // 入力処理
    // state_command。受理しなかった場合はその理由を返す (状態は変わらない)
    RcmReject HandleStateCommand(StateCommand cmd);
    void UpdateMotorStatus(const std::vector<AxisAct>& status);
    void UpdateRunCommand(const std::vector<AxisRef>& run_command);
    // ff_torque (fixed_motor_state 指定時だけ使う)。±torque_limit でクランプして保持する
    void UpdateFfTorque(const std::vector<AxisFeedforward>& ff_torque);
    // gain_command: RCM が指令を作る間のゲイン (kp / kd scale) を変える。config の値は既定値で、
    // これが上書きする。NaN のフィールドは変えない。受け付けるのは STOP・READY の移動完了後・RUN
    void UpdateGainCommand(const std::vector<AxisGain>& gains);
    // watchdog タイマ。前回の呼び出し以降 motor_status が 1 件も来ておらず、
    // かつ OFF 以外なら SERVO_OFF に落として true を返す (呼び出し側が即送信する)
    bool OnWatchdog();

    // 出力取得
    State GetState() const;
    size_t GetAxisCount() const;
    const std::vector<AxisRef>& GetCommands() const;
    bool IsReadyComplete() const;
    // 状態の詳細 (rcm_status として送る)。READY の進捗、受理しなかったコマンドと理由、
    // 自分で状態を変えた理由、トルクリミットに当たった軸
    RcmStatus GetStatus() const;

    // 制御出力の更新。motor_status を受けるたびに UpdateMotorStatus の後で呼ぶ。
    // dt [s] = 前回からの経過時間
    void Step(double dt);

private:
    // 状態遷移の本体。HandleStateCommand (受理・拒否を記録する) と OnWatchdog、
    // run_command 途絶時の STOP が使う
    RcmReject ApplyStateCommand(StateCommand cmd);
    // 軸 i の指令を OFF にする (目標・速度参照・FF トルクも 0)
    void SetAxisOff(size_t i);
    // 軸 i のリミットを run_command の値にする (config の値が上限、NaN は config の値)
    void ApplyRunLimits(size_t i, const AxisRef& ref);
    // ゲインの設定値 (kp_set_ / kd_set_) を、今出している指令のゲインに合わせる
    void AdoptCommandedGains();
    // 指令のゲインを設定値にする (RCM が指令を作っている間、毎 tick)
    void ApplyGainSet();
    void StepMotorProfiled(double dt);   // fixed_motor_state 未指定
    void StepHostTrajectory(double dt);  // fixed_motor_state 指定
    void StepReadyByRunCommand(double dt);  // 同、ready_by_run_command 指定時の READY
    // ready_by_run_command 指定時の READY の移動中か (run_command を通す)
    bool ReadyPassThrough() const;
    // fixed_motor_state 指定時: run_command を通してよいか。だめなら理由 (ログ用) を返す
    const char* CheckRunCommand(const std::vector<AxisRef>& run_command) const;
    bool FfFresh() const;

    State state_;
    RobotConfig config_;
    std::vector<AxisAct> axes_status_;
    FaultEvaluator fault_evaluator_;

    // 各軸のコマンド（メンバ変数として保持）
    std::vector<AxisRef> commands_;

    // READY の補間: 進捗 0..1 (経過時間 / interpolation_time) と開始位置。
    // ready_by_run_command 指定時の進捗は残り距離の割合で、1.0 にするのは到達を確かめたときだけ
    double interp_progress_;
    std::vector<double> start_positions_;

    // エンコーダ位置リセット（1tick だけ SET_POSITION を出力）
    bool position_reset_pending_;

    // トルクリミット連続ヒットカウント（軸ごと）
    std::vector<int> torque_limit_count_;

    // RUN 用: 外部ノードからのコマンド
    std::vector<AxisRef> run_command_;
    bool run_command_fresh_;          // 今の RUN (ready_by_run_command 指定時は READY も) に入ってから run_command を受けたか
    double run_command_age_ = 0.0;    // 最後に通した run_command からの経過時間 [s]
    bool run_command_rejected_ = false;  // 直近に届いた run_command を通さなかった

    // 前回の OnWatchdog() 以降に motor_status を受けたか
    bool status_since_watchdog_;

    // RCM が指令を作る間のゲインの設定値 (既定値は config、gain_command が上書きする)。
    // 既定値に戻る・引き継ぐタイミングは README.md「ゲイン」
    std::vector<double> kp_set_;
    std::vector<double> kd_set_;
    bool gain_command_rejected_ = false;  // 直近に届いた gain_command を受け付けなかった

    // fixed_motor_state 指定時 (RCM が軌道を持つ)
    bool host_trajectory_ = false;
    MotorState fixed_motor_state_ = MotorState::OFF;
    bool have_status_ = false;        // motor_status を 1 件でも受けた
    bool fault_active_ = false;       // 直近の motor_status にフォルト中の軸がある
    bool hold_pending_ = false;       // SERVO_ON 後、次の motor_status で保持位置を固定するのを待っている
    std::vector<double> ff_torque_;   // ff_torque 入力 (クランプ済み、未受信は 0)
    double ff_age_;                   // 最後に ff_torque を受けてからの経過時間 [s]
    double ready_wait_ = 0.0;         // ready_by_run_command: READY に入ってから run_command を待っている時間 [s]

    // GetStatus() 用の記録
    RcmCause cause_ = RcmCause::NONE;          // 自分で状態を変えた直近の理由
    RcmReject last_reject_ = RcmReject::NONE;  // 直近の state_command の結果
    uint8_t last_reject_cmd_ = 0;
    uint32_t reject_count_ = 0;
    uint8_t fault_axis_ = 255;                 // cause_ == FAULT の軸 (255 = なし)
    uint8_t fault_code_ = 0;
    uint32_t trip_mask_ = 0;                   // トルクリミットに連続で当たった軸
};
