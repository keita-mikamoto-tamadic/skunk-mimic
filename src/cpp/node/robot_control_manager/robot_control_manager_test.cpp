// RobotControlManager の特性テスト (dora / arrow 非依存)。main.cpp と同じ順序でクラスを駆動し、
// 出力の motor_commands を全フレーム testdata/<config>.golden.txt と突き合わせる。
//   実行: build/robot_control_manager_test    記録更新: build/robot_control_manager_test --update
// 何を確かめるかと記録の形式は README.md「ビルドとテスト」
#include "robot_control_manager.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "../../lib/fault_evaluator.hpp"

#ifndef RCM_TEST_REPO_ROOT
#error "RCM_TEST_REPO_ROOT must be defined by CMake"
#endif

namespace {

constexpr double kTickSec = 0.003;                // mimic の DCM tick
constexpr double kTestInterpolationTime = 0.06;   // READY を 20 tick に縮める (記録を小さく保つ)
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

using StatusEdit = std::function<void(std::vector<AxisAct>&)>;

const char* StateName(State s) {
  switch (s) {
    case State::OFF:   return "OFF";
    case State::STOP:  return "STOP";
    case State::READY: return "READY";
    case State::RUN:   return "RUN";
  }
  return "?";
}

const char* CommandName(StateCommand c) {
  switch (c) {
    case StateCommand::STOP:                return "STOP";
    case StateCommand::RUN:                 return "RUN";
    case StateCommand::SERVO_OFF:           return "SERVO_OFF";
    case StateCommand::SERVO_ON:            return "SERVO_ON";
    case StateCommand::INIT_POSITION_RESET: return "INIT_POSITION_RESET";
    case StateCommand::READY:               return "READY";
  }
  return "?";
}

std::string Num(double v) {
  if (std::isnan(v)) return "nan";
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%.17g", v);
  return buf;
}

// NaN 同士は同じ値として扱う (符号やペイロードの違いは見ない)。それ以外はビット一致。
bool Same(double a, double b) {
  if (std::isnan(a) && std::isnan(b)) return true;
  return std::memcmp(&a, &b, sizeof(double)) == 0;
}

// main.cpp のイベント処理と同じ順序で RobotControlManager を呼び、出力を記録する。
// クラスの API を変えたらここを追従させる (記録の形式は変えない)。
class Harness {
 public:
  explicit Harness(const RobotConfig& config) : config_(config) {
    sm_.Configure(config, MakeFaultEvaluator(config.protocol));
  }

  void Note(const std::string& text) { lines_.push_back("# " + text); }

  // state_command 入力
  void StateCmd(StateCommand cmd) {
    ++event_;
    const State before = sm_.GetState();
    std::string line = Prefix("statecmd") + " " + CommandName(cmd) + ": " + StateName(before);
    const RcmReject reject = sm_.HandleStateCommand(cmd);
    if (reject == RcmReject::READY_NOT_DONE) {
      line += " (rejected: READY not complete)";
    } else {
      line += std::string(" -> ") + StateName(sm_.GetState());
    }
    lines_.push_back(line);
    // SERVO_ON 直後などは motor_status を待たずに 1 回出す
    if (sm_.GetState() == State::STOP) {
      sm_.Step(0.0);
      Emit("cmd-emit");
    }
  }

  // motor_status 入力を count 回。edit で実測値を書き換えられる (トルク超過・fault の注入)
  void Ticks(int count, const StatusEdit& edit = nullptr) {
    for (int k = 0; k < count; ++k) {
      ++event_;
      auto acts = Measurement(tick_++);
      if (edit) edit(acts);
      sm_.UpdateMotorStatus(acts);
      sm_.Step(kTickSec);
      Emit("status");
    }
  }

  // run_command 入力
  void Run(const std::vector<AxisRef>& refs) {
    ++event_;
    sm_.UpdateRunCommand(refs);
    lines_.push_back(Prefix("runcmd"));
  }

  // watchdog タイマ入力
  void Watchdog() {
    ++event_;
    if (sm_.OnWatchdog()) {
      Emit("watchdog");
    } else {
      lines_.push_back(Prefix("watchdog") + " (no action)");
    }
  }

  const std::vector<std::string>& lines() const { return lines_; }

 private:
  // 整数演算だけで作る決定的な実測値 (libm を使わないので機種によらず同じ)
  std::vector<AxisAct> Measurement(long tick) const {
    std::vector<AxisAct> acts(config_.axes.size());
    for (size_t i = 0; i < acts.size(); ++i) {
      const long li = static_cast<long>(i);
      acts[i].position = 0.1 * static_cast<double>(li + 1)
                       + 0.001 * static_cast<double>((tick * (li + 3)) % 17);
      acts[i].velocity = 0.01 * static_cast<double>((tick + li) % 5);
      acts[i].torque = 0.5;
    }
    return acts;
  }

  std::string Prefix(const char* tag) const {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "E%04ld %-8s", event_, tag);
    return buf;
  }

  void Emit(const char* tag) {
    const auto& cmds = sm_.GetCommands();
    std::string line = Prefix(tag) + " " + StateName(sm_.GetState());
    for (size_t i = 0; i < cmds.size(); ++i) {
      const AxisRef& c = cmds[i];
      const bool all = prev_.empty();
      const std::string a = " a" + std::to_string(i) + ".";
      if (all || prev_[i].motor_state != c.motor_state) {
        line += a + "ms=" + std::to_string(static_cast<int>(c.motor_state));
      }
      const auto field = [&](const char* name, double now, double before) {
        if (all || !Same(now, before)) line += a + name + "=" + Num(now);
      };
      const AxisRef p = all ? AxisRef{} : prev_[i];
      field("ref", c.ref_val, p.ref_val);
      field("r1", c.ref_val_1, p.ref_val_1);
      field("r2", c.ref_val_2, p.ref_val_2);
      field("kp", c.kp_scale, p.kp_scale);
      field("kv", c.kv_scale, p.kv_scale);
      field("vl", c.velocity_limit, p.velocity_limit);
      field("al", c.accel_limit, p.accel_limit);
      field("tl", c.torque_limit, p.torque_limit);
    }
    prev_ = cmds;
    lines_.push_back(line);
  }

  RobotConfig config_;
  RobotControlManager sm_;
  std::vector<std::string> lines_;
  std::vector<AxisRef> prev_;
  long event_ = 0;
  long tick_ = 0;
};

// stabilizer が出す形の run_command: 車輪 = VELOCITY (kp 0 / kv 20)、それ以外 = POSITION (1 / 1)。
// limit は NaN (= config の値を使う)。ref_val_1 / ref_val_2 には非ゼロを入れておく。
std::vector<AxisRef> RunFrame(const RobotConfig& config, double offset, double wheel_vel) {
  std::vector<AxisRef> refs(config.axes.size());
  for (size_t i = 0; i < refs.size(); ++i) {
    AxisRef& r = refs[i];
    if (config.axes[i].name.rfind("wheel", 0) == 0) {
      r.motor_state = MotorState::VELOCITY;
      r.ref_val = (i % 2 == 0) ? wheel_vel : -wheel_vel;
      r.kp_scale = 0.0;
      r.kv_scale = 20.0;
    } else {
      r.motor_state = MotorState::POSITION;
      r.ref_val = config.axes[i].initial_position + offset;
      r.kp_scale = 1.0;
      r.kv_scale = 1.0;
    }
    r.ref_val_1 = 0.7;
    r.ref_val_2 = 0.3;
    r.velocity_limit = kNaN;
    r.accel_limit = kNaN;
    r.torque_limit = kNaN;
  }
  return refs;
}

StatusEdit OverTorque(const RobotConfig& config, size_t axis) {
  const double torque = -(config.axes[axis].torque_limit + 1.0);
  return [axis, torque](std::vector<AxisAct>& acts) { acts[axis].torque = torque; };
}

StatusEdit Fault(size_t axis, uint8_t code) {
  return [axis, code](std::vector<AxisAct>& acts) { acts[axis].fault = code; };
}

// mimic (6 軸: hip / knee / wheel × 左右) の一連の操作。
std::vector<std::string> RunMimicScenario(RobotConfig config) {
  config.interpolation_time = kTestInterpolationTime;
  Harness h(config);

  h.Note("OFF: 起動直後。OFF では STOP / READY を無視、RUN は READY 未完了で拒否");
  h.Ticks(3);
  h.StateCmd(StateCommand::STOP);
  h.StateCmd(StateCommand::READY);
  h.StateCmd(StateCommand::RUN);
  h.Ticks(1);

  h.Note("INIT_POSITION_RESET (OFF 中)");
  h.StateCmd(StateCommand::INIT_POSITION_RESET);
  h.Ticks(3);

  h.Note("SERVO_ON -> STOP。STOP では INIT_POSITION_RESET を無視、RUN は拒否");
  h.StateCmd(StateCommand::SERVO_ON);
  h.Ticks(5);
  h.StateCmd(StateCommand::INIT_POSITION_RESET);
  h.StateCmd(StateCommand::RUN);
  h.Ticks(2);

  h.Note("warning fault (96) は無視");
  h.Ticks(2, Fault(1, 96));

  h.Note("READY 途中: RUN は拒否、STOP で中断");
  h.StateCmd(StateCommand::READY);
  h.Ticks(6);
  h.StateCmd(StateCommand::RUN);
  h.Ticks(2);
  h.StateCmd(StateCommand::STOP);
  h.Ticks(3);

  h.Note("READY 完走。READY 中の READY は無視");
  h.StateCmd(StateCommand::READY);
  h.Ticks(26);
  h.StateCmd(StateCommand::READY);
  h.Ticks(2);

  h.Note("RUN 1 回目: run_command が届くまで");
  h.StateCmd(StateCommand::RUN);
  h.Ticks(2);

  h.Note("run_command A: limit のクランプ (超過 / 範囲内 / NaN)");
  auto a = RunFrame(config, 0.05, 1.5);
  a[0].velocity_limit = 1000.0;
  a[0].accel_limit = 5.0;
  a[1].torque_limit = 100.0;
  a[2].velocity_limit = 30.0;
  a[3].torque_limit = 3.0;
  h.Run(a);
  h.Ticks(3);

  h.Note("run_command B: OFF (軸 0) / SET_POSITION (軸 1) は通さない");
  auto b = RunFrame(config, -0.1, -2.0);
  b[0].motor_state = MotorState::OFF;
  b[0].ref_val = 9.0;
  b[1].motor_state = MotorState::SET_POSITION;
  b[1].ref_val = 9.0;
  h.Run(b);
  h.Ticks(2);

  h.Note("run_command C");
  const auto c = RunFrame(config, 0.02, 0.5);
  h.Run(c);
  h.Ticks(2);

  h.Note("RUN 中のトルクリミット超過 (軸 3、105 tick)");
  h.Ticks(105, OverTorque(config, 3));
  h.Ticks(2);

  h.Note("RUN -> STOP。STOP 中の RUN");
  h.StateCmd(StateCommand::STOP);
  h.Ticks(3);
  h.StateCmd(StateCommand::RUN);
  h.Ticks(1);

  h.Note("STOP 中のトルクリミット超過 (軸 0、101 tick)");
  h.Ticks(101, OverTorque(config, 0));
  h.Ticks(2);

  h.Note("READY 2 回目 + READY 中のトルクリミット超過 (軸 4、101 tick)");
  h.StateCmd(StateCommand::READY);
  h.Ticks(24);
  h.Ticks(101, OverTorque(config, 4));
  h.Ticks(2);

  h.Note("RUN 2 回目: 新しい run_command が届くまで、届いた後");
  h.StateCmd(StateCommand::RUN);
  h.Ticks(2);
  h.Run(RunFrame(config, 0.0, 0.0));
  h.Ticks(2);

  h.Note("fault 33 (軸 2) -> OFF。OFF 中の run_command");
  h.Ticks(2, Fault(2, 33));
  h.Ticks(1);
  h.Run(c);
  h.Ticks(1);

  h.Note("watchdog: 直前に motor_status あり -> 何もしない、無し -> SERVO_OFF");
  h.StateCmd(StateCommand::SERVO_ON);
  h.Ticks(1);
  h.Watchdog();
  h.Watchdog();
  h.Ticks(1);

  h.Note("NoResponse (255、軸 5) -> OFF");
  h.StateCmd(StateCommand::SERVO_ON);
  h.Ticks(1);
  h.Ticks(1, Fault(5, 255));
  h.Ticks(1);

  h.Note("READY 途中の SERVO_OFF");
  h.StateCmd(StateCommand::SERVO_ON);
  h.StateCmd(StateCommand::READY);
  h.Ticks(3);
  h.StateCmd(StateCommand::SERVO_OFF);
  h.Ticks(2);

  return h.lines();
}

// ---------------------------------------------------------------------------
// 記録に頼らない個別の確認 (満たさなければ理由を出して false)
// ---------------------------------------------------------------------------

bool Check(bool cond, const std::string& what) {
  if (!cond) std::cerr << "CHECK FAILED: " << what << "\n";
  return cond;
}

bool ConfigureThrows(const RobotConfig& config) {
  RobotControlManager sm;
  try {
    sm.Configure(config, nullptr);
    return false;
  } catch (const std::runtime_error&) {
    return true;
  }
}

// 起動時検証: RCM が安全に動けない config は Configure が拒否する。
bool CheckConfigValidation(const RobotConfig& mimic) {
  bool ok = true;
  ok &= Check(!ConfigureThrows(mimic), "mimic config is accepted");

  // 車輪 (limit が NaN) から ready_hold を外す = 無制限の位置指令になる config
  auto no_hold = mimic;
  no_hold.axes[2].ready_hold.reset();
  ok &= Check(ConfigureThrows(no_hold), "wheel without ready_hold is rejected");

  // ready_hold は速度 0 の保持だけ (POSITION だと 0 rad へ動く)
  auto position_hold = mimic;
  position_hold.axes[2].ready_hold->motor_state = MotorState::POSITION;
  ok &= Check(ConfigureThrows(position_hold), "ready_hold with POSITION is rejected");

  // 補間する軸の limit が NaN
  auto nan_limit = mimic;
  nan_limit.axes[0].accel_limit = kNaN;
  ok &= Check(ConfigureThrows(nan_limit), "interpolated axis with NaN accel_limit is rejected");
  return ok;
}

// RcmStatus: 受理・拒否、READY の進捗、停止理由、トルクリミットの記録。
bool CheckStatus(RobotConfig config) {
  config.interpolation_time = kTestInterpolationTime;
  RobotControlManager sm;
  sm.Configure(config, MakeFaultEvaluator(config.protocol));

  std::vector<AxisAct> acts(config.axes.size());
  for (auto& a : acts) a.torque = 0.5;
  const auto tick = [&](int count) {
    for (int k = 0; k < count; ++k) {
      sm.UpdateMotorStatus(acts);
      sm.Step(kTickSec);
    }
  };
  const auto u8 = [](auto v) { return static_cast<uint8_t>(v); };
  bool ok = true;

  RcmStatus s = sm.GetStatus();
  ok &= Check(s.state == u8(State::OFF) && s.cause == 0 && s.reject == 0 &&
              s.fault_axis == 255 && s.trip_mask == 0 && s.reject_count == 0 &&
              s.progress == 0.0, "status: initial");

  // 受理しなかったコマンドと理由
  sm.HandleStateCommand(StateCommand::RUN);
  s = sm.GetStatus();
  ok &= Check(s.reject == u8(RcmReject::READY_NOT_DONE) &&
              s.reject_cmd == u8(StateCommand::RUN) && s.reject_count == 1,
              "status: RUN before READY is rejected as READY_NOT_DONE");
  sm.HandleStateCommand(StateCommand::READY);
  s = sm.GetStatus();
  ok &= Check(s.reject == u8(RcmReject::WRONG_STATE) &&
              s.reject_cmd == u8(StateCommand::READY) && s.reject_count == 2,
              "status: READY in OFF is rejected as WRONG_STATE");
  sm.HandleStateCommand(StateCommand::SERVO_ON);
  s = sm.GetStatus();
  ok &= Check(s.state == u8(State::STOP) && s.reject == 0 && s.reject_cmd == 0 &&
              s.reject_count == 2, "status: an accepted command clears reject");

  // READY の進捗: 単調に増え、1.0 になるまで ready_done は立たない
  tick(1);
  sm.HandleStateCommand(StateCommand::READY);
  double prev = -1.0;
  bool monotonic = true, done_early = false;
  for (int k = 0; k < 40; ++k) {
    tick(1);
    s = sm.GetStatus();
    monotonic = monotonic && s.progress >= prev;
    prev = s.progress;
    if (s.progress < 1.0 && s.ready_done) done_early = true;
  }
  ok &= Check(monotonic && !done_early, "status: READY progress is monotonic");
  ok &= Check(s.state == u8(State::READY) && s.progress == 1.0 && s.ready_done == 1,
              "status: READY complete");

  sm.HandleStateCommand(StateCommand::RUN);
  s = sm.GetStatus();
  ok &= Check(s.state == u8(State::RUN) && s.ready_done == 0 && s.progress == 1.0,
              "status: RUN");

  // トルクリミット: 100 tick 連続で trip_mask が立ち、超過が止んでも残る
  acts[3].torque = config.axes[3].torque_limit + 1.0;
  tick(99);
  ok &= Check(sm.GetStatus().trip_mask == 0, "status: no trip before 100 ticks");
  tick(1);
  ok &= Check(sm.GetStatus().trip_mask == (1u << 3), "status: trip at 100 ticks");
  acts[3].torque = 0.5;
  tick(5);
  ok &= Check(sm.GetStatus().trip_mask == (1u << 3), "status: trip stays after torque drops");

  // フォルト → OFF。軸と生値が残る
  acts[2].fault = 33;
  tick(1);
  acts[2].fault = 0;
  s = sm.GetStatus();
  ok &= Check(s.state == u8(State::OFF) && s.cause == u8(RcmCause::FAULT) &&
              s.fault_axis == 2 && s.fault_code == 33, "status: fault");

  // SERVO_ON の受理で停止理由とトリップの記録が消える
  tick(1);
  sm.HandleStateCommand(StateCommand::SERVO_ON);
  s = sm.GetStatus();
  ok &= Check(s.state == u8(State::STOP) && s.cause == 0 && s.fault_axis == 255 &&
              s.fault_code == 0 && s.trip_mask == 0, "status: SERVO_ON clears the record");

  // watchdog: motor_status が途絶えると OFF、理由が残る
  ok &= Check(!sm.OnWatchdog(), "status: watchdog with recent motor_status does nothing");
  ok &= Check(sm.OnWatchdog(), "status: watchdog without motor_status fires");
  s = sm.GetStatus();
  ok &= Check(s.state == u8(State::OFF) && s.cause == u8(RcmCause::MOTOR_STATUS_TIMEOUT),
              "status: watchdog cause");
  return ok;
}

// RUN は「その RUN に入ってから届いた run_command」だけを通す。
bool CheckRunEntry(RobotConfig config) {
  config.interpolation_time = kTestInterpolationTime;
  RobotControlManager sm;
  sm.Configure(config, MakeFaultEvaluator(config.protocol));

  std::vector<AxisAct> acts(config.axes.size());
  const auto tick = [&](int count) {
    for (int k = 0; k < count; ++k) {
      sm.UpdateMotorStatus(acts);
      sm.Step(kTickSec);
    }
  };
  const auto to_run = [&]() {
    sm.HandleStateCommand(StateCommand::READY);
    tick(40);
    return sm.HandleStateCommand(StateCommand::RUN) == RcmReject::NONE;
  };
  const auto passing = [&]() { return (sm.GetStatus().flags & rcm_flag::kPassThrough) != 0; };
  bool ok = true;

  sm.HandleStateCommand(StateCommand::SERVO_ON);
  tick(1);

  // RUN に入る前に届いた run_command は使わない
  sm.UpdateRunCommand(RunFrame(config, 0.3, 4.0));
  ok &= Check(to_run(), "run entry: first RUN accepted");
  const std::vector<AxisRef> ready_final = sm.GetCommands();
  tick(3);
  ok &= Check(!passing(), "run entry: not passing through before a run_command arrives");
  ok &= Check(sm.GetCommands()[0].ref_val == ready_final[0].ref_val &&
              sm.GetCommands()[2].ref_val == 0.0,
              "run entry: holds the READY final command (run_command from before RUN is ignored)");

  // 届いたらその tick から通す。速度参照・FF トルクも通る
  const auto frame = RunFrame(config, 0.1, 2.0);
  sm.UpdateRunCommand(frame);
  tick(1);
  ok &= Check(passing(), "run entry: passing through after a run_command");
  ok &= Check(sm.GetCommands()[0].ref_val == frame[0].ref_val &&
              sm.GetCommands()[2].ref_val == 2.0 &&
              sm.GetCommands()[0].ref_val_1 == 0.7 && sm.GetCommands()[0].ref_val_2 == 0.3,
              "run entry: run_command is passed through including ref_val_1 / ref_val_2");

  // STOP: 速度参照・FF トルクは引き継がない (ゲインは引き継ぐ)
  sm.HandleStateCommand(StateCommand::STOP);
  ok &= Check(sm.GetCommands()[0].ref_val_1 == 0.0 && sm.GetCommands()[0].ref_val_2 == 0.0 &&
              sm.GetCommands()[2].kv_scale == 20.0,
              "run entry: STOP clears ref_val_1 / ref_val_2 and keeps the gains");

  // 2 回目の RUN: 前回の RUN の指令 (車輪速度 2.0) を流さない
  tick(1);
  ok &= Check(to_run(), "run entry: second RUN accepted");
  tick(3);
  ok &= Check(!passing() && sm.GetCommands()[2].ref_val == 0.0 &&
              sm.GetCommands()[0].ref_val == ready_final[0].ref_val,
              "run entry: second RUN does not replay the previous session's run_command");
  return ok;
}

// 全軸 NaN (= 変えない) の gain_command。必要な軸だけ書き換えて使う
std::vector<AxisGain> NoGainChange(size_t n) {
  return std::vector<AxisGain>(n, AxisGain{kNaN, kNaN});
}

// gain_command: RCM が指令を作る間のゲインを上書きする (config の値は既定値)。既定方式 (mimic)。
bool CheckGainCommand(RobotConfig config) {
  config.interpolation_time = kTestInterpolationTime;
  RobotControlManager sm;
  sm.Configure(config, MakeFaultEvaluator(config.protocol));
  const size_t n = config.axes.size();
  std::vector<AxisAct> acts(n);
  const auto tick = [&](int count) {
    for (int k = 0; k < count; ++k) {
      sm.UpdateMotorStatus(acts);
      sm.Step(kTickSec);
    }
  };
  const auto rejected = [&]() {
    return (sm.GetStatus().flags & rcm_flag::kGainCommandRejected) != 0;
  };
  const auto kp = [&](size_t i) { return sm.GetCommands()[i].kp_scale; };
  const auto kv = [&](size_t i) { return sm.GetCommands()[i].kv_scale; };
  bool ok = true;

  // OFF では受け付けない
  auto g = NoGainChange(n);
  g[0].kp_scale = 1.5;
  sm.UpdateGainCommand(g);
  ok &= Check(rejected(), "gain: rejected in OFF");

  // STOP: 既定値から始まり、指定した軸・項目だけ変わる
  sm.HandleStateCommand(StateCommand::SERVO_ON);
  tick(1);
  ok &= Check(!rejected() && kp(0) == 1.0 && kv(0) == 1.0, "gain: SERVO_ON starts from the config defaults");
  sm.UpdateGainCommand(g);
  tick(1);
  ok &= Check(!rejected() && kp(0) == 1.5 && kv(0) == 1.0 && kp(1) == 1.0,
              "gain: applied in STOP, NaN fields and other axes unchanged");

  // 範囲外・負・無限大はフレームごと受け付けない
  for (const double bad : {2.5, -0.1, std::numeric_limits<double>::infinity()}) {
    auto b = NoGainChange(n);
    b[1].kd_scale = bad;
    b[0].kp_scale = 0.2;   // 同じフレームの正しい値も入らない
    sm.UpdateGainCommand(b);
    tick(1);
    ok &= Check(rejected() && kp(0) == 1.5 && kv(1) == 1.0, "gain: an out-of-range frame is rejected as a whole");
  }

  // READY に入ると既定値に戻る。移動中は受け付けない
  sm.HandleStateCommand(StateCommand::READY);
  tick(2);
  ok &= Check(kp(0) == 1.0 && kv(2) == 20.0, "gain: READY moves with the default gains (wheel = ready_hold)");
  g = NoGainChange(n);
  g[1].kp_scale = 0.5;
  sm.UpdateGainCommand(g);
  tick(1);
  ok &= Check(rejected() && kp(1) == 1.0, "gain: rejected while READY is moving");

  // READY 完了後と、RUN で run_command が届くまでは受け付ける
  tick(40);
  sm.UpdateGainCommand(g);
  tick(1);
  ok &= Check(!rejected() && kp(1) == 0.5, "gain: applied after READY completes");
  sm.HandleStateCommand(StateCommand::RUN);
  tick(2);
  ok &= Check(kp(1) == 0.5, "gain: kept while holding at RUN entry");
  g[1].kp_scale = 0.7;
  sm.UpdateGainCommand(g);
  tick(1);
  ok &= Check(!rejected() && kp(1) == 0.7, "gain: applied while holding at RUN entry");

  // パススルー中は run_command のゲインが出る。gain_command は効かず、拒否表示も立てない
  sm.UpdateRunCommand(RunFrame(config, 0.0, 1.0));
  tick(1);
  ok &= Check(kp(1) == 1.0 && kv(2) == 20.0, "gain: pass-through uses the run_command gains");
  g[1].kp_scale = 0.3;
  sm.UpdateGainCommand(g);
  tick(1);
  ok &= Check(!rejected() && kp(1) == 1.0, "gain: ignored (not flagged) during pass-through");

  // RUN -> STOP: 出していたゲインを引き継ぎ、そこから変えられる
  sm.HandleStateCommand(StateCommand::STOP);
  tick(1);
  ok &= Check(kp(1) == 1.0 && kv(2) == 20.0, "gain: STOP keeps the gains RUN was using");
  g = NoGainChange(n);
  g[0].kd_scale = 0.3;
  sm.UpdateGainCommand(g);
  tick(1);
  ok &= Check(kv(0) == 0.3 && kv(2) == 20.0, "gain: applied in STOP after RUN");

  // サーボを入れ直すと既定値に戻る
  sm.HandleStateCommand(StateCommand::SERVO_OFF);
  tick(1);
  sm.HandleStateCommand(StateCommand::SERVO_ON);
  tick(1);
  ok &= Check(kp(0) == 1.0 && kv(0) == 1.0 && kv(2) == 1.0, "gain: SERVO_ON resets to the config defaults");
  return ok;
}

// ---------------------------------------------------------------------------
// fixed_motor_state 指定時 (RCM が軌道を持つ。rsarm_v0 = FOCTIVE / PURE_IMPEDANCE)
// ---------------------------------------------------------------------------

constexpr double kArmDt = 0.002;  // rsarm の DCM tick

bool Near(double a, double b, double eps) { return std::abs(a - b) <= eps; }

// rsarm の RCM を main.cpp と同じ順序 (UpdateMotorStatus → Step) で動かす台。
struct ArmRig {
  RobotConfig config;
  RobotControlManager sm;
  std::vector<AxisAct> acts;

  explicit ArmRig(const RobotConfig& c) : config(c), acts(c.axes.size()) {
    sm.Configure(config, MakeFaultEvaluator(config.protocol));
    // 初期姿勢から離れた、リミット内の姿勢
    const double start[] = {0.30, -0.40, 0.20, -0.90};
    for (size_t i = 0; i < acts.size(); ++i) acts[i].position = start[i % 4];
  }

  void Tick(int count = 1, double dt = kArmDt) {
    for (int k = 0; k < count; ++k) {
      sm.UpdateMotorStatus(acts);
      sm.Step(dt);
    }
  }

  // main.cpp: state_command の後、STOP なら motor_status を待たずに 1 回出す
  RcmReject Cmd(StateCommand cmd) {
    const RcmReject r = sm.HandleStateCommand(cmd);
    if (sm.GetState() == State::STOP) sm.Step(0.0);
    return r;
  }

  const AxisRef& Out(size_t i) const { return sm.GetCommands()[i]; }
  bool Flag(uint8_t bit) const { return (sm.GetStatus().flags & bit) != 0; }
  size_t n() const { return config.axes.size(); }

  bool AllMotorState(MotorState m) const {
    for (const auto& c : sm.GetCommands()) if (c.motor_state != m) return false;
    return true;
  }

  // SERVO_ON → 保持位置の固定 → READY 完走 → RUN
  bool ToRun() {
    if (Cmd(StateCommand::SERVO_ON) != RcmReject::NONE) return false;
    Tick(1);
    if (Cmd(StateCommand::READY) != RcmReject::NONE) return false;
    Tick(static_cast<int>(config.interpolation_time / kArmDt) + 5);
    return Cmd(StateCommand::RUN) == RcmReject::NONE;
  }

  // initial_position + offset の PURE_IMPEDANCE フレーム
  std::vector<AxisRef> Frame(double offset, double vel = 0.0, double torque = 0.0,
                             double kp = 1.0, double kv = 1.0) const {
    std::vector<AxisRef> refs(n());
    for (size_t i = 0; i < n(); ++i) {
      refs[i].motor_state = MotorState::PURE_IMPEDANCE;
      refs[i].ref_val = config.axes[i].initial_position + offset;
      refs[i].ref_val_1 = vel;
      refs[i].ref_val_2 = torque;
      refs[i].kp_scale = kp;
      refs[i].kv_scale = kv;
      refs[i].velocity_limit = kNaN;
      refs[i].accel_limit = kNaN;
      refs[i].torque_limit = kNaN;
    }
    return refs;
  }
};

bool CheckArmValidation(const RobotConfig& arm) {
  bool ok = true;
  ok &= Check(!ConfigureThrows(arm), "arm: rsarm config is accepted");

  auto no_mode = arm;
  no_mode.fixed_motor_state.reset();
  ok &= Check(ConfigureThrows(no_mode), "arm: foctive without fixed_motor_state is rejected");

  auto moteus = arm;
  moteus.protocol = "moteus";
  ok &= Check(ConfigureThrows(moteus), "arm: fixed_motor_state with moteus is rejected");

  auto other_mode = arm;
  other_mode.fixed_motor_state = MotorState::POSITION_PD;
  ok &= Check(ConfigureThrows(other_mode), "arm: fixed_motor_state other than PURE_IMPEDANCE is rejected");

  auto with_hold = arm;
  with_hold.axes[0].ready_hold = ReadyHold{MotorState::VELOCITY, 0.0, 20.0};
  ok &= Check(ConfigureThrows(with_hold), "arm: ready_hold with fixed_motor_state is rejected");

  auto no_range = arm;
  no_range.axes[1].mech_lim_min = no_range.axes[1].mech_lim_max;
  ok &= Check(ConfigureThrows(no_range), "arm: empty mechanical range is rejected");

  auto init_outside = arm;
  init_outside.axes[1].initial_position = init_outside.axes[1].mech_lim_max + 0.1;
  ok &= Check(ConfigureThrows(init_outside), "arm: initial_position outside the range is rejected");

  // ready_by_run_command は fixed_motor_state 指定時だけ (同じ config でこのキーだけが違う)
  auto profiled = arm;
  profiled.protocol = "moteus";
  profiled.fixed_motor_state.reset();
  profiled.ready_by_run_command = false;
  auto profiled_by_command = profiled;
  profiled_by_command.ready_by_run_command = true;
  ok &= Check(!ConfigureThrows(profiled) && ConfigureThrows(profiled_by_command),
              "arm: ready_by_run_command without fixed_motor_state is rejected");
  return ok;
}

// SERVO_ON: 実測が無い・フォルト中は入れない。入れた後は次の実測を保持位置にする。
bool CheckArmServoOn(const RobotConfig& arm) {
  ArmRig r(arm);
  bool ok = true;

  ok &= Check(r.Cmd(StateCommand::SERVO_ON) == RcmReject::NO_MOTOR_STATUS &&
              r.sm.GetState() == State::OFF, "arm: SERVO_ON before any motor_status is rejected");

  r.acts[1].fault = 1;
  r.Tick(1);
  ok &= Check(r.Cmd(StateCommand::SERVO_ON) == RcmReject::FAULT_ACTIVE &&
              r.sm.GetState() == State::OFF, "arm: SERVO_ON with an active fault is rejected");
  r.acts[1].fault = 0;
  r.Tick(1);

  ok &= Check(r.Cmd(StateCommand::SERVO_ON) == RcmReject::NONE &&
              r.sm.GetState() == State::STOP, "arm: SERVO_ON accepted");
  ok &= Check(r.Flag(rcm_flag::kHoldPending) && r.AllMotorState(MotorState::OFF),
              "arm: commands stay OFF until the hold position is latched");
  ok &= Check(r.Cmd(StateCommand::READY) == RcmReject::NO_MOTOR_STATUS,
              "arm: READY before the hold position is latched is rejected");

  // 次の motor_status の実測位置で保持を始める (この時点の値を取る)
  r.acts[0].position = 0.33;
  r.Tick(1);
  bool latched = !r.Flag(rcm_flag::kHoldPending) && r.AllMotorState(MotorState::PURE_IMPEDANCE);
  for (size_t i = 0; i < r.n(); ++i) {
    latched = latched && r.Out(i).ref_val == r.acts[i].position && r.Out(i).ref_val_1 == 0.0 &&
              r.Out(i).ref_val_2 == 0.0 && r.Out(i).kp_scale == arm.axes[i].kp_scale &&
              r.Out(i).kv_scale == arm.axes[i].kd_scale;
  }
  ok &= Check(latched, "arm: hold starts at the measured position with the config gains");

  // 実測が動いても保持位置は動かない (FOCTIVE の STOP = 脱力 や「実測に追従」にならない)
  const double held = r.Out(0).ref_val;
  for (auto& a : r.acts) a.position += 0.2;
  r.Tick(5);
  ok &= Check(r.Out(0).ref_val == held, "arm: the hold position does not follow the measurement");
  return ok;
}

// ff_torque: RCM が指令を作っている間 ref_val_2 に入る。クランプ、途絶時は保持。
bool CheckArmFeedforward(const RobotConfig& arm) {
  ArmRig r(arm);
  bool ok = true;
  r.Tick(1);
  r.Cmd(StateCommand::SERVO_ON);
  r.Tick(1);
  ok &= Check(r.Out(0).ref_val_2 == 0.0 && !r.Flag(rcm_flag::kFfFresh),
              "arm ff: zero until ff_torque arrives");

  const double limit = arm.axes[2].torque_limit;
  std::vector<AxisFeedforward> ff(r.n());
  ff[0].torque = 1.0;
  ff[1].torque = -2.0;
  ff[2].torque = limit + 4.0;
  ff[3].torque = -(limit + 4.0);
  r.sm.UpdateFfTorque(ff);
  r.Tick(1);
  ok &= Check(r.Out(0).ref_val_2 == 1.0 && r.Out(1).ref_val_2 == -2.0 &&
              r.Out(2).ref_val_2 == limit && r.Out(3).ref_val_2 == -limit &&
              r.Flag(rcm_flag::kFfFresh), "arm ff: applied in STOP, clamped to torque_limit");

  auto bad = ff;
  bad[0].torque = kNaN;
  r.sm.UpdateFfTorque(bad);
  r.Tick(1);
  ok &= Check(r.Out(0).ref_val_2 == 1.0, "arm ff: a non-finite frame is ignored");

  // 途絶: 値は使い続け、フラグだけ落ちる
  r.Tick(60);  // 0.12 s
  ok &= Check(r.Out(0).ref_val_2 == 1.0 && !r.Flag(rcm_flag::kFfFresh),
              "arm ff: stale value is kept, flag drops");

  // READY 中と、RUN で run_command を通すまでの間も入る
  r.sm.UpdateFfTorque(ff);
  r.Cmd(StateCommand::READY);
  r.Tick(10);
  ok &= Check(r.Out(1).ref_val_2 == -2.0, "arm ff: applied in READY");
  r.Tick(static_cast<int>(arm.interpolation_time / kArmDt));
  r.Cmd(StateCommand::RUN);
  r.Tick(2);
  ok &= Check(r.Out(1).ref_val_2 == -2.0, "arm ff: applied in RUN before a run_command");

  // パススルー中は足さない (run_command が自分で持つ)
  r.sm.UpdateRunCommand(r.Frame(0.0, 0.0, 0.25));
  r.Tick(1);
  ok &= Check(r.Out(1).ref_val_2 == 0.25, "arm ff: not added to a passed-through run_command");

  // STOP に戻ると再び入る
  r.Cmd(StateCommand::STOP);
  ok &= Check(r.Out(1).ref_val_2 == -2.0, "arm ff: applied again on RUN -> STOP");

  // 途絶えたまま SERVO_ON し直したら、古い姿勢の値は使わない
  r.Cmd(StateCommand::SERVO_OFF);
  r.Tick(100);
  r.Cmd(StateCommand::SERVO_ON);
  r.Tick(1);
  ok &= Check(r.Out(1).ref_val_2 == 0.0, "arm ff: a stale value is dropped at SERVO_ON");
  return ok;
}

// READY: 最小ジャーク。所要時間は tick によらず interpolation_time。
bool CheckArmReady(const RobotConfig& arm) {
  bool ok = true;
  for (const double dt : {0.002, 0.003}) {
    ArmRig r(arm);
    r.Tick(1, dt);
    r.Cmd(StateCommand::SERVO_ON);
    r.Tick(1, dt);
    std::vector<double> start(r.n()), prev(r.n()), travelled(r.n(), 0.0), peak(r.n(), 0.0);
    for (size_t i = 0; i < r.n(); ++i) start[i] = prev[i] = r.Out(i).ref_val;

    ok &= Check(r.Cmd(StateCommand::READY) == RcmReject::NONE, "arm ready: accepted");
    int ticks = 0;
    bool monotonic = true, ran_early = false;
    double first_step = 0.0;
    while (!r.sm.IsReadyComplete() && ticks < 100000) {
      if (r.sm.HandleStateCommand(StateCommand::RUN) != RcmReject::READY_NOT_DONE) ran_early = true;
      r.Tick(1, dt);
      ++ticks;
      for (size_t i = 0; i < r.n(); ++i) {
        const double delta = arm.axes[i].initial_position - start[i];
        const double step = r.Out(i).ref_val - prev[i];
        if (step * delta < -1e-15) monotonic = false;
        if (ticks == 1 && i == 0) first_step = std::abs(step);
        travelled[i] += r.Out(i).ref_val_1 * dt;
        peak[i] = std::max(peak[i], std::abs(r.Out(i).ref_val_1));
        prev[i] = r.Out(i).ref_val;
      }
    }
    const int expected = static_cast<int>(std::lround(arm.interpolation_time / dt));
    ok &= Check(std::abs(ticks - expected) <= 2,
                "arm ready: takes interpolation_time regardless of the tick (ticks=" +
                std::to_string(ticks) + ", expected " + std::to_string(expected) + ")");
    ok &= Check(monotonic && !ran_early, "arm ready: monotonic, RUN rejected until complete");
    ok &= Check(first_step < 1e-6, "arm ready: starts smoothly from the held position");
    bool ends = true, shape = true;
    for (size_t i = 0; i < r.n(); ++i) {
      const double delta = arm.axes[i].initial_position - start[i];
      ends = ends && r.Out(i).ref_val == arm.axes[i].initial_position &&
             r.Out(i).ref_val_1 == 0.0 && r.Out(i).kp_scale == arm.axes[i].kp_scale &&
             r.Out(i).kv_scale == arm.axes[i].kd_scale &&
             r.Out(i).motor_state == MotorState::PURE_IMPEDANCE;
      // 速度参照は位置指令の微分になっている: 積分 = 移動量、ピーク = 1.875 Δ/T
      shape = shape && Near(travelled[i], delta, 1e-3 * std::abs(delta) + 1e-9) &&
              Near(peak[i], 1.875 * std::abs(delta) / arm.interpolation_time,
                   1e-3 * std::abs(delta) + 1e-9);
    }
    ok &= Check(ends, "arm ready: ends exactly at initial_position with zero velocity reference");
    ok &= Check(shape, "arm ready: velocity reference matches the minimum-jerk trajectory");
  }
  return ok;
}

// RUN: 通してよい run_command だけを通す。位置は機械リミット、FF トルクは torque_limit で収める。
bool CheckArmRun(const RobotConfig& arm) {
  ArmRig r(arm);
  bool ok = true;
  r.Tick(1);
  ok &= Check(r.ToRun(), "arm run: reaches RUN");
  r.Tick(3);
  bool holding = !r.Flag(rcm_flag::kPassThrough);
  for (size_t i = 0; i < r.n(); ++i) {
    holding = holding && r.Out(i).ref_val == arm.axes[i].initial_position &&
              r.Out(i).ref_val_1 == 0.0;
  }
  ok &= Check(holding, "arm run: holds the READY final pose until a run_command is passed");

  const auto unchanged = [&]() {
    bool same = !r.Flag(rcm_flag::kPassThrough) && r.Flag(rcm_flag::kRunCommandRejected);
    for (size_t i = 0; i < r.n(); ++i) {
      same = same && r.Out(i).ref_val == arm.axes[i].initial_position;
    }
    return same;
  };

  auto wrong_mode = r.Frame(0.0);
  wrong_mode[2].motor_state = MotorState::POSITION;
  r.sm.UpdateRunCommand(wrong_mode);
  r.Tick(1);
  ok &= Check(unchanged(), "arm run: a frame with another MotorState is dropped as a whole");

  auto not_finite = r.Frame(0.0);
  not_finite[1].ref_val_1 = kNaN;
  r.sm.UpdateRunCommand(not_finite);
  r.Tick(1);
  ok &= Check(unchanged(), "arm run: a frame with a non-finite value is dropped");

  r.sm.UpdateRunCommand(r.Frame(0.2));
  r.Tick(1);
  ok &= Check(unchanged(), "arm run: the first frame must start near the held position");

  r.sm.UpdateRunCommand(r.Frame(0.01, 0.5, 1.5, 1.1, 0.9));
  r.Tick(1);
  bool passed = r.Flag(rcm_flag::kPassThrough) && !r.Flag(rcm_flag::kRunCommandRejected);
  for (size_t i = 0; i < r.n(); ++i) {
    passed = passed && r.Out(i).ref_val == arm.axes[i].initial_position + 0.01 &&
             r.Out(i).ref_val_1 == 0.5 && r.Out(i).ref_val_2 == 1.5 &&
             r.Out(i).kp_scale == 1.1 && r.Out(i).kv_scale == 0.9;
  }
  ok &= Check(passed, "arm run: a valid frame is passed through with its gains");

  // 位置は機械リミット (超えたら速度参照も 0)、FF トルクは torque_limit で収める
  auto beyond = r.Frame(0.02, 0.3, 99.0);
  beyond[3].ref_val = arm.axes[3].mech_lim_max + 0.3;
  beyond[0].ref_val = arm.axes[0].mech_lim_min - 0.3;
  r.sm.UpdateRunCommand(beyond);
  r.Tick(1);
  ok &= Check(r.Out(3).ref_val == arm.axes[3].mech_lim_max && r.Out(3).ref_val_1 == 0.0 &&
              r.Out(0).ref_val == arm.axes[0].mech_lim_min && r.Out(0).ref_val_1 == 0.0 &&
              r.Out(1).ref_val_1 == 0.3,
              "arm run: positions are clamped to the mechanical range");
  ok &= Check(r.Out(1).ref_val_2 == arm.axes[1].torque_limit,
              "arm run: feed-forward torque is clamped to torque_limit");

  // RUN -> STOP: 直前の指令位置とゲインのまま保持、速度参照は 0
  r.sm.UpdateRunCommand(r.Frame(0.03, 0.4, 1.0, 1.2, 0.7));
  r.Tick(1);
  const double last = r.Out(1).ref_val;
  ok &= Check(r.Cmd(StateCommand::STOP) == RcmReject::NONE, "arm run: STOP accepted");
  ok &= Check(r.Out(1).ref_val == last && r.Out(1).ref_val_1 == 0.0 &&
              r.Out(1).kp_scale == 1.2 && r.Out(1).kv_scale == 0.7 &&
              r.AllMotorState(MotorState::PURE_IMPEDANCE),
              "arm run: STOP holds the last commanded position and gains");
  r.Tick(5);
  ok &= Check(r.Out(1).ref_val == last, "arm run: STOP keeps holding");

  // 再 READY: 保持中の指令位置から連続して始まり、ゲインは config に戻る
  ok &= Check(r.Cmd(StateCommand::READY) == RcmReject::NONE, "arm run: READY from STOP");
  r.Tick(1);
  ok &= Check(Near(r.Out(1).ref_val, last, 1e-6) && r.Out(1).kp_scale == arm.axes[1].kp_scale,
              "arm run: READY restarts from the held command with the config gains");
  return ok;
}

// run_command の途絶 → STOP (パススルーを始めた後だけ)。
bool CheckArmTimeout(const RobotConfig& arm) {
  ArmRig r(arm);
  bool ok = true;
  const int limit_ticks = static_cast<int>(arm.run_command_timeout / kArmDt);
  ok &= Check(arm.run_command_timeout > 0.0, "arm timeout: rsarm config enables it");
  r.Tick(1);
  r.ToRun();

  // RUN に入って最初の 1 件を待っている間は対象外 (READY の最終姿勢を保持している)
  r.Tick(limit_ticks * 3);
  ok &= Check(r.sm.GetState() == State::RUN, "arm timeout: no timeout while holding at RUN entry");

  r.sm.UpdateRunCommand(r.Frame(0.01));
  r.Tick(limit_ticks - 2);
  ok &= Check(r.sm.GetState() == State::RUN, "arm timeout: still RUN within the timeout");
  r.sm.UpdateRunCommand(r.Frame(0.02));  // 届けば延長
  r.Tick(limit_ticks - 2);
  ok &= Check(r.sm.GetState() == State::RUN, "arm timeout: a run_command restarts the timer");

  const double last = r.Out(0).ref_val;
  r.Tick(5);
  ok &= Check(r.sm.GetState() == State::STOP &&
              r.sm.GetStatus().cause == static_cast<uint8_t>(RcmCause::RUN_COMMAND_TIMEOUT),
              "arm timeout: STOP after the timeout, with the cause");
  ok &= Check(r.Out(0).ref_val == last && r.Out(0).ref_val_1 == 0.0 &&
              r.AllMotorState(MotorState::PURE_IMPEDANCE),
              "arm timeout: holds the last commanded position");
  return ok;
}

// フォルトとトルクリミット。
bool CheckArmFaultAndTrip(const RobotConfig& arm) {
  ArmRig r(arm);
  bool ok = true;
  r.Tick(1);
  r.Cmd(StateCommand::SERVO_ON);
  r.Tick(1);

  // トルクリミット: 記録だけで、軸は OFF にしない
  r.acts[1].torque = arm.axes[1].torque_limit + 1.0;
  r.Tick(120);
  r.acts[1].torque = 0.0;
  ok &= Check(r.sm.GetStatus().trip_mask == (1u << 1) &&
              r.AllMotorState(MotorState::PURE_IMPEDANCE),
              "arm trip: reported in trip_mask, the axis stays on");

  // フォルト (FOCTIVE は alarm != 0) → 全軸 OFF
  r.acts[2].fault = 7;
  r.Tick(1);
  const RcmStatus s = r.sm.GetStatus();
  ok &= Check(r.sm.GetState() == State::OFF && r.AllMotorState(MotorState::OFF) &&
              s.cause == static_cast<uint8_t>(RcmCause::FAULT) && s.fault_axis == 2 &&
              s.fault_code == 7, "arm fault: all axes OFF with the cause");
  ok &= Check(r.Cmd(StateCommand::SERVO_ON) == RcmReject::FAULT_ACTIVE,
              "arm fault: SERVO_ON rejected while the fault persists");

  // フォルトが消えたら入れ直せる。保持位置はそのときの実測から取り直す
  r.acts[2].fault = 0;
  for (auto& a : r.acts) a.position -= 0.15;
  r.Tick(1);
  ok &= Check(r.Cmd(StateCommand::SERVO_ON) == RcmReject::NONE, "arm fault: SERVO_ON after it clears");
  r.Tick(1);
  ok &= Check(r.Out(0).ref_val == r.acts[0].position && r.AllMotorState(MotorState::PURE_IMPEDANCE),
              "arm fault: hold position is taken again from the measurement");
  return ok;
}

// gain_command (rsarm): 保持中・READY 完了後にゲインを変えても、指令位置は動かない。
bool CheckArmGain(const RobotConfig& arm) {
  ArmRig r(arm);
  bool ok = true;
  const auto rejected = [&]() { return r.Flag(rcm_flag::kGainCommandRejected); };
  r.Tick(1);
  r.Cmd(StateCommand::SERVO_ON);

  // 保持位置を固定する前 (指令は OFF) は受け付けない
  auto g = NoGainChange(r.n());
  g[0].kp_scale = 1.2;
  r.sm.UpdateGainCommand(g);
  ok &= Check(rejected(), "arm gain: rejected before the hold position is latched");

  r.Tick(1);
  const double held = r.Out(0).ref_val;
  ok &= Check(r.Out(0).kp_scale == arm.axes[0].kp_scale, "arm gain: hold starts with the config gains");
  r.sm.UpdateGainCommand(g);
  r.Tick(1);
  ok &= Check(!rejected() && r.Out(0).kp_scale == 1.2 && r.Out(0).kv_scale == arm.axes[0].kd_scale &&
              r.Out(0).ref_val == held && r.AllMotorState(MotorState::PURE_IMPEDANCE),
              "arm gain: applied in STOP without moving the hold position");

  // READY: 既定値で動かし、移動中は受け付けない。完了後は受け付ける
  r.Cmd(StateCommand::READY);
  r.Tick(5);
  ok &= Check(r.Out(0).kp_scale == arm.axes[0].kp_scale, "arm gain: READY moves with the config gains");
  r.sm.UpdateGainCommand(g);
  r.Tick(1);
  ok &= Check(rejected() && r.Out(0).kp_scale == arm.axes[0].kp_scale,
              "arm gain: rejected while READY is moving");
  r.Tick(static_cast<int>(arm.interpolation_time / kArmDt) + 5);
  r.sm.UpdateGainCommand(g);
  r.Tick(1);
  ok &= Check(!rejected() && r.Out(0).kp_scale == 1.2 &&
              r.Out(0).ref_val == arm.axes[0].initial_position,
              "arm gain: applied after READY completes");

  // RUN: run_command が届くまでは設定値、届いたら run_command のゲイン
  r.Cmd(StateCommand::RUN);
  r.Tick(2);
  ok &= Check(r.Out(0).kp_scale == 1.2, "arm gain: kept while holding at RUN entry");
  r.sm.UpdateRunCommand(r.Frame(0.0, 0.0, 0.0, 0.9, 0.6));
  r.Tick(1);
  ok &= Check(r.Out(0).kp_scale == 0.9 && r.Out(0).kv_scale == 0.6,
              "arm gain: pass-through uses the run_command gains");

  // STOP: RUN のゲインを引き継ぎ、そこから変えられる
  r.Cmd(StateCommand::STOP);
  ok &= Check(r.Out(0).kp_scale == 0.9 && r.Out(0).kv_scale == 0.6, "arm gain: STOP keeps the RUN gains");
  g = NoGainChange(r.n());
  g[0].kd_scale = 1.0;
  r.sm.UpdateGainCommand(g);
  r.Tick(1);
  ok &= Check(r.Out(0).kp_scale == 0.9 && r.Out(0).kv_scale == 1.0, "arm gain: applied in STOP after RUN");
  return ok;
}

// ready_by_run_command: READY の移動は run_command で受け、到達は RCM が initial_position と比べて決める。
bool CheckArmReadyByRunCommand(const RobotConfig& arm) {
  bool ok = true;
  const int limit_ticks = static_cast<int>(arm.run_command_timeout / kArmDt);
  const auto status = [](const ArmRig& r) { return r.sm.GetStatus(); };
  // 保持位置 start から initial_position へ割合 u まで進んだ位置のフレーム (ゲイン・FF は通らない値を入れておく)
  const auto frame_at = [&](const ArmRig& r, const std::vector<double>& start, double u, double vel) {
    auto f = r.Frame(0.0, vel, 3.0, 1.7, 0.3);
    for (size_t i = 0; i < r.n(); ++i) {
      f[i].ref_val = start[i] + (arm.axes[i].initial_position - start[i]) * u;
    }
    return f;
  };

  ArmRig r(arm);
  r.Tick(1);
  r.Cmd(StateCommand::SERVO_ON);
  r.Tick(1);
  std::vector<AxisFeedforward> ff(r.n());
  for (size_t i = 0; i < r.n(); ++i) ff[i].torque = 0.1 * (i + 1);
  r.sm.UpdateFfTorque(ff);
  std::vector<double> start(r.n());
  for (size_t i = 0; i < r.n(); ++i) start[i] = r.Out(i).ref_val;

  // READY に入っても RCM は動かさない。run_command が届くまで保持 (途絶の対象外)
  ok &= Check(r.Cmd(StateCommand::READY) == RcmReject::NONE, "arm ready-by-command: READY accepted");
  r.Tick(limit_ticks * 3);
  bool holding = r.sm.GetState() == State::READY && !r.sm.IsReadyComplete() &&
                 !r.Flag(rcm_flag::kPassThrough) && status(r).progress == 0.0;
  for (size_t i = 0; i < r.n(); ++i) {
    holding = holding && r.Out(i).ref_val == start[i] && r.Out(i).ref_val_1 == 0.0;
  }
  ok &= Check(holding, "arm ready-by-command: holds the start position until a run_command arrives");
  ok &= Check(r.Cmd(StateCommand::RUN) == RcmReject::READY_NOT_DONE,
              "arm ready-by-command: RUN rejected before the move");

  // 最初のフレームは保持位置の近くから (RUN の入口と同じ検証)
  r.sm.UpdateRunCommand(frame_at(r, start, 0.5, 0.0));
  r.Tick(1);
  ok &= Check(r.Flag(rcm_flag::kRunCommandRejected) && r.Out(0).ref_val == start[0],
              "arm ready-by-command: the first frame must start near the held position");

  // 位置と速度参照だけが通る。ゲインは config の値、FF トルクは ff_torque 入力のまま
  const int steps = 200;
  bool follows = true, in_progress = true;
  double last_progress = 0.0;
  for (int k = 1; k < steps; ++k) {
    const double u = static_cast<double>(k) / steps;
    r.sm.UpdateRunCommand(frame_at(r, start, u, 0.2));
    r.Tick(1);
    const double progress = status(r).progress;
    in_progress = in_progress && !r.sm.IsReadyComplete() && status(r).ready_done == 0 &&
                  progress >= last_progress && progress < 1.0 && r.Flag(rcm_flag::kPassThrough);
    last_progress = progress;
    for (size_t i = 0; i < r.n(); ++i) {
      follows = follows &&
                Near(r.Out(i).ref_val, start[i] + (arm.axes[i].initial_position - start[i]) * u, 1e-12) &&
                r.Out(i).ref_val_1 == 0.2 && r.Out(i).ref_val_2 == ff[i].torque &&
                r.Out(i).kp_scale == arm.axes[i].kp_scale && r.Out(i).kv_scale == arm.axes[i].kd_scale &&
                r.Out(i).motor_state == MotorState::PURE_IMPEDANCE;
    }
  }
  ok &= Check(follows, "arm ready-by-command: passes position and velocity, keeps its own gains and ff_torque");
  ok &= Check(in_progress && last_progress > 0.9,
              "arm ready-by-command: not complete while moving, progress follows the remaining distance");

  // initial_position に着いていても、速度参照が残っている間は完了にしない
  r.sm.UpdateRunCommand(frame_at(r, start, 1.0, 0.2));
  r.Tick(1);
  ok &= Check(!r.sm.IsReadyComplete(), "arm ready-by-command: not complete with a velocity reference left");

  // 着いた (位置 = initial_position、速度参照 0) → 完了。以後は RCM が initial_position を出す
  r.sm.UpdateRunCommand(frame_at(r, start, 1.0, 0.0));
  r.Tick(1);
  bool done = r.sm.IsReadyComplete() && status(r).ready_done == 1 && status(r).progress == 1.0 &&
              !r.Flag(rcm_flag::kPassThrough);
  for (size_t i = 0; i < r.n(); ++i) {
    done = done && r.Out(i).ref_val == arm.axes[i].initial_position && r.Out(i).ref_val_1 == 0.0;
  }
  ok &= Check(done, "arm ready-by-command: complete once the command is at initial_position at rest");
  r.sm.UpdateRunCommand(frame_at(r, start, 0.99, 0.2));
  r.Tick(limit_ticks * 3);
  ok &= Check(r.sm.GetState() == State::READY && r.Out(0).ref_val == arm.axes[0].initial_position &&
              r.Out(0).ref_val_1 == 0.0,
              "arm ready-by-command: after completion run_command is ignored, no timeout");

  // RUN: READY の間に届いたフレームは持ち越さない
  ok &= Check(r.Cmd(StateCommand::RUN) == RcmReject::NONE, "arm ready-by-command: RUN accepted after completion");
  r.Tick(3);
  ok &= Check(!r.Flag(rcm_flag::kPassThrough) && r.Out(0).ref_val == arm.axes[0].initial_position,
              "arm ready-by-command: RUN holds until a run_command of its own");

  // 移動中に run_command が途絶えたら STOP (速度参照を持ったまま止まらない)
  ArmRig t(arm);
  t.Tick(1);
  t.Cmd(StateCommand::SERVO_ON);
  t.Tick(1);
  for (size_t i = 0; i < t.n(); ++i) start[i] = t.Out(i).ref_val;
  t.Cmd(StateCommand::READY);
  t.sm.UpdateRunCommand(frame_at(t, start, 0.01, 0.2));
  t.Tick(limit_ticks - 2);
  ok &= Check(t.sm.GetState() == State::READY, "arm ready-by-command: still READY within the timeout");
  const double last = t.Out(0).ref_val;
  t.Tick(5);
  ok &= Check(t.sm.GetState() == State::STOP &&
              t.sm.GetStatus().cause == static_cast<uint8_t>(RcmCause::RUN_COMMAND_TIMEOUT) &&
              t.Out(0).ref_val == last && t.Out(0).ref_val_1 == 0.0,
              "arm ready-by-command: STOP at the last command when run_command stops mid-move");

  // STOP から READY をやり直す: 前の READY のフレームは使わず、保持位置で待つ
  ok &= Check(t.Cmd(StateCommand::READY) == RcmReject::NONE, "arm ready-by-command: READY again from STOP");
  t.Tick(5);
  ok &= Check(t.Out(0).ref_val == last && !t.Flag(rcm_flag::kPassThrough),
              "arm ready-by-command: a new READY waits for a new run_command");
  return ok;
}

bool CheckArm(const RobotConfig& real) {
  bool ok = true;
  // 実物の rsarm_v0.json は READY の移動を rsarm_controller に任せる (TCP の直線)。
  // RCM が自分で作る READY を見る確認は、このキーだけ外した config で行う
  ok &= Check(real.ready_by_run_command, "arm: rsarm config sets ready_by_run_command");
  auto with_command = real;
  with_command.ready_by_run_command = true;
  ok = CheckArmReadyByRunCommand(with_command) && ok;
  auto arm = real;
  arm.ready_by_run_command = false;
  ok = CheckArmValidation(arm) && ok;
  ok = CheckArmGain(arm) && ok;
  ok = CheckArmServoOn(arm) && ok;
  ok = CheckArmFeedforward(arm) && ok;
  ok = CheckArmReady(arm) && ok;
  ok = CheckArmRun(arm) && ok;
  ok = CheckArmTimeout(arm) && ok;
  ok = CheckArmFaultAndTrip(arm) && ok;
  if (ok) std::cout << "rsarm_v0: OK (fixed_motor_state checks)\n";
  return ok;
}

// フォルト判定は protocol で決まる。
bool CheckFaultEvaluator() {
  const auto goes_off = [](const FaultEvaluator& eval, uint8_t fault) {
    const auto r = eval(fault);
    return r.has_value() && *r == State::OFF;
  };
  bool ok = true;
  const auto moteus = MakeFaultEvaluator("moteus");
  ok &= Check(!moteus(0).has_value(), "moteus: 0 is normal");
  ok &= Check(goes_off(moteus, 33), "moteus: error code -> OFF");
  ok &= Check(!moteus(96).has_value(), "moteus: warning code is ignored");
  ok &= Check(goes_off(moteus, 255), "moteus: NoResponse -> OFF");
  const auto foctive = MakeFaultEvaluator("foctive");
  ok &= Check(!foctive(0).has_value(), "foctive: 0 is normal");
  ok &= Check(goes_off(foctive, 1), "foctive: any alarm -> OFF");
  ok &= Check(goes_off(foctive, 96), "foctive: no warning range");
  ok &= Check(goes_off(foctive, 255), "foctive: NoResponse -> OFF");
  return ok;
}

// robot_config を読んだ結果 (RobotConfig の全フィールド) を文字にする。
// robot_config の JSON の形やパーサを変えたときに「読んだ結果は変わっていない」を記録と突き合わせて
// 確かめるためのもの。フィールドを足したらここにも足す (記録は --update で取り直す)。
std::vector<std::string> DumpConfig(const RobotConfig& c) {
  std::vector<std::string> out;
  auto join = [](const std::vector<std::string>& v) {
    std::string s;
    for (size_t i = 0; i < v.size(); ++i) s += (i ? "," : "") + v[i];
    return s;
  };
  out.push_back("robot_name=" + c.robot_name);
  out.push_back("transport=" + c.transport);
  out.push_back("protocol=" + c.protocol);
  out.push_back("comm_ch=" + join(c.comm_ch));
  out.push_back("interpolation_time=" + Num(c.interpolation_time));
  out.push_back("fixed_motor_state=" +
                (c.fixed_motor_state ? std::to_string(static_cast<int>(*c.fixed_motor_state))
                                   : std::string("none")));
  out.push_back("run_command_timeout=" + Num(c.run_command_timeout));
  out.push_back("ready_by_run_command=" + std::to_string(c.ready_by_run_command ? 1 : 0));
  out.push_back("controller=" + c.controller);
  out.push_back("model_mjcf=" + c.model_mjcf);
  out.push_back("model_urdf=" + c.model_urdf);
  out.push_back("tcp_dims=" + std::to_string(c.tcp_dims));
  out.push_back("tcp_z_max=" + Num(c.tcp_z_max));
  out.push_back("grav_scale=" + Num(c.grav_scale));
  for (const auto& b : c.keepout_boxes) {
    out.push_back("keepout_box name=" + b.name +
                  " center=" + join({Num(b.center[0]), Num(b.center[1]), Num(b.center[2])}) +
                  " size=" + join({Num(b.size[0]), Num(b.size[1]), Num(b.size[2])}));
  }
  out.push_back("imu_mount_rpy_deg=" + join({Num(c.imu_mount_rpy_deg[0]), Num(c.imu_mount_rpy_deg[1]),
                                             Num(c.imu_mount_rpy_deg[2])}));
  out.push_back("axes=" + std::to_string(c.axes.size()));
  for (const auto& a : c.axes) {
    out.push_back("axis name=" + a.name +
                  " device_id=" + std::to_string(a.device_id) +
                  " comm_ch=" + std::to_string(a.comm_ch) +
                  " motdir=" + std::to_string(a.motdir));
    out.push_back("  initial_position=" + Num(a.initial_position) +
                  " mech_lim_max=" + Num(a.mech_lim_max) +
                  " mech_lim_min=" + Num(a.mech_lim_min) +
                  " reset_at_max=" + std::to_string(a.reset_at_max ? 1 : 0));
    out.push_back("  velocity_limit=" + Num(a.velocity_limit) +
                  " accel_limit=" + Num(a.accel_limit) +
                  " torque_limit=" + Num(a.torque_limit) +
                  " kp_scale=" + Num(a.kp_scale) +
                  " kd_scale=" + Num(a.kd_scale));
    out.push_back(a.ready_hold
                      ? "  ready_hold motor_state=" +
                            std::to_string(static_cast<int>(a.ready_hold->motor_state)) +
                            " kp_scale=" + Num(a.ready_hold->kp_scale) +
                            " kd_scale=" + Num(a.ready_hold->kd_scale)
                      : std::string("  ready_hold none"));
  }
  return out;
}

std::filesystem::path RepoRoot() { return RCM_TEST_REPO_ROOT; }

std::filesystem::path GoldenPath(const std::string& name) {
  return RepoRoot() / "src/cpp/node/robot_control_manager/testdata" / (name + ".golden.txt");
}

bool WriteGolden(const std::string& name, const std::vector<std::string>& lines) {
  const auto path = GoldenPath(name);
  std::filesystem::create_directories(path.parent_path());
  std::ofstream ofs(path);
  for (const auto& line : lines) ofs << line << "\n";
  ofs.close();
  if (!ofs) {
    std::cerr << name << ": cannot write " << path << "\n";
    return false;
  }
  std::cout << name << ": wrote " << lines.size() << " lines to " << path << "\n";
  return true;
}

bool CompareGolden(const std::string& name, const std::vector<std::string>& lines) {
  const auto path = GoldenPath(name);
  std::ifstream ifs(path);
  if (!ifs) {
    std::cerr << name << ": golden not found: " << path << " (run with --update to record)\n";
    return false;
  }
  std::vector<std::string> golden;
  for (std::string line; std::getline(ifs, line);) golden.push_back(line);

  const size_t common = std::min(golden.size(), lines.size());
  for (size_t i = 0; i < common; ++i) {
    if (golden[i] == lines[i]) continue;
    std::cerr << name << ": MISMATCH at line " << (i + 1) << "\n";
    // 直近の見出し (# 行) を出して、どの場面かを分かるようにする
    for (size_t k = i; k-- > 0;) {
      if (!lines[k].empty() && lines[k][0] == '#') {
        std::cerr << "  scene   : " << lines[k] << "\n";
        break;
      }
    }
    std::cerr << "  expected: " << golden[i] << "\n"
              << "  actual  : " << lines[i] << "\n";
    return false;
  }
  if (golden.size() != lines.size()) {
    std::cerr << name << ": MISMATCH line count: expected " << golden.size()
              << ", actual " << lines.size() << "\n";
    return false;
  }
  std::cout << name << ": OK (" << lines.size() << " lines match)\n";
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  const bool update = (argc > 1 && std::string(argv[1]) == "--update");

  bool ok = CheckFaultEvaluator();

  // robot_config を読んだ結果そのもの (全ロボット)
  for (const std::string name : {"mimic_v2_5", "mimic_v2", "rsarm_v0", "fly_wheel"}) {
    const auto lines = DumpConfig(robot_config::LoadFromFile(
        (RepoRoot() / "robot_config" / (name + ".json")).string()));
    ok = (update ? WriteGolden(name + ".config", lines) : CompareGolden(name + ".config", lines)) && ok;
  }

  for (const std::string name : {"mimic_v2_5", "mimic_v2"}) {
    const auto config = robot_config::LoadFromFile(
        (RepoRoot() / "robot_config" / (name + ".json")).string());
    const auto lines = RunMimicScenario(config);
    ok = (update ? WriteGolden(name, lines) : CompareGolden(name, lines)) && ok;
    ok = CheckConfigValidation(config) && ok;
    ok = CheckStatus(config) && ok;
    ok = CheckRunEntry(config) && ok;
    ok = CheckGainCommand(config) && ok;
  }

  // fixed_motor_state 指定時の経路 (rsarm)。記録ではなく個別の確認
  ok = CheckArm(robot_config::LoadFromFile(
           (RepoRoot() / "robot_config" / "rsarm_v0.json").string())) && ok;

  if (!ok) {
    std::cerr << "FAILED\n";
    return 1;
  }
  std::cout << (update ? "golden updated\n" : "all scenarios passed\n");
  return 0;
}
