/**
 * rsarm_controller: RSARM の状態機械 + 補間 + TCP 直交空間テレオペ (RSARM 版の RCM)
 *
 *   foctive_robot_gui ──arm_command──▶ rsarm_controller ──motor_commands──▶ DCM / isaac_sim
 *                     ◀──arm_status───┘          ◀──motor_status──┘
 *   rsarm_web_input ──drive_command / home_command──▶ (RUN の run mode のみ有効)
 *   xr_input        ──tcp_command──▶                 (同上)
 *   rsarm_policy    ──policy_command──▶              (同上。学習した方策)
 *
 * motor_status 駆動 (デバイス側の周期 = 3 ms)。補間軌道は全てここで tick ごとに作る
 * (GUI は操作を送るだけ、モータ側のプロファイルにも任せない)。
 * 指令は全状態で PURE_IMPEDANCE (FOCTIVE msg_bit 8: pos / vel / FF トルク + kp/kd scale を
 * ファームがそのまま使う。kd 項の基準 = 軌道の速度)。
 *
 * 状態 (State, enum_def):
 *   OFF   : 全軸 OFF。起動直後と fault 検出時 (ArmStatus.error=1)
 *   STOP  : その場で保持。OFF から入ると実測位置・設定 scale、READY/RUN から入ると
 *           その時点の指令位置と指令 scale を引き継ぐ (位置も硬さも跳ねない)
 *   READY : STEP1 (STOP から) kp_scale 0.3 / kd_scale 0.1 で指令位置から initial_position へ
 *           interpolation_time [s] の最小ジャーク補間 (始点・終点で速度・加速度 0)。到達後は同じ scale で保持
 *           STEP2 (STEP1 完了後) 初期姿勢のまま kp/kd scale を既定値 (robot_config の軸ごとの
 *           kp_scale / kd_scale、無ければ 1.0 / 0.5) へ
 *           RSARM_READY_RAMP_TIME [s] で線形に変える。完了で初期姿勢遷移完了 (RUN 可、設定 scale = 既定値)
 *   RUN   : mode で中身が変わる (mode は RUN 以外で切替)
 *           run   : drive_command (速度積分) / tcp_command (XR クラッチ、絶対位置) /
 *                   policy_command (方策、1 周期後のゴール) で TCP ゴールを動かし、frame_ik (Pinocchio 減衰付き LS, 毎周期 1 反復) で関節目標にする。
 *                   home_command で現在の指令から initial_position へ interpolation_time で戻る
 *           debug : 軸ごとの目標 (SET_TARGET) へ最小ジャーク (5 次多項式) 軌道で移動。目標変更時は
 *                   現在の位置・速度・加速度から再計画するので途中で変えても連続。FF トルク付き
 *   kp/kd scale (軸ごと、0.1 刻み 0..2) は READY 完了後・STOP・RUN で変更可。READY STEP1 で既定値 (robot_config) に戻る
 *
 * 作業空間の安全 (run mode):
 *   - 球面クランプ: 肩 3 軸の交点 P からの距離 |goal−P| <= r_max (肘の伸び切り防止、
 *     r_max は URDF の実寸 L1/L2 と RSARM_ELBOW_MIN から余弦定理で算出)
 *   - z 床: goal.z >= RSARM_Z_MIN (テーブル天板 + 余裕)
 *   - drive_command が 300 ms 途絶したら速度 0 (dualsense 切断対策、stabilizer と同じ)
 *   - 肘キープアウト veto (config の keepout_boxes)
 * 共通: fault を見たら OFF (servo on で復帰可)。debug の目標は機械リミットにクランプ
 *
 * 環境変数:
 *   ROBOT_CONFIG           robot_config JSON (既定 robot_config/rsarm_v0.json)。model_urdf 必須
 *   RSARM_TCP_FRAME        目標フレーム名 (既定 "tcp")
 *   RSARM_MAX_VEL          TCP 速度スケール [m/s] (既定 0.25)
 *   (重力補償の倍率は環境変数ではなく robot_config の grav_scale が初期値、GUI から変更: ArmCommand op=12)
 *   RSARM_Y_MAX            TCP ゴールの y 上限 [m] (既定 0.1。支柱側へ行かせない)
 *   RSARM_Y_MIN            TCP ゴールの y 下限 [m] (既定 -0.25)
 *   RSARM_XR_OMEGA         XR 絶対指令をならす 2 次フィルタの角周波数 [rad/s] (既定 30 = 遅れ約 60 ms)
 *   RSARM_POLICY_DT        policy_command の周期 [s] (既定 0.02 = rsarm_policy の tick)
 *   RSARM_MAX_ACC          キーテレオペのゴール速度の加速度上限 [m/s²] (既定 0.5)
 *   RSARM_ELBOW_MIN        許容する肘の最伸展角 [rad] (既定 -0.35、0 = 伸び切り)
 *   RSARM_Z_MIN            TCP 高さの下限 [m] (既定 -0.265 = テーブル天板 -0.290 + 25 mm)
 *   RSARM_READY_RAMP_TIME  READY STEP2 の所要 [s] (既定 3.0)
 *   RSARM_DEBUG_MAX_VEL    debug 軌道のピーク速度上限 [rad/s] (既定 1.0、超えると所要時間を延長)
 *   RSARM_AUTO_RUN         1 = GUI 無しで起動時に SERVO_ON → STEP1 → STEP2 → RUN(run) を自動で進める
 *                          (arm_command を配線しない isaac 用 dataflow 向け)
 */
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include <Eigen/Core>

#include "dora-node-api.h"
#include "../../lib/robot_config.hpp"
#include "../../lib/dora_helpers.hpp"
#include "../../lib/frame_ik.hpp"
#include "../../lib/axis_data_format.hpp"
#include "../../lib/command_data_format.hpp"
#include "../../lib/sensor_data_format.hpp"
#include "../../lib/enum_def.hpp"

namespace {

constexpr const char* kInputMotorStatus = "motor_status";
constexpr const char* kInputDriveCommand = "drive_command";
constexpr const char* kInputTcpCommand = "tcp_command";    // XR クラッチテレオペ (絶対位置)
constexpr const char* kInputPolicyCommand = "policy_command";  // 方策 (1 周期後の TCP ゴール)
constexpr const char* kInputHomeCommand = "home_command";  // GUI の初期姿勢ボタン (再ホーミング)
constexpr const char* kInputArmCommand = "arm_command";    // foctive_robot_gui の操作 (ArmCommand)
constexpr const char* kOutputMotorCommands = "motor_commands";
constexpr const char* kOutputTcpState = "tcp_state";    // GUI 描画用 (約 100 Hz に間引き)
constexpr const char* kOutputArmStatus = "arm_status";  // foctive_robot_gui 表示用 (~20 Hz)

constexpr double kDriveTimeout = 0.3;   // [s] drive_command 途絶で速度 0
constexpr double kTcpCmdTimeout = 0.3;  // [s] tcp_command 途絶でクラッチ解放扱い
constexpr double kMaxStep = 0.05;       // [rad] IK 1 反復のステップ上限
constexpr double kElbowRelease = 0.005;  // [m] 肘がキープアウトからこれだけ離れたら「接触中」を解除
constexpr double kMaxGoalLag = 0.01;    // [m] ゴールが指令 TCP より先行できる距離 (関節リミットで届かない分を溜めない)
constexpr double kDtMax = 0.02;         // [s] dt クランプ (イベント欠落時の飛び防止)
constexpr double kReadyKp = 0.3;        // READY STEP1 の kp_scale
constexpr double kReadyKd = 0.1;        // READY STEP1 の kd_scale
constexpr double kScaleMax = 2.0;       // GUI から設定できる kp/kd scale の上限
constexpr double kGravScaleMax = 2.0;   // 同 重力補償の倍率の上限 (下限 0、0.01 刻み)
constexpr double kMinMoveTime = 0.2;    // [s] debug 軌道の最短所要
constexpr int kStatusDecim = 15;        // arm_status の間引き (motor_status 15 回に 1 回 ≈ 22 Hz)

// ArmCommand.op
enum ArmOp : uint8_t {
  kOpServoOff = 1, kOpServoOn = 2, kOpStop = 3, kOpReadyStep1 = 4, kOpReadyStep2 = 5,
  kOpRun = 6, kOpSetMode = 7, kOpSetGain = 8, kOpSetTarget = 9,
  kOpSinStart = 10, kOpSinStop = 11, kOpSetGravScale = 12,
};
enum Mode : uint8_t { kModeRun = 0, kModeDebug = 1, kModeSin = 2 };
enum ArmError : uint8_t { kErrNone = 0, kErrFault = 1, kErrRejected = 2 };

double EnvDouble(const char* name, double def) {
  const char* v = std::getenv(name);
  return v ? std::strtod(v, nullptr) : def;
}

std::string EnvString(const char* name, const char* def) {
  const char* v = std::getenv(name);
  return v ? v : def;
}

double NowSec() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

// (p0, v0, a0) → (p1, 0, 0) を T 秒で結ぶ 5 次多項式 (最小ジャーク)。
// 初期の速度・加速度を引き継げるので、移動中に目標を変えても指令が連続
struct Quintic {
  double c[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  double T = 0.0;
  double t = 0.0;
  bool active = false;

  void Plan(double p0, double v0, double a0, double p1, double dur) {
    const double h = p1 - p0;
    const double T2 = dur * dur, T3 = T2 * dur, T4 = T3 * dur, T5 = T4 * dur;
    c[0] = p0;
    c[1] = v0;
    c[2] = 0.5 * a0;
    c[3] = (20.0 * h - 12.0 * v0 * dur - 3.0 * a0 * T2) / (2.0 * T3);
    c[4] = (-30.0 * h + 16.0 * v0 * dur + 3.0 * a0 * T2) / (2.0 * T4);
    c[5] = (12.0 * h - 6.0 * v0 * dur - a0 * T2) / (2.0 * T5);
    T = dur;
    t = 0.0;
    active = true;
  }

  void Eval(double* p, double* v, double* a) const {
    const double s = std::min(t, T);
    *p = c[0] + s * (c[1] + s * (c[2] + s * (c[3] + s * (c[4] + s * c[5]))));
    *v = c[1] + s * (2.0 * c[2] + s * (3.0 * c[3] + s * (4.0 * c[4] + s * 5.0 * c[5])));
    *a = 2.0 * c[2] + s * (6.0 * c[3] + s * (12.0 * c[4] + s * 20.0 * c[5]));
  }
};

// 開始位置 p0 (速度 0) から p0 + amp の間を周期 T で往復するサイン波:
// p = p0 + amp/2 · (1 − cos(2πt/T))。停止は Quintic で p0 へ戻す
struct SinMotion {
  double p0 = 0.0, amp = 0.0, T = 1.0, t = 0.0;
  bool active = false;

  void Eval(double* p, double* v, double* a) const {
    const double w = 2.0 * M_PI / T;
    *p = p0 + 0.5 * amp * (1.0 - std::cos(w * t));
    *v = 0.5 * amp * w * std::sin(w * t);
    *a = 0.5 * amp * w * w * std::cos(w * t);
  }
};

double RoundScale(double v) {
  return std::round(std::clamp(v, 0.0, kScaleMax) * 10.0) / 10.0;
}

const char* StateName(State s) {
  switch (s) {
    case State::OFF:   return "OFF";
    case State::STOP:  return "STOP";
    case State::READY: return "READY";
    case State::RUN:   return "RUN";
  }
  return "?";
}

}  // namespace

int main() {
  auto node = init_dora_node();

  const auto config = robot_config::LoadFromFile(
      robot_config::ResolveConfigPath("robot_config/rsarm_v0.json"));
  const int n = static_cast<int>(config.axes.size());

  if (config.model_urdf.empty()) {
    std::cerr << "rsarm_controller: robot_config に model_urdf がありません" << std::endl;
    return 1;
  }
  if (n > 8) {
    std::cerr << "rsarm_controller: ArmStatus は 8 軸まで (config は " << n << " 軸)" << std::endl;
    return 1;
  }

  FrameIk::Config ik_cfg;
  ik_cfg.model_path = robot_config::ResolveRepoPath(config.model_urdf);
  ik_cfg.frame = EnvString("RSARM_TCP_FRAME", "tcp");
  for (const auto& axis : config.axes) ik_cfg.joints.push_back(axis.name);

  FrameIk ik;
  std::string err;
  if (!ik.Load(ik_cfg, &err)) {
    std::cerr << "rsarm_controller: frame_ik load failed: " << err << std::endl;
    return 1;
  }

  // IK を robot_config の機械リミット内に制限する (URDF のリミットは ±2π で実機のストッパーより
  // 広い。制限しないとテレオペの指令がストッパー角を超え、肘の保護もその仮想の姿勢で判定される)
  for (int i = 0; i < n; ++i) {
    ik.NarrowLimit(i, config.axes[i].mech_lim_min, config.axes[i].mech_lim_max);
  }

  const double max_vel = EnvDouble("RSARM_MAX_VEL", 0.25);
  // キーテレオペのゴール速度の加速度上限 [m/s²] (キーのオン・オフで速度を階段にしない)
  const double max_acc = EnvDouble("RSARM_MAX_ACC", 0.5);
  // XR の絶対指令をならす 2 次フィルタの角周波数 [rad/s] (大きいほど遅れが小さく、ならしが弱い)
  const double xr_omega = EnvDouble("RSARM_XR_OMEGA", 30.0);
  // policy_command の周期 [s]。方策の指令は「1 周期後に TCP ゴールがある位置」
  const double policy_dt = EnvDouble("RSARM_POLICY_DT", 0.02);
  const double elbow_min = EnvDouble("RSARM_ELBOW_MIN", -0.35);
  const double z_min = EnvDouble("RSARM_Z_MIN", -0.265);
  // TCP ゴールの y 上限 [m]。これより +y 側 (テーブルの支柱側) へ行くと肘が支柱のキープアウトに
  // 当たり、避けながら進んで肘の向きが変わってしまうので、TCP の指令側で手前に止める
  const double y_max = EnvDouble("RSARM_Y_MAX", 0.1);
  // TCP ゴールの y 下限 [m] (支柱と反対側)。上限と同じく面に沿って x / z へは動ける
  const double y_min = EnvDouble("RSARM_Y_MIN", -0.25);
  // キープアウト AABB のマージン (TCP 先端球 半径 ~15 mm + 余裕)
  const double keepout_margin = EnvDouble("RSARM_KEEPOUT_MARGIN", 0.02);
  // 肘構造物の半径 [m]。肘 (A400 原点) は FK で出る既知の点なので、
  // この半径で膨らませてキープアウト判定に加える (リンク胴体の近似保護)
  const double elbow_radius = EnvDouble("RSARM_ELBOW_RADIUS", 0.04);
  const double ready_ramp_time = EnvDouble("RSARM_READY_RAMP_TIME", 3.0);
  const double debug_max_vel = EnvDouble("RSARM_DEBUG_MAX_VEL", 1.0);
  const bool auto_run = EnvDouble("RSARM_AUTO_RUN", 0.0) != 0.0;

  // 作業空間の球: 肩 3 軸 (pitch@A100, roll@A200, yaw@A300) は 1 点 P で交わる球面肩
  // (P = (A100.x, A300.y, A100.z))。|tcp−P| は肘角だけの関数なので、肘を elbow_min 以上
  // 曲げておく条件は |goal−P| <= sqrt(L1² + L2² + 2 L1 L2 cos(elbow_min)) に等価
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero(n);
  Eigen::Vector3d a100, a300, a400;
  if (!ik.FramePosByName("A100", q0, &a100) || !ik.FramePosByName("A300", q0, &a300) ||
      !ik.FramePosByName("A400", q0, &a400)) {
    std::cerr << "rsarm_controller: URDF に A100/A300/A400 リンクが見つからない" << std::endl;
    return 1;
  }
  const Eigen::Vector3d P(a100.x(), a300.y(), a100.z());
  const double L1 = (a400 - P).norm();
  const double L2 = (ik.FramePos(q0) - a400).norm();
  const double r_max =
      std::sqrt(L1 * L1 + L2 * L2 + 2.0 * L1 * L2 * std::cos(elbow_min)) - 0.005;

  std::cout << "rsarm_controller: " << config.robot_name << " (" << n << " axes), tcp frame '"
            << ik_cfg.frame << "'\n  P = (" << P.x() << ", " << P.y() << ", " << P.z()
            << "), L1 = " << L1 << ", L2 = " << L2 << " → r_max = " << r_max
            << " m (elbow_min " << elbow_min << ")\n  max_vel = " << max_vel
            << " m/s, z_min = " << z_min << ", y = " << y_min << " .. " << y_max << ", READY " << config.interpolation_time
            << " s + " << ready_ramp_time << " s" << (auto_run ? ", AUTO_RUN" : "") << std::endl;

  // ---- 状態 ----
  State state = State::OFF;
  uint8_t mode = kModeRun;
  uint8_t error = kErrNone;
  int ready_stage = 0;          // 0 = READY 外, 1 = STEP1, 2 = STEP2
  bool step1_done = false;
  bool ready_done = false;
  double stage_t = 0.0;         // 現在の READY 段の経過 [s] (motor_status の dt で進める)
  bool auto_started = false;
  bool status_dirty = true;

  bool have_status = false;
  Eigen::VectorXd meas = Eigen::VectorXd::Zero(n);    // 最新の実測位置
  Eigen::VectorXd q_cmd = Eigen::VectorXd::Zero(n);   // 送信する位置指令
  Eigen::VectorXd v_cmd = Eigen::VectorXd::Zero(n);   // 同 速度 (軌道の微分。FOCTIVE は pos 指定時に不使用)
  Eigen::VectorXd a_cmd = Eigen::VectorXd::Zero(n);   // 同 加速度 (debug 軌道の再計画用)
  Eigen::VectorXd ready_start = Eigen::VectorXd::Zero(n);
  Eigen::VectorXd init_pos(n);
  for (int i = 0; i < n; ++i) init_pos[i] = config.axes[i].initial_position;
  // 既定 scale (robot_config の軸ごとの kp_scale / kd_scale): READY STEP2 の到達値、起動時の設定値
  std::vector<double> kp_def(n), kd_def(n);
  for (int i = 0; i < n; ++i) {
    kp_def[i] = RoundScale(config.axes[i].kp_scale);
    kd_def[i] = RoundScale(config.axes[i].kd_scale);
  }
  std::vector<double> kp_set = kp_def, kd_set = kd_def;    // 設定 scale
  std::vector<double> cmd_kp(n, 0.0), cmd_kd(n, 0.0);    // 送信中の scale
  std::vector<double> target(n, 0.0), torq_ff(n, 0.0);   // debug mode
  std::vector<Quintic> traj(n);
  // 重力補償: 指令位置でのモデルの重力トルク × grav_scale を FF トルクに足す (全状態)。
  // 初期値は robot_config の grav_scale (無ければ 0 = なし)、GUI から変更可
  double grav_scale =
      std::round(std::clamp(config.grav_scale, 0.0, kGravScaleMax) * 100.0) / 100.0;
  Eigen::VectorXd grav_torq = Eigen::VectorXd::Zero(n);
  std::vector<SinMotion> sins(n);   // debug-sin mode

  // run mode (テレオペ)
  bool homing = false;           // home_command による初期姿勢への再遷移 (traj の最小ジャーク)
  Eigen::Vector3d goal = Eigen::Vector3d::Zero();
  Eigen::Vector3d goal_vel = Eigen::Vector3d::Zero();   // ゴールの現在速度 [m/s] (加速度制限つき)
  Eigen::Vector3d goal_prev = Eigen::Vector3d::Zero();
  bool elbow_warned = false;
  bool elbow_contact = false;    // 肘がキープアウトに当たって止められた後、kElbowRelease 離れるまで true
  Eigen::Vector3d drive = Eigen::Vector3d::Zero();   // 正規化 -1..1
  double drive_rx_time = -1.0;
  // XR クラッチテレオペ: engaged の間は tcp_cmd がゴールを上書きする (drive より優先)
  Eigen::Vector3d tcp_cmd = Eigen::Vector3d::Zero();
  bool tcp_cmd_engaged = false;
  bool xr_prev = false;          // 前周期に XR 指令が有効だったか (離した瞬間の検出)
  double tcp_cmd_rx_time = -1.0;
  // 方策: engaged の間は policy_cmd へ向けてゴールを進める (XR の次に優先、drive より優先)
  Eigen::Vector3d policy_cmd = Eigen::Vector3d::Zero();
  bool policy_engaged = false;
  double policy_rx_time = -1.0;
  double last_status_time = -1.0;
  long status_count = 0;

  std::vector<AxisRef> cmds(n);
  auto send_all_off = [&]() {
    for (auto& c : cmds) { c = AxisRef{}; c.motor_state = MotorState::OFF; }
    ZeroCopySendStructArray(node, kOutputMotorCommands, cmds);
  };

  auto clamp_lim = [&](int i, double v) {
    return std::clamp(v, config.axes[i].mech_lim_min, config.axes[i].mech_lim_max);
  };

  // ---- 遷移 ----
  auto clear_ready = [&]() {
    ready_stage = 0;
    step1_done = false;
    ready_done = false;
  };
  auto enter_off = [&](uint8_t why) {
    if (state != State::OFF) std::cout << "rsarm_controller: -> OFF" << std::endl;
    state = State::OFF;
    clear_ready();
    homing = false;
    for (auto& sm : sins) sm.active = false;
    error = why;
    status_dirty = true;
  };
  auto enter_stop = [&]() {
    if (state == State::OFF) {
      q_cmd = meas;
      cmd_kp = kp_set;
      cmd_kd = kd_set;
    } else {
      // 指令位置で止め、送っていた scale も設定値として引き継ぐ (READY 途中の 0.3 等から跳ねない)
      kp_set = cmd_kp;
      kd_set = cmd_kd;
    }
    v_cmd.setZero();
    a_cmd.setZero();
    for (auto& tr : traj) tr.active = false;
    for (auto& sm : sins) sm.active = false;
    homing = false;
    state = State::STOP;
    clear_ready();
  };
  auto enter_ready1 = [&]() {
    ready_start = q_cmd;   // 指令は連続 (STOP の保持位置から)
    stage_t = 0.0;
    clear_ready();
    ready_stage = 1;
    kp_set = kp_def;
    kd_set = kd_def;
    state = State::READY;
  };
  auto enter_ready2 = [&]() {
    stage_t = 0.0;
    ready_stage = 2;
  };
  auto enter_run = [&]() {
    v_cmd.setZero();
    a_cmd.setZero();
    for (int i = 0; i < n; ++i) {
      target[i] = q_cmd[i];
      torq_ff[i] = 0.0;
      traj[i].active = false;
      sins[i].active = false;
    }
    // テレオペは今の指令姿勢から開始 (指令は跳ばない)。古い drive / XR 指令は捨てる
    goal = ik.FramePos(q_cmd);
    goal_prev = goal;
    goal_vel.setZero();
    homing = false;
    elbow_warned = false;
    elbow_contact = false;
    drive_rx_time = -1.0;
    tcp_cmd_rx_time = -1.0;
    tcp_cmd_engaged = false;
    policy_rx_time = -1.0;
    policy_engaged = false;
    state = State::RUN;
    std::cout << "rsarm_controller: RUN ("
              << (mode == kModeDebug ? "debug" : mode == kModeSin ? "debug-sin" : "run")
              << "), tcp = (" << goal.x() << ", " << goal.y() << ", " << goal.z() << ")"
              << std::endl;
  };

  auto handle_arm_command = [&](const ArmCommand& ac) {
    auto reject = [&](const char* why) {
      error = kErrRejected;
      status_dirty = true;
      std::cout << "rsarm_controller: 操作 op=" << int(ac.op) << " を拒否: " << why << std::endl;
    };
    auto axes_of = [&](uint8_t axis, std::vector<int>* out) {
      out->clear();
      if (axis == 255) { for (int i = 0; i < n; ++i) out->push_back(i); return true; }
      if (axis >= n) return false;
      out->push_back(axis);
      return true;
    };
    const State old = state;
    std::vector<int> ax;
    switch (ac.op) {
      case kOpServoOff:
        enter_off(kErrNone);
        send_all_off();   // 次の motor_status を待たずに即 OFF
        break;
      case kOpServoOn:
        if (state != State::OFF) return reject("SERVO_ON は OFF でのみ可");
        if (!have_status) return reject("motor_status 未受信");
        enter_stop();
        break;
      case kOpStop:
        if (state == State::OFF) return reject("STOP は OFF では不可");
        enter_stop();
        break;
      case kOpReadyStep1:
        if (state != State::STOP) return reject("READY STEP1 は STOP でのみ可");
        enter_ready1();
        break;
      case kOpReadyStep2:
        if (state != State::READY || ready_stage != 1 || !step1_done)
          return reject("READY STEP2 は STEP1 完了後のみ可");
        enter_ready2();
        break;
      case kOpRun:
        if (state != State::READY || !ready_done) return reject("RUN は READY STEP2 完了後のみ可");
        enter_run();
        break;
      case kOpSetMode:
        if (state == State::RUN) return reject("モード切替は RUN 以外で");
        mode = (ac.mode == kModeDebug || ac.mode == kModeSin) ? ac.mode : kModeRun;
        break;
      case kOpSetGain:
        if (!(ready_done || state == State::STOP || state == State::RUN))
          return reject("kp/kd scale は初期姿勢遷移の完了後に変更可");
        if (!axes_of(ac.axis, &ax)) return reject("軸番号が範囲外");
        for (int i : ax) {
          if (!std::isnan(ac.kp_scale)) kp_set[i] = RoundScale(ac.kp_scale);
          if (!std::isnan(ac.kd_scale)) kd_set[i] = RoundScale(ac.kd_scale);
        }
        break;
      case kOpSetTarget:
        if (state != State::RUN || mode != kModeDebug) return reject("目標指令は debug mode の RUN 中のみ");
        if (!axes_of(ac.axis, &ax)) return reject("軸番号が範囲外");
        for (int i : ax) {
          if (!std::isnan(ac.torq)) torq_ff[i] = ac.torq;
          if (std::isnan(ac.pos)) continue;
          target[i] = clamp_lim(i, ac.pos);
          // 所要時間: 指定値 (最短 kMinMoveTime)。最小ジャークのピーク速度 1.875·|Δ|/T が
          // 上限を超えるなら延長する
          double dur = std::max(std::isnan(ac.move_time) ? 0.0 : ac.move_time, kMinMoveTime);
          dur = std::max(dur, 1.875 * std::abs(target[i] - q_cmd[i]) / debug_max_vel);
          traj[i].Plan(q_cmd[i], v_cmd[i], a_cmd[i], target[i], dur);
          std::cout << "rsarm_controller: debug axis " << i << " → " << target[i] << " rad ("
                    << dur << " s)" << std::endl;
        }
        break;
      case kOpSetGravScale:
        if (std::isnan(ac.grav_scale)) break;
        if (ac.grav_scale < 0.0) return reject("重力補償の倍率に負は不可");
        grav_scale = std::round(std::min(ac.grav_scale, kGravScaleMax) * 100.0) / 100.0;
        std::cout << "rsarm_controller: 重力補償の倍率 = " << grav_scale << std::endl;
        break;
      case kOpSinStart: {
        if (state != State::RUN || mode != kModeSin) return reject("サイン波は debug-sin mode の RUN 中のみ");
        if (!axes_of(ac.axis, &ax)) return reject("軸番号が範囲外");
        if (std::isnan(ac.pos)) return reject("サイン波の端 pos が未指定");
        for (int i : ax) {
          if (sins[i].active || traj[i].active) return reject("その軸は動作中 (先に停止)");
        }
        for (int i : ax) {
          // 片側 = 今の指令位置、反対側 = 指定 pos (機械リミットにクランプ)。
          // 周期: 指定値 (最短 kMinMoveTime)。ピーク速度 π·|amp|/T が上限を超えるなら延長
          auto& sm = sins[i];
          sm.p0 = q_cmd[i];
          sm.amp = clamp_lim(i, ac.pos) - sm.p0;
          sm.T = std::max(std::isnan(ac.move_time) ? 0.0 : ac.move_time, kMinMoveTime);
          sm.T = std::max(sm.T, M_PI * std::abs(sm.amp) / debug_max_vel);
          sm.t = 0.0;
          sm.active = true;
          target[i] = sm.p0 + sm.amp;
          std::cout << "rsarm_controller: sin axis " << i << " " << sm.p0 << " ⇄ " << target[i]
                    << " rad (周期 " << sm.T << " s)" << std::endl;
        }
        break;
      }
      case kOpSinStop:
        if (!axes_of(ac.axis, &ax)) return reject("軸番号が範囲外");
        for (int i : ax) {
          auto& sm = sins[i];
          if (!sm.active) continue;
          // 今の位置・速度・加速度を引き継いで開始位置へ最小ジャークで戻す
          sm.active = false;
          double dur = std::max(0.5 * sm.T, kMinMoveTime);
          dur = std::max(dur, 1.875 * std::abs(sm.p0 - q_cmd[i]) / debug_max_vel);
          target[i] = sm.p0;
          traj[i].Plan(q_cmd[i], v_cmd[i], a_cmd[i], sm.p0, dur);
        }
        break;
      default:
        return reject("不明な op");
    }
    error = kErrNone;
    status_dirty = true;
    if (state != old) {
      std::cout << "rsarm_controller: " << StateName(old) << " -> " << StateName(state)
                << (state == State::READY ? (ready_stage == 1 ? " STEP1" : " STEP2") : "")
                << std::endl;
    }
  };

  auto send_arm_status = [&]() {
    std::vector<ArmStatus> st(1);
    auto& s = st[0];
    s.state = static_cast<uint8_t>(state);
    s.ready_stage = static_cast<uint8_t>(ready_stage);
    s.step1_done = step1_done ? 1 : 0;
    s.ready_done = ready_done ? 1 : 0;
    s.mode = mode;
    s.error = error;
    s.axis_count = static_cast<uint8_t>(n);
    s.grav_scale = grav_scale;
    s.sin_mask = 0;
    for (int i = 0; i < n; ++i) if (sins[i].active) s.sin_mask |= uint8_t(1u << i);
    const double dur = (ready_stage == 1) ? config.interpolation_time : ready_ramp_time;
    s.progress = (state == State::READY) ? std::min(stage_t / dur, 1.0) : 0.0;
    for (int i = 0; i < n; ++i) {
      s.cmd_pos[i] = q_cmd[i];
      s.cmd_kp[i] = cmd_kp[i];
      s.cmd_kd[i] = cmd_kd[i];
      s.kp_set[i] = kp_set[i];
      s.kd_set[i] = kd_set[i];
      s.target[i] = target[i];
      s.torq_ff[i] = torq_ff[i];
      s.grav_torq[i] = (state == State::OFF) ? 0.0 : grav_torq[i];
    }
    ZeroCopySendStructArray(node, kOutputArmStatus, st);
    status_dirty = false;
  };

  while (true) {
    auto event = node.events->next();
    const auto type = event_type(event);
    if (type == DoraEventType::Stop || type == DoraEventType::AllInputsClosed) {
      std::cout << "rsarm_controller: stopping -> all OFF" << std::endl;
      send_all_off();
      break;
    }
    if (type != DoraEventType::Input) continue;

    struct ArrowArray c_array;
    struct ArrowSchema c_schema;
    auto info = event_as_arrow_input_with_info(
        std::move(event),
        reinterpret_cast<uint8_t*>(&c_array),
        reinterpret_cast<uint8_t*>(&c_schema));
    const std::string id(info.id);

    auto import_result = arrow::ImportArray(&c_array, &c_schema);
    if (!import_result.ok()) continue;
    auto arr = std::static_pointer_cast<arrow::UInt8Array>(import_result.ValueOrDie());

    if (id == kInputArmCommand) {
      handle_arm_command(ZeroCopyReceiveStruct<ArmCommand>(arr));
      continue;
    }
    if (id == kInputDriveCommand) {
      const auto& dc = ZeroCopyReceiveStruct<DriveCommand>(arr);  // ReceiveValue はスカラ用 (C++20 の括弧集成体初期化で構造体にも通ってしまい、先頭バイト以外ゼロになる罠)
      // forward → +x, yaw → +y, height → +z (RSARM 用の読み替え)
      drive << std::clamp(dc.forward, -1.0, 1.0),
               std::clamp(dc.yaw, -1.0, 1.0),
               std::clamp(dc.height, -1.0, 1.0);
      drive_rx_time = NowSec();
      continue;
    }
    if (id == kInputTcpCommand) {
      const auto& tc = ZeroCopyReceiveStruct<TcpCommand>(arr);
      tcp_cmd << tc.x, tc.y, tc.z;
      tcp_cmd_engaged = tc.engaged != 0;
      tcp_cmd_rx_time = NowSec();
      continue;
    }
    if (id == kInputPolicyCommand) {
      const auto& pc = ZeroCopyReceiveStruct<TcpCommand>(arr);
      policy_cmd << pc.x, pc.y, pc.z;
      policy_engaged = pc.engaged != 0;
      policy_rx_time = NowSec();
      continue;
    }
    if (id == kInputHomeCommand) {
      // run mode の RUN 中のみ: 今の指令から initial_position へ戻る
      if (state == State::RUN && mode == kModeRun && !homing) {
        // 今の指令の位置・速度を引き継いで最小ジャークで戻る (READY STEP1 / debug と同じ形)
        for (int i = 0; i < n; ++i) {
          traj[i].Plan(q_cmd[i], v_cmd[i], 0.0, init_pos[i], config.interpolation_time);
        }
        goal_vel.setZero();
        homing = true;
        std::cout << "rsarm_controller: 初期姿勢へ再遷移 ("
                  << config.interpolation_time << " s)" << std::endl;
      }
      continue;
    }
    if (id != kInputMotorStatus) continue;

    const auto acts = ReceiveStructArray<AxisAct>(arr, n);
    const double now = NowSec();
    const double dt = std::clamp(
        (last_status_time > 0.0) ? now - last_status_time : 0.0, 0.0, kDtMax);
    last_status_time = now;
    for (int i = 0; i < n; ++i) meas[i] = acts[i].position;
    have_status = true;
    ++status_count;

    for (const auto& act : acts) {
      if (act.fault != 0 && state != State::OFF) {
        std::cerr << "rsarm_controller: fault=" << int(act.fault) << " -> all OFF" << std::endl;
        enter_off(kErrFault);
        break;
      }
    }

    // GUI 無し運用 (isaac): 起動時だけ自動で RUN まで進める
    if (auto_run && !auto_started && state == State::OFF) {
      handle_arm_command(ArmCommand{kOpServoOn});
      handle_arm_command(ArmCommand{kOpReadyStep1});
      auto_started = true;
    }
    if (auto_run && state == State::READY) {
      if (ready_stage == 1 && step1_done) handle_arm_command(ArmCommand{kOpReadyStep2});
      else if (ready_done) handle_arm_command(ArmCommand{kOpRun});
    }

    std::vector<double> torq(n, 0.0);
    switch (state) {
      case State::OFF:
        cmd_kp.assign(n, 0.0);
        cmd_kd.assign(n, 0.0);
        q_cmd = meas;   // 表示用 (OFF 中は送らない)
        break;

      case State::STOP:
        // q_cmd / cmd_kp はそのまま保持 (設定 scale を GUI で変えたら反映)
        cmd_kp = kp_set;
        cmd_kd = kd_set;
        break;

      case State::READY: {
        stage_t += dt;
        if (ready_stage == 1) {
          // STEP1: 低ゲインで初期姿勢へ最小ジャーク補間 (始点・終点で速度・加速度 0)。
          // 到達後は STEP2 が来るまで同じ scale で保持
          const double T1 = config.interpolation_time;
          const double s = std::min(stage_t / T1, 1.0);
          const double shape = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
          const double dshape = 30.0 * s * s * (1.0 - s) * (1.0 - s) / T1;
          q_cmd = ready_start + (init_pos - ready_start) * shape;
          v_cmd = (init_pos - ready_start) * dshape;
          cmd_kp.assign(n, kReadyKp);
          cmd_kd.assign(n, kReadyKd);
          if (s >= 1.0 && !step1_done) {
            step1_done = true;
            status_dirty = true;
            std::cout << "rsarm_controller: READY STEP1 完了 (初期姿勢到達)" << std::endl;
          }
        } else if (!ready_done) {
          // STEP2: 初期姿勢のまま scale を既定値 (robot_config の kp_scale / kd_scale) へ
          const double s = std::min(stage_t / ready_ramp_time, 1.0);
          q_cmd = init_pos;
          v_cmd.setZero();
          for (int i = 0; i < n; ++i) {
            cmd_kp[i] = kReadyKp + (kp_def[i] - kReadyKp) * s;
            cmd_kd[i] = kReadyKd + (kd_def[i] - kReadyKd) * s;
          }
          if (s >= 1.0) {
            ready_done = true;
            kp_set = kp_def;
            kd_set = kd_def;
            status_dirty = true;
            std::cout << "rsarm_controller: READY STEP2 完了 (初期姿勢遷移完了)" << std::endl;
          }
        } else {
          q_cmd = init_pos;
          v_cmd.setZero();
          cmd_kp = kp_set;
          cmd_kd = kd_set;
        }
        break;
      }

      case State::RUN:
        cmd_kp = kp_set;
        cmd_kd = kd_set;
        if (mode != kModeRun) {
          // debug: 目標への最小ジャーク軌道 / debug-sin: サイン波 (停止時は最小ジャークで戻る)
          for (int i = 0; i < n; ++i) {
            if (sins[i].active) {
              sins[i].t += dt;
              sins[i].Eval(&q_cmd[i], &v_cmd[i], &a_cmd[i]);
            } else if (traj[i].active) {
              traj[i].t += dt;
              traj[i].Eval(&q_cmd[i], &v_cmd[i], &a_cmd[i]);
              if (traj[i].t >= traj[i].T) {
                traj[i].active = false;
                q_cmd[i] = target[i];
                v_cmd[i] = 0.0;
                a_cmd[i] = 0.0;
              }
            }
            torq[i] = torq_ff[i];
          }
          break;
        }

        if (homing) {
          // 初期位置への最小ジャーク軌道 (teleop 指令は無視。クランプ類も初期位置が安全前提で不使用)
          bool done = true;
          for (int i = 0; i < n; ++i) {
            traj[i].t += dt;
            traj[i].Eval(&q_cmd[i], &v_cmd[i], &a_cmd[i]);
            if (traj[i].t < traj[i].T) done = false;
          }
          if (done) {
            homing = false;
            q_cmd = init_pos;
            v_cmd.setZero();
            a_cmd.setZero();
            for (auto& tr : traj) tr.active = false;
            goal = ik.FramePos(q_cmd);
            goal_prev = goal;
            std::cout << "rsarm_controller: 初期位置到達, tcp = (" << goal.x() << ", "
                      << goal.y() << ", " << goal.z() << ") — teleop 有効" << std::endl;
          }
          break;
        }

        {
          // ゴール更新: XR クラッチ係合中は絶対位置指令が優先、それ以外は drive の速度積分。
          // どちらの経路でも後段のクランプ (z 床・断面円・肘 veto) は同じに通る
          const Eigen::Vector3d goal_start = goal;
          const bool xr_active = tcp_cmd_engaged &&
              tcp_cmd_rx_time > 0.0 && now - tcp_cmd_rx_time < kTcpCmdTimeout;
          const bool policy_active = !xr_active && policy_engaged &&
              policy_rx_time > 0.0 && now - policy_rx_time < kTcpCmdTimeout;
          // XR のクラッチを離したら (方策が止まったら) その場で止める (デッドマン。速度を持ち越して惰行させない)
          if (xr_prev && !(xr_active || policy_active)) goal_vel.setZero();
          xr_prev = xr_active || policy_active;
          if (policy_active) {
            // 方策の指令 = 1 周期 (policy_dt) 後のゴール。受信から policy_dt 後に着くよう等速で進める
            // (周期の間の補間はここで行う。デモのゴールは XR のフィルタを通った後の値なので、
            // 方策の出力を XR と同じフィルタに通すと二重に遅れる)。速度は max_vel で制限
            const double remain = policy_rx_time + policy_dt - now;
            goal_vel = (policy_cmd - goal) / std::max({remain, dt, 1e-3});
            if (const double v = goal_vel.norm(); v > max_vel) goal_vel *= max_vel / v;
            goal += goal_vel * dt;
          } else if (xr_active) {
            // XR の絶対指令は 60 Hz 程度でしか更新されない。そのまま追うと 3 ms の制御周期では
            // 「1 周期で跳んで数周期止まる」階段になり、速度指令 (kd 項の基準) が毎回跳ねる。
            // 臨界減衰の 2 次フィルタでゴールを指令へ寄せ、速度を連続にする (遅れ ≈ 2/ω)。
            // 速度は max_vel で制限 (係合直後の不連続・通信飛び対策)
            goal_vel += (xr_omega * xr_omega * (tcp_cmd - goal) - 2.0 * xr_omega * goal_vel) * dt;
            if (const double v = goal_vel.norm(); v > max_vel) goal_vel *= max_vel / v;
            goal += goal_vel * dt;
          } else {
            // drive の staleness → 目標速度 0。ゴール速度は max_acc で目標速度へ寄せる
            // (キーのオン・オフで速度を階段にしない = 台形の速度プロファイル)
            const Eigen::Vector3d v_des =
                (drive_rx_time > 0.0 && now - drive_rx_time < kDriveTimeout)
                    ? Eigen::Vector3d(drive * max_vel) : Eigen::Vector3d::Zero();
            Eigen::Vector3d dv = v_des - goal_vel;
            const double dv_lim = max_acc * dt;
            if (const double dv_norm = dv.norm(); dv_norm > dv_lim) dv *= dv_lim / dv_norm;
            goal_vel += dv;
            goal += goal_vel * dt;
          }

          // 作業空間クランプ。z は独立にクランプ (床は滑ってよい)。到達球の端では滑らせない:
          // この周期の移動ベクトルを、向きを変えずに球面に当たる所で打ち切る (端で外向きに
          // 押し続けても止まるだけ)。射影すると接線方向に滑り、戻ったときに同じ TCP 位置でも
          // 関節 (yaw) の角度が変わってしまう (4 軸の冗長性ぶん、IK の解は経路に依存する)
          const double moved_pre = (goal - goal_start).norm();   // クランプ前にこの周期で進めた量
          goal.z() = std::clamp(goal.z(), z_min, P.z() + r_max - 0.02);
          // y 上限 = 支柱側へ行かせない、y 下限 = 反対側の端 (どちらも面に沿って x / z へは動ける)
          goal.y() = std::clamp(goal.y(), y_min, y_max);
          {
            const double r_lim = r_max * (1.0 - 1e-9);
            const Eigen::Vector3d s0 = goal_start - P;
            const Eigen::Vector3d d = goal - goal_start;
            const double a = d.squaredNorm();
            // 始点が球面上 (前の周期に打ち切った位置。丸め誤差で僅かに外のこともある) でも同じ式で
            // 解ける: 外向きなら t ≈ 0 (動かない)、内向きなら t = 1 (そのまま進む)
            if (a > 0.0 && (goal - P).norm() > r_lim && s0.norm() <= r_max * (1.0 + 1e-6)) {
              // |s0 + t d| = r_lim の大きい方の根 t を 0..1 にクランプ
              const double b = 2.0 * s0.dot(d);
              const double c = s0.squaredNorm() - r_lim * r_lim;
              const double t = std::clamp(
                  (-b + std::sqrt(std::max(b * b - 4.0 * a * c, 0.0))) / (2.0 * a), 0.0, 1.0);
              goal = goal_start + t * d;
            }
          }
          // 保険: 始点が既に球の外 (RUN 開始時など) のときだけ、その z での断面円へ射影する
          const double dz = goal.z() - P.z();
          const double r_xy = std::sqrt(std::max(r_max * r_max - dz * dz, 1e-6));
          Eigen::Vector2d dxy(goal.x() - P.x(), goal.y() - P.y());
          if (const double dist = dxy.norm(); dist > r_xy) {
            dxy *= r_xy / dist;
            goal.x() = P.x() + dxy.x();
            goal.y() = P.y() + dxy.y();
          }

          // キープアウト直方体 (config の keepout_boxes) は肘の保護専用 — TCP 自体は
          // 作業対象に近づく必要があるため制限しない (到達球 + z 床のみ)
          auto inside_box = [&](const Eigen::Vector3d& pt, double inflate) {
            for (const auto& box : config.keepout_boxes) {
              bool inside = true;
              for (int a = 0; a < 3; ++a) {
                const double half = box.size[a] / 2.0 + inflate;
                if (std::abs(pt[a] - box.center[a]) >= half) { inside = false; break; }
              }
              if (inside) return true;
            }
            return false;
          };
          // 膨らませたキープアウトの外側までの距離 [m] (中なら 0。箱が無ければ十分大きい値)
          auto box_clearance = [&](const Eigen::Vector3d& pt, double inflate) {
            double best = 1e9;
            for (const auto& box : config.keepout_boxes) {
              Eigen::Vector3d out = Eigen::Vector3d::Zero();
              for (int a = 0; a < 3; ++a) {
                out[a] = std::max(std::abs(pt[a] - box.center[a]) - (box.size[a] / 2.0 + inflate), 0.0);
              }
              best = std::min(best, out.norm());
            }
            return best;
          };
          // 肘 veto: IK ステップを仮実行し、肘 (A400 原点) が肘半径ぶん膨らませた
          // キープアウトに入るならステップごと棄却する (凍結)。
          // 肘は肩中心から距離 L1 の球面上を動く既知の点なので FK 1 回で判定できる。
          // 一度当たったら (elbow_contact)、肘が kElbowRelease 離れるまでは「肘が箱から離れる
          // ステップ」だけ通す — 箱の面に沿って肘を滑らせない。滑らせると TCP は進めるが、
          // 腕の余り 1 自由度 (肘の向き) が変わったまま戻ってくる
          const double elbow_inflate = keepout_margin + elbow_radius;
          Eigen::VectorXd q_try = q_cmd;
          ik.Step(goal, q_try, kMaxStep);
          Eigen::Vector3d elbow;
          bool veto = false;
          if (ik.FramePosByName("A400", q_try, &elbow)) {
            if (inside_box(elbow, elbow_inflate)) {
              veto = true;
              elbow_contact = true;
            } else if (elbow_contact) {
              Eigen::Vector3d elbow_now;
              ik.FramePosByName("A400", q_cmd, &elbow_now);
              const double c_now = box_clearance(elbow_now, elbow_inflate);
              if (c_now > kElbowRelease) elbow_contact = false;
              else if (box_clearance(elbow, elbow_inflate) <= c_now + 1e-9) veto = true;
            }
          }
          if (veto) {
            // ゴールを「今の指令姿勢の TCP」へ戻す。前周期のゴールへ戻すだけだと、ゴールが
            // 指令 TCP より先行している分 (IK の追従遅れ・関節リミット) が残り、その残差だけで
            // 毎周期 肘が箱へ向かうステップになって、戻りのキーを押しても永久に棄却される
            goal = ik.FramePos(q_cmd);
            goal_prev = goal;
            goal_vel.setZero();
            v_cmd.setZero();
            if (!elbow_warned) {
              elbow_warned = true;
              std::cout << "rsarm_controller: 肘がキープアウトに接近 — その方向の移動を凍結" << std::endl;
            }
          } else {
            // kd 項の基準 = 指令位置の時間微分 (debug / READY と同じく軌道の速度を送る)。
            // ゴール速度はクランプ後に実際に進んだ分へ合わせる (壁に当たった分を溜めない)
            if (dt > 1e-4) {
              v_cmd = (q_try - q_cmd) / dt;
              // クランプは速度を減らすだけ: クランプがゴールを押し戻した分 (RUN 開始時に
              // 初期姿勢の TCP が z 床より僅かに下、など) を速度として拾わない
              Eigen::Vector3d moved = goal - goal_start;
              if (const double m = moved.norm(); m > moved_pre) moved *= moved_pre / std::max(m, 1e-12);
              goal_vel = moved / dt;
            } else {
              v_cmd.setZero();
            }
            a_cmd.setZero();
            q_cmd = q_try;
            // 関節リミットで TCP がゴールに届かないとき、ゴールだけが先へ進むのを防ぐ
            // (溜まると、戻りのキーを押してもしばらく動かない)
            {
              const Eigen::Vector3d tcp_now = ik.FramePos(q_cmd);
              const Eigen::Vector3d lag = goal - tcp_now;
              if (const double l = lag.norm(); l > kMaxGoalLag) {
                goal = tcp_now + lag * (kMaxGoalLag / l);
                goal_vel.setZero();
              }
            }
            goal_prev = goal;
            elbow_warned = false;
          }
        }
        break;
    }

    if (state == State::OFF) {
      send_all_off();
    } else {
      // 重力補償: 指令位置で姿勢を保つのに要るトルク (URDF の質量から) × 倍率。
      // 指令位置で計算するので純粋なフィードフォワード (実測のノイズが乗らない)
      if (grav_scale > 0.0) grav_torq = grav_scale * ik.GravityTorque(q_cmd);
      else grav_torq.setZero();
      for (int i = 0; i < n; ++i) {
        const auto& ax = config.axes[i];
        cmds[i] = AxisRef{};
        cmds[i].motor_state = MotorState::PURE_IMPEDANCE;
        cmds[i].ref_val = q_cmd[i];
        cmds[i].ref_val_1 = v_cmd[i];
        cmds[i].ref_val_2 = torq[i] + grav_torq[i];
        cmds[i].kp_scale = cmd_kp[i];
        cmds[i].kv_scale = cmd_kd[i];
        // 補間はこのノードが持つ: PURE_IMPEDANCE (FOCTIVE msg_bit 8) はモータ側のプロファイルを
        // 通さず、pos を kp 項・vel (軌道の速度) を kd 項の基準にそのまま使う
        cmds[i].velocity_limit = ax.velocity_limit;
        cmds[i].torque_limit = ax.torque_limit;
      }
      ZeroCopySendStructArray(node, kOutputMotorCommands, cmds);
    }

    if (status_dirty || status_count % kStatusDecim == 0) send_arm_status();

    // GUI 用の TCP 状態 (毎5ステータス ≈ 67-100 Hz。幾何の正本はこのノード)
    if (state == State::RUN && mode == kModeRun && status_count % 5 == 0) {
      const Eigen::Vector3d tcp = ik.FramePos(q_cmd);
      std::vector<TcpState> ts(1);
      ts[0].timestamp = now;
      ts[0].x = tcp.x(); ts[0].y = tcp.y(); ts[0].z = tcp.z();
      ts[0].goal_x = goal.x(); ts[0].goal_y = goal.y(); ts[0].goal_z = goal.z();
      ts[0].center_x = P.x(); ts[0].center_y = P.y(); ts[0].center_z = P.z();
      ts[0].r_max = r_max;
      ZeroCopySendStructArray(node, kOutputTcpState, ts);
    }

    if (state == State::RUN && mode == kModeRun && status_count % 2000 == 0) {
      const Eigen::Vector3d tcp = ik.FramePos(q_cmd);
      std::cout << "tcp cmd (" << tcp.x() << ", " << tcp.y() << ", " << tcp.z()
                << ") goal (" << goal.x() << ", " << goal.y() << ", " << goal.z() << ")"
                << std::endl;
    }
  }
  return 0;
}
