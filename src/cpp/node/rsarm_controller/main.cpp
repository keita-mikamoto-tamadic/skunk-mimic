/**
 * rsarm_controller: RSARM の TCP 直交空間テレオペ制御 (frame_ik、RCM バイパス)
 *
 *   dualsense_input ──drive_command──▶ rsarm_controller ──motor_commands──▶ DCM / isaac_sim
 *   DCM / isaac_sim ──motor_status──┘
 *
 * motor_status 駆動 (デバイス側の周期)。drive_command (DriveCommand, 正規化 -1..1) を
 *   forward → TCP +x [m/s], yaw → TCP +y [m/s], height → TCP +z [m/s]
 * と読み替えて TCP 目標を積分し、frame_ik (Pinocchio 減衰付き LS, 毎周期 1 反復) で
 * 関節目標にして POSITION 指令を送る。デバイス側は同一指令で差し替え可能:
 *   - 実機:  device_control_manager (rsarm_v0.json, FOCTIVE/can0)
 *   - シム:  docker_isaaclab の view_rsarm.py --bridge dora (dora_bridge, node id isaac_sim)
 *
 * 作業空間の安全:
 *   - 球面クランプ: 肩 3 軸の交点 P からの距離 |goal−P| <= r_max (肘の伸び切り防止、
 *     r_max は URDF の実寸 L1/L2 と RSARM_ELBOW_MIN から余弦定理で算出)。
 *     目標はこのノードが完全に所有するので単純な射影で済む (IK 側に先行ゴールは無い)
 *   - z 床: goal.z >= RSARM_Z_MIN (テーブル天板 + 余裕)
 *   - drive_command が 300 ms 途絶したら速度 0 (dualsense 切断対策、stabilizer と同じ)
 *   - fault を見たら全軸 OFF に落として以後保持 (再起動で復帰)
 *
 * 環境変数:
 *   ROBOT_CONFIG       robot_config JSON (既定 robot_config/rsarm_v0.json)。model_urdf 必須
 *   RSARM_TCP_FRAME    目標フレーム名 (既定 "tcp")
 *   RSARM_MAX_VEL      TCP 速度スケール [m/s] (既定 0.25)
 *   RSARM_ELBOW_MIN    許容する肘の最伸展角 [rad] (既定 -0.35、0 = 伸び切り)
 *   RSARM_Z_MIN        TCP 高さの下限 [m] (既定 -0.265 = テーブル天板 -0.290 + 25 mm)
 */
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
constexpr const char* kInputHomeCommand = "home_command";  // GUI の初期姿勢ボタン (再ホーミング)
constexpr const char* kOutputMotorCommands = "motor_commands";
constexpr const char* kOutputTcpState = "tcp_state";  // GUI 描画用 (約 100 Hz に間引き)

constexpr double kDriveTimeout = 0.3;   // [s] drive_command 途絶で速度 0
constexpr double kTcpCmdTimeout = 0.3;  // [s] tcp_command 途絶でクラッチ解放扱い
constexpr double kMaxStep = 0.05;       // [rad] IK 1 反復のステップ上限
constexpr double kDtMax = 0.02;         // [s] dt クランプ (イベント欠落時の飛び防止)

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

  const double max_vel = EnvDouble("RSARM_MAX_VEL", 0.25);
  const double elbow_min = EnvDouble("RSARM_ELBOW_MIN", -0.35);
  const double z_min = EnvDouble("RSARM_Z_MIN", -0.265);
  // キープアウト AABB のマージン (TCP 先端球 半径 ~15 mm + 余裕)
  const double keepout_margin = EnvDouble("RSARM_KEEPOUT_MARGIN", 0.02);
  // 肘構造物の半径 [m]。肘 (A400 原点) は FK で出る既知の点なので、
  // この半径で膨らませてキープアウト判定に加える (リンク胴体の近似保護)
  const double elbow_radius = EnvDouble("RSARM_ELBOW_RADIUS", 0.04);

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
            << " m/s, z_min = " << z_min << std::endl;

  // 状態
  bool engaged = false;          // 最初の motor_status で実測から初期化したか
  // 初期位置遷移 (mimic RCM の READY と同じ): servo on 時の実測を開始点に、
  // config.initial_position へ interpolation_time [s] かけて線形補間する
  bool homing = false;
  double home_progress = 0.0;
  Eigen::VectorXd q_home_start = Eigen::VectorXd::Zero(n);
  bool faulted = false;          // fault を見たら OFF を保持
  Eigen::VectorXd q_cmd = Eigen::VectorXd::Zero(n);
  Eigen::Vector3d goal = Eigen::Vector3d::Zero();
  Eigen::Vector3d goal_prev = Eigen::Vector3d::Zero();
  bool elbow_warned = false;
  Eigen::Vector3d drive = Eigen::Vector3d::Zero();   // 正規化 -1..1
  double drive_rx_time = -1.0;
  // XR クラッチテレオペ: engaged の間は tcp_cmd がゴールを上書きする (drive より優先)
  Eigen::Vector3d tcp_cmd = Eigen::Vector3d::Zero();
  bool tcp_cmd_engaged = false;
  double tcp_cmd_rx_time = -1.0;
  double last_status_time = -1.0;
  long status_count = 0;

  std::vector<AxisRef> cmds(n);
  auto send_all_off = [&]() {
    for (auto& c : cmds) { c = AxisRef{}; c.motor_state = MotorState::OFF; }
    ZeroCopySendStructArray(node, kOutputMotorCommands, cmds);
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
    if (id == kInputHomeCommand) {
      // どの姿勢からでも servo on 時と同じ補間で initial_position へ戻る
      if (engaged && !homing && !faulted) {
        q_home_start = q_cmd;
        home_progress = 0.0;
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

    for (const auto& act : acts) {
      if (act.fault != 0 && !faulted) {
        faulted = true;
        std::cerr << "rsarm_controller: fault=" << int(act.fault) << " -> all OFF (要再起動)"
                  << std::endl;
      }
    }
    if (faulted) { send_all_off(); continue; }

    if (!engaged) {
      // servo on: 実測角から開始 (跳ばない)。どの姿勢にいても、まず初期位置へ
      // interpolation_time かけて遷移する (mimic RCM READY と同じ手順)
      for (int i = 0; i < n; ++i) q_cmd[i] = acts[i].position;
      q_home_start = q_cmd;
      home_progress = 0.0;
      homing = true;
      engaged = true;
      const Eigen::Vector3d tcp0 = ik.FramePos(q_cmd);
      std::cout << "rsarm_controller: servo on at tcp = (" << tcp0.x() << ", " << tcp0.y()
                << ", " << tcp0.z() << ") — initial_position へ "
                << config.interpolation_time << " s で遷移" << std::endl;
    }

    if (homing) {
      // 初期位置への線形補間 (teleop 指令は無視。クランプ類も初期位置が安全前提で不使用)
      home_progress = std::min(home_progress + dt / config.interpolation_time, 1.0);
      for (int i = 0; i < n; ++i) {
        q_cmd[i] = q_home_start[i]
            + (config.axes[i].initial_position - q_home_start[i]) * home_progress;
      }
      if (home_progress >= 1.0) {
        homing = false;
        goal = ik.FramePos(q_cmd);
        goal_prev = goal;
        std::cout << "rsarm_controller: 初期位置到達, tcp = (" << goal.x() << ", "
                  << goal.y() << ", " << goal.z() << ") — teleop 有効" << std::endl;
      }
      for (int i = 0; i < n; ++i) {
        cmds[i] = AxisRef{};
        cmds[i].motor_state = MotorState::POSITION;
        cmds[i].ref_val = q_cmd[i];
        cmds[i].kp_scale = 1.0;
        cmds[i].kv_scale = 1.0;
      }
      ZeroCopySendStructArray(node, kOutputMotorCommands, cmds);
      ++status_count;
      continue;
    }

    // ゴール更新: XR クラッチ係合中は絶対位置指令が優先、それ以外は drive の速度積分。
    // どちらの経路でも後段のクランプ (z 床・断面円・肘 veto) は同じに通る
    const bool xr_active = tcp_cmd_engaged &&
        tcp_cmd_rx_time > 0.0 && now - tcp_cmd_rx_time < kTcpCmdTimeout;
    if (xr_active) {
      // 絶対指令へも max_vel でレート制限 (係合直後の不連続・通信飛び対策)
      Eigen::Vector3d step = tcp_cmd - goal;
      const double norm = step.norm();
      const double lim = max_vel * dt;
      if (norm > lim) step *= lim / norm;
      goal += step;
    } else {
      // drive の staleness → 速度 0
      const Eigen::Vector3d v =
          (drive_rx_time > 0.0 && now - drive_rx_time < kDriveTimeout)
              ? Eigen::Vector3d(drive * max_vel) : Eigen::Vector3d::Zero();
      goal += v * dt;
    }


    // 作業空間クランプ: z は独立にクランプし、xy は「その z での球の断面円」に射影する。
    // 球への 3D 射影だと境界で押し続けたとき接線方向 (上向き) に滑って z が勝手に
    // 上がる (実測で確認) — z をキー以外で動かさないため円方式にする
    goal.z() = std::clamp(goal.z(), z_min, P.z() + r_max - 0.02);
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
    auto inside_box = [&](const Eigen::Vector3d& pt, double inflate,
                          int* axis_out, double* pen_out, double* dir_out) {
      for (const auto& box : config.keepout_boxes) {
        double pen = 1e9;
        int axis = -1;
        double dir = 1.0;
        bool inside = true;
        for (int a = 0; a < 3; ++a) {
          const double half = box.size[a] / 2.0 + inflate;
          const double rel = pt[a] - box.center[a];
          const double p_out = half - std::abs(rel);   // >0 なら内側
          if (p_out <= 0.0) { inside = false; break; }
          if (p_out < pen) { pen = p_out; axis = a; dir = (rel >= 0.0) ? 1.0 : -1.0; }
        }
        if (inside) {
          if (axis_out) { *axis_out = axis; *pen_out = pen; *dir_out = dir; }
          return true;
        }
      }
      return false;
    };
    // 肘 veto: IK ステップを仮実行し、肘 (A400 原点) が肘半径ぶん膨らませた
    // キープアウトに入るならステップごと棄却してゴールも巻き戻す (凍結)。
    // 肘は肩中心から距離 L1 の球面上を動く既知の点なので FK 1 回で判定できる
    const Eigen::Vector3d goal_before = goal;
    Eigen::VectorXd q_try = q_cmd;
    ik.Step(goal, q_try, kMaxStep);
    Eigen::Vector3d elbow;
    if (ik.FramePosByName("A400", q_try, &elbow) &&
        inside_box(elbow, keepout_margin + elbow_radius, nullptr, nullptr, nullptr)) {
      goal = goal_prev;   // ゴールを前周期へ戻す (押し続けても進まない)
      if (!elbow_warned) {
        elbow_warned = true;
        std::cout << "rsarm_controller: 肘がキープアウトに接近 — その方向の移動を凍結" << std::endl;
      }
    } else {
      q_cmd = q_try;
      goal_prev = goal_before;
      elbow_warned = false;
    }

    for (int i = 0; i < n; ++i) {
      cmds[i] = AxisRef{};
      cmds[i].motor_state = MotorState::POSITION;
      cmds[i].ref_val = q_cmd[i];
      cmds[i].kp_scale = 1.0;
      cmds[i].kv_scale = 1.0;
    }
    ZeroCopySendStructArray(node, kOutputMotorCommands, cmds);

    // GUI 用の TCP 状態 (毎5ステータス ≈ 67-100 Hz。幾何の正本はこのノード)
    if (status_count % 5 == 0) {
      const Eigen::Vector3d tcp = ik.FramePos(q_cmd);
      std::vector<TcpState> ts(1);
      ts[0].timestamp = now;
      ts[0].x = tcp.x(); ts[0].y = tcp.y(); ts[0].z = tcp.z();
      ts[0].goal_x = goal.x(); ts[0].goal_y = goal.y(); ts[0].goal_z = goal.z();
      ts[0].center_x = P.x(); ts[0].center_y = P.y(); ts[0].center_z = P.z();
      ts[0].r_max = r_max;
      ZeroCopySendStructArray(node, kOutputTcpState, ts);
    }

    if (++status_count % 2000 == 0) {
      const Eigen::Vector3d tcp = ik.FramePos(q_cmd);
      std::cout << "tcp cmd (" << tcp.x() << ", " << tcp.y() << ", " << tcp.z()
                << ") goal (" << goal.x() << ", " << goal.y() << ", " << goal.z() << ")"
                << std::endl;
    }
  }
  return 0;
}
