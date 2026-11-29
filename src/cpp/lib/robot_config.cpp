#include "robot_config.hpp"

#include "vendor/nlohmann/json.hpp"
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <set>
#include <stdexcept>

namespace robot_config {
namespace {
  double ParseDouble(const nlohmann::json& j) {
    if (j.is_string()) {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return j.get<double>();
  }
} // anonymous namespace

RobotConfig Parse(const std::string& json_str) {
  auto j = nlohmann::json::parse(json_str);
  
  RobotConfig config;
  config.robot_name = j.at("robot_name").get<std::string>();
  config.axis_count = j.at("axis_count").get<int>();
  config.interpolation_time = j.at("interpolation_time").get<double>();
  config.grav_scale = j.value("grav_scale", 0.0);
  config.transport = j.value("transport", "socketcan");
  config.protocol = j.value("protocol", "moteus");
  config.controller = j.value("controller", "angle_pid");
  if (j.contains("rcm_motor_state")) {
    const auto state_name = j.at("rcm_motor_state").get<std::string>();
    config.rcm_motor_state = MotorStateFromName(state_name);
    if (!config.rcm_motor_state) {
      throw std::runtime_error(
          "robot_config: rcm_motor_state is not a MotorState name: " + state_name);
    }
  }
  config.run_command_timeout = j.value("run_command_timeout", 0.0);
  if (!(config.run_command_timeout >= 0.0)) {
    throw std::runtime_error("robot_config: run_command_timeout must be >= 0");
  }
  config.model_mjcf = j.value("model_mjcf", "");
  config.model_urdf = j.value("model_urdf", "");
  if (j.contains("keepout_boxes")) {
    for (const auto& b : j.at("keepout_boxes")) {
      RobotConfig::KeepoutBox box;
      box.name = b.value("name", "");
      for (int i = 0; i < 3; ++i) {
        box.center[i] = b.at("center").at(i).get<double>();
        box.size[i] = b.at("size").at(i).get<double>();
      }
      config.keepout_boxes.push_back(box);
    }
  }
  config.comm_ch = j.value("comm_ch", std::vector<std::string>{"can0"});
  {
    auto rpy = j.value("imu_mount_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
    if (rpy.size() != 3) {
      throw std::runtime_error("robot_config: imu_mount_rpy_deg must have 3 elements");
    }
    config.imu_mount_rpy_deg = {rpy[0], rpy[1], rpy[2]};
  }

  if (config.comm_ch.empty()) {
    throw std::runtime_error("robot_config: comm_ch must not be empty");
  }
  {
    std::set<std::string> uniq(config.comm_ch.begin(), config.comm_ch.end());
    if (uniq.size() != config.comm_ch.size()) {
      throw std::runtime_error("robot_config: duplicate netdev name in comm_ch");
    }
  }

  for (const auto& ax : j.at("axes")) {
    AxisConfig a;
    a.index = ax.at("index").get<int>();
    a.name = ax.at("name").get<std::string>();
    a.device_id = ax.at("device_id").get<int>();
    a.comm_ch = ax.value("comm_ch", 0);
    a.motdir = ax.at("motdir").get<int>();
    a.initial_position = ax.at("initial_position").get<double>();
    a.mech_lim_max = ax.at("mech_lim_max").get<double>();
    a.mech_lim_min = ax.at("mech_lim_min").get<double>();
    {
      const auto reset_at = ax.value("reset_at", "min");
      if (reset_at != "max" && reset_at != "min") {
        throw std::runtime_error("robot_config: axis '" + a.name +
                                 "' reset_at must be \"max\" or \"min\": " + reset_at);
      }
      a.reset_at_max = (reset_at == "max");
    }
    a.velocity_limit = ParseDouble(ax.at("velocity_limit"));
    a.accel_limit = ParseDouble(ax.at("accel_limit"));
    a.torque_limit = ax.at("torque_limit").get<double>();
    a.kp_scale = ax.value("kp_scale", 1.0);
    a.kd_scale = ax.value("kd_scale", 1.0);
    if (ax.contains("ready_hold")) {
      const auto& rh = ax.at("ready_hold");
      for (const char* key : {"motor_state", "kp_scale", "kd_scale"}) {
        if (!rh.contains(key)) {
          throw std::runtime_error("robot_config: axis '" + a.name +
                                   "' ready_hold needs \"" + key + "\"");
        }
      }
      const auto state_name = rh.at("motor_state").get<std::string>();
      const auto motor_state = MotorStateFromName(state_name);
      if (!motor_state) {
        throw std::runtime_error("robot_config: axis '" + a.name +
                                 "' ready_hold.motor_state is not a MotorState name: " +
                                 state_name);
      }
      a.ready_hold = ReadyHold{*motor_state, rh.at("kp_scale").get<double>(),
                               rh.at("kd_scale").get<double>()};
    }

    if (a.comm_ch < 0 || a.comm_ch >= static_cast<int>(config.comm_ch.size())) {
      throw std::runtime_error("robot_config: axis '" + a.name +
                               "' comm_ch index out of range: " +
                               std::to_string(a.comm_ch));
    }
    config.axes.push_back(a);
  }

  // settings 系 API (ReadParam 等) は device_id のみでモータを特定するため、
  // チャンネルをまたいだ重複も許さない (全体で一意)
  {
    std::set<int> ids;
    for (const auto& a : config.axes) {
      if (!ids.insert(a.device_id).second) {
        throw std::runtime_error("robot_config: duplicate device_id: " +
                                 std::to_string(a.device_id));
      }
    }
  }

  return config;
}

std::string ResolveConfigPath(const char* default_rel) {
  const char* env = std::getenv("ROBOT_CONFIG");
  return ResolveRepoPath((env && *env) ? env : default_rel);
}

std::string ResolveRepoPath(const std::string& rel) {
  std::filesystem::path p = rel;
  if (p.is_absolute() || std::filesystem::exists(p)) {
    return p.string();
  }
  // cwd に無い相対パスはリポジトリルート基準で解決する。
  // バイナリ配置 <root>/src/cpp/node/<name>/build/<bin> から 5 階層上がルート。
  std::error_code ec;
  auto exe = std::filesystem::read_symlink("/proc/self/exe", ec);
  if (!ec) {
    auto root = exe.parent_path().parent_path().parent_path()
                   .parent_path().parent_path().parent_path();
    auto cand = root / p;
    if (std::filesystem::exists(cand)) {
      return cand.string();
    }
  }
  return p.string();  // 未発見でも素通し (LoadFromFile がパス入りでエラーを出す)
}

RobotConfig LoadFromFile(const std::string& path) {
  std::ifstream ifs(path);
  if (!ifs) {
    // 開けないまま空文字列を Parse すると意味不明な json parse_error になるので
    // パス入りで明示的に落とす。相対パスは ResolveConfigPath 経由なら
    // リポジトリルート基準で解決済みのはず。
    throw std::runtime_error("robot_config: cannot open file: " + path);
  }
  std::string content((std::istreambuf_iterator<char>(ifs)),
                       std::istreambuf_iterator<char>());
  return Parse(content);
}

} // namespace robot_config