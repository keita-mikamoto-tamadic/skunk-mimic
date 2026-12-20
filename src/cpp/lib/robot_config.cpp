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
  using Json = nlohmann::ordered_json;
  using Keys = std::initializer_list<const char*>;

  [[noreturn]] void Fail(const std::string& message) {
    throw std::runtime_error("robot_config: " + message);
  }

  const char* kOldLayoutHint =
      " (区切り方の違う古い形のファイルではありませんか。形は robot_config/README.md)";

  // obj[key] がオブジェクトであることを確かめて返す。無いとき: required ならエラー、
  // そうでなければ空のオブジェクトを入れる
  Json& Section(Json& obj, const char* key, const std::string& where, bool required) {
    if (!obj.contains(key)) {
      if (required) Fail(where + "\"" + key + "\" の区画がありません" + kOldLayoutHint);
      obj[key] = Json::object();
    }
    if (!obj[key].is_object()) Fail(where + "\"" + key + "\" はオブジェクトで書いてください");
    return obj[key];
  }

  // 知らないキーがあればエラー。moved = 以前の形で別のキーが並んでいた階層 (トップレベルと軸)。
  // そこでは「古い形では」の案内を付ける (それ以外の階層の知らないキーは、ただの綴り違い)
  void CheckKeys(const Json& obj, const std::string& where, Keys allowed, bool moved = false) {
    for (const auto& item : obj.items()) {
      bool known = false;
      for (const char* k : allowed) known = known || item.key() == k;
      if (!known) Fail(where + "知らないキー \"" + item.key() + "\"" + (moved ? kOldLayoutHint : ""));
    }
  }

  const Json& Need(const Json& obj, const char* key, const std::string& where) {
    if (!obj.contains(key)) Fail(where + "\"" + key + "\" がありません");
    return obj.at(key);
  }

  void NeedNumber(const Json& obj, const char* key, const std::string& where) {
    if (!Need(obj, key, where).is_number()) Fail(where + "\"" + key + "\" は数値で書いてください");
  }
  void NeedInteger(const Json& obj, const char* key, const std::string& where) {
    if (!Need(obj, key, where).is_number_integer()) Fail(where + "\"" + key + "\" は整数で書いてください");
  }
  void NeedString(const Json& obj, const char* key, const std::string& where) {
    if (!Need(obj, key, where).is_string()) Fail(where + "\"" + key + "\" は文字列で書いてください");
  }
  // リミット: 数値、または「リミットなし」を表す文字列 "nan"
  void NeedLimit(const Json& obj, const char* key, const std::string& where) {
    const Json& v = Need(obj, key, where);
    if (v.is_number() || (v.is_string() && v.get<std::string>() == "nan")) return;
    Fail(where + "\"" + key + "\" は数値か \"nan\" (リミットなし) で書いてください");
  }
  void NeedVec3(const Json& obj, const char* key, const std::string& where) {
    const Json& v = Need(obj, key, where);
    bool ok = v.is_array() && v.size() == 3;
    for (size_t i = 0; ok && i < 3; ++i) ok = v[i].is_number();
    if (!ok) Fail(where + "\"" + key + "\" は数値 3 つの配列で書いてください");
  }

  template <typename T>
  void Default(Json& obj, const char* key, T value) {
    if (!obj.contains(key)) obj[key] = value;
  }

  double Limit(const Json& v) {
    return v.is_string() ? std::numeric_limits<double>::quiet_NaN() : v.get<double>();
  }

  // 検証し、既定値を埋める (j を書き換える)。既定値はここにしか書かない
  void NormalizeDom(Json& j) {
    if (!j.is_object()) Fail("トップレベルはオブジェクトで書いてください");
    const std::string top = "";
    // 省略できる区画を先に足しておく。Json はキーの順序を保つために配列で持っているので、
    // 参照を取った後にキーを足すと、その参照が無効になる
    if (!j.contains("model")) j["model"] = Json::object();
    Json& device = Section(j, "device", top, /*required=*/true);
    Json& model = Section(j, "model", top, /*required=*/false);
    Json& task = Section(j, "motion_task", top, /*required=*/true);
    CheckKeys(j, top, {"robot_name", "device", "model", "motion_task"}, /*moved=*/true);
    NeedString(j, "robot_name", top);

    // --- device: 種類ごと (bus / motor / imu / camera) ---
    const std::string dev = "device: ";
    if (!device.contains("imu")) device["imu"] = Json::object();
    Json& bus = Section(device, "bus", dev, /*required=*/true);
    Json& motor = Section(device, "motor", dev, /*required=*/true);
    Json& imu = Section(device, "imu", dev, /*required=*/false);
    if (device.contains("camera") && !device.at("camera").is_object()) {
      Fail(dev + "\"camera\" はオブジェクトで書いてください");   // 中身は C++ では見ない
    }
    CheckKeys(device, dev, {"bus", "motor", "imu", "camera"});

    // --- device.bus: どのバスで話すか。黙って既定値にしない (全部必須) ---
    const std::string bus_where = "device.bus: ";
    CheckKeys(bus, bus_where, {"transport", "comm_ch"});
    NeedString(bus, "transport", bus_where);
    {
      const Json& ch = Need(bus, "comm_ch", bus_where);
      bool ok = ch.is_array() && !ch.empty();
      std::set<std::string> uniq;
      for (size_t i = 0; ok && i < ch.size(); ++i) {
        ok = ch[i].is_string();
        if (ok && !uniq.insert(ch[i].get<std::string>()).second) {
          Fail(bus_where + "comm_ch に同じ netdev 名が 2 回あります: " + ch[i].get<std::string>());
        }
      }
      if (!ok) Fail(bus_where + "\"comm_ch\" は netdev 名 (文字列) の空でない配列で書いてください");
    }
    const int channel_count = static_cast<int>(bus.at("comm_ch").size());

    // --- device.motor: モータと、その軸 ---
    const std::string mot = "device.motor: ";
    CheckKeys(motor, mot, {"protocol", "fixed_motor_state", "axes"});
    NeedString(motor, "protocol", mot);
    if (motor.contains("fixed_motor_state")) {
      NeedString(motor, "fixed_motor_state", mot);
      const auto name = motor.at("fixed_motor_state").get<std::string>();
      if (!MotorStateFromName(name)) Fail(mot + "fixed_motor_state が MotorState の名前ではありません: " + name);
    }
    if (!motor.contains("axes")) Fail(mot + "\"axes\" がありません");
    Json& axes = motor.at("axes");
    if (!axes.is_array() || axes.empty()) Fail(mot + "\"axes\" は空でない配列で書いてください");
    std::set<std::string> names;
    std::set<int> ids;
    for (size_t i = 0; i < axes.size(); ++i) {
      Json& ax = axes[i];
      std::string where = "device.motor.axes[" + std::to_string(i) + "]: ";
      if (!ax.is_object()) Fail(where + "オブジェクトで書いてください");
      NeedString(ax, "name", where);
      const auto name = ax.at("name").get<std::string>();
      if (name.empty()) Fail(where + "name が空です");
      if (!names.insert(name).second) Fail("軸の名前が重複しています: " + name);
      where = "軸 '" + name + "': ";
      CheckKeys(ax, where,
                {"name", "device_id", "comm_ch", "motdir", "initial_position", "mech_lim_max", "mech_lim_min",
                 "reset_at", "velocity_limit", "accel_limit", "torque_limit", "kp_scale", "kd_scale",
                 "ready_hold"},
                /*moved=*/true);

      NeedInteger(ax, "device_id", where);
      NeedInteger(ax, "motdir", where);
      Default(ax, "comm_ch", 0);
      NeedInteger(ax, "comm_ch", where);
      const int ch = ax.at("comm_ch").get<int>();
      if (ch < 0 || ch >= channel_count) {
        Fail(where + "comm_ch が device.bus.comm_ch の範囲外です: " + std::to_string(ch));
      }
      // 設定系の API (ReadParam 等) は device_id だけでモータを特定するので、
      // チャンネルをまたいだ重複も許さない (全体で一意)
      const int id = ax.at("device_id").get<int>();
      if (!ids.insert(id).second) Fail("device_id が重複しています: " + std::to_string(id));

      NeedNumber(ax, "initial_position", where);
      NeedNumber(ax, "mech_lim_max", where);
      NeedNumber(ax, "mech_lim_min", where);
      NeedLimit(ax, "velocity_limit", where);
      NeedLimit(ax, "accel_limit", where);
      NeedNumber(ax, "torque_limit", where);
      Default(ax, "reset_at", "min");
      NeedString(ax, "reset_at", where);
      const auto reset_at = ax.at("reset_at").get<std::string>();
      if (reset_at != "max" && reset_at != "min") {
        Fail(where + "reset_at は \"max\" か \"min\" にしてください: " + reset_at);
      }
      Default(ax, "kp_scale", 1.0);
      Default(ax, "kd_scale", 1.0);
      NeedNumber(ax, "kp_scale", where);
      NeedNumber(ax, "kd_scale", where);
      if (ax.contains("ready_hold")) {
        const std::string rwhere = where + "ready_hold: ";
        const Json& rh = ax.at("ready_hold");
        if (!rh.is_object()) Fail(rwhere + "オブジェクトで書いてください");
        CheckKeys(rh, rwhere, {"motor_state", "kp_scale", "kd_scale"});
        NeedString(rh, "motor_state", rwhere);
        NeedNumber(rh, "kp_scale", rwhere);
        NeedNumber(rh, "kd_scale", rwhere);
        const auto state = rh.at("motor_state").get<std::string>();
        if (!MotorStateFromName(state)) Fail(rwhere + "motor_state が MotorState の名前ではありません: " + state);
      }
    }

    // --- device.imu ---
    const std::string imu_where = "device.imu: ";
    CheckKeys(imu, imu_where, {"mount_rpy_deg"});
    Default(imu, "mount_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
    NeedVec3(imu, "mount_rpy_deg", imu_where);

    // --- model: 機体のモデル ---
    const std::string mdl = "model: ";
    CheckKeys(model, mdl, {"urdf", "mjcf"});
    Default(model, "urdf", "");
    Default(model, "mjcf", "");
    NeedString(model, "urdf", mdl);
    NeedString(model, "mjcf", mdl);

    // --- motion_task: 何をどう動かすか ---
    const std::string tsk = "motion_task: ";
    CheckKeys(task, tsk, {"interpolation_time", "run_command_timeout", "ready_by_run_command", "controller",
                          "tcp_dims", "tcp_z_max", "grav_scale", "keepout_boxes", "cube_config"});
    NeedNumber(task, "interpolation_time", tsk);
    Default(task, "run_command_timeout", 0.0);
    NeedNumber(task, "run_command_timeout", tsk);
    if (!(task.at("run_command_timeout").get<double>() >= 0.0)) {
      Fail(tsk + "run_command_timeout は 0 以上にしてください");
    }
    Default(task, "ready_by_run_command", false);
    if (!task.at("ready_by_run_command").is_boolean()) {
      Fail(tsk + "\"ready_by_run_command\" は true / false で書いてください");
    }
    Default(task, "controller", Json::object());
    Default(task, "tcp_dims", 2);
    NeedInteger(task, "tcp_dims", tsk);
    if (const int dims = task.at("tcp_dims").get<int>(); dims != 2 && dims != 3) {
      Fail(tsk + "\"tcp_dims\" は 2 (高さ一定) か 3 (高さも動かす) にしてください");
    }
    Default(task, "tcp_z_max", 0.0);
    NeedNumber(task, "tcp_z_max", tsk);
    Default(task, "grav_scale", 0.0);
    Default(task, "keepout_boxes", Json::array());
    NeedNumber(task, "grav_scale", tsk);
    if (task.contains("cube_config")) NeedString(task, "cube_config", tsk);   // 読むのは Python のノード
    {
      // 制御則の種類。調整する値をここに足していくときは、その制御則の実装が自分のキーを読む
      const std::string ctl = tsk + "controller: ";
      Json& controller = task.at("controller");
      if (!controller.is_object()) Fail(tsk + "\"controller\" はオブジェクトで書いてください");
      CheckKeys(controller, ctl, {"type"});
      Default(controller, "type", "angle_pid");
      NeedString(controller, "type", ctl);
    }
    if (!task.at("keepout_boxes").is_array()) Fail(tsk + "\"keepout_boxes\" は配列で書いてください");
    for (auto& box : task.at("keepout_boxes")) {
      const std::string where = tsk + "keepout_boxes: ";
      if (!box.is_object()) Fail(where + "要素はオブジェクトで書いてください");
      CheckKeys(box, where, {"name", "center", "size"});
      Default(box, "name", "");
      NeedString(box, "name", where);
      NeedVec3(box, "center", where);
      NeedVec3(box, "size", where);
    }
  }

  Json ParseText(const std::string& json_str) {
    try {
      return Json::parse(json_str);
    } catch (const nlohmann::json::exception& e) {
      Fail(std::string("JSON として読めません: ") + e.what());
    }
  }

  // 既定値を埋めた JSON → 構造体。既定値は NormalizeDom が埋めてあるので、ここは読むだけ
  RobotConfig FromNormalized(const Json& j) {
    RobotConfig config;
    config.robot_name = j.at("robot_name").get<std::string>();

    const Json& bus = j.at("device").at("bus");
    config.transport = bus.at("transport").get<std::string>();
    config.comm_ch = bus.at("comm_ch").get<std::vector<std::string>>();

    const Json& motor = j.at("device").at("motor");
    config.protocol = motor.at("protocol").get<std::string>();
    if (motor.contains("fixed_motor_state")) {
      config.fixed_motor_state = MotorStateFromName(motor.at("fixed_motor_state").get<std::string>());
    }
    for (const auto& ax : motor.at("axes")) {
      AxisConfig a;
      a.name = ax.at("name").get<std::string>();
      a.device_id = ax.at("device_id").get<int>();
      a.comm_ch = ax.at("comm_ch").get<int>();
      a.motdir = ax.at("motdir").get<int>();
      a.initial_position = ax.at("initial_position").get<double>();
      a.mech_lim_max = ax.at("mech_lim_max").get<double>();
      a.mech_lim_min = ax.at("mech_lim_min").get<double>();
      a.reset_at_max = (ax.at("reset_at").get<std::string>() == "max");
      a.velocity_limit = Limit(ax.at("velocity_limit"));
      a.accel_limit = Limit(ax.at("accel_limit"));
      a.torque_limit = ax.at("torque_limit").get<double>();
      a.kp_scale = ax.at("kp_scale").get<double>();
      a.kd_scale = ax.at("kd_scale").get<double>();
      if (ax.contains("ready_hold")) {
        const Json& rh = ax.at("ready_hold");
        a.ready_hold = ReadyHold{*MotorStateFromName(rh.at("motor_state").get<std::string>()),
                                 rh.at("kp_scale").get<double>(), rh.at("kd_scale").get<double>()};
      }
      config.axes.push_back(a);
    }

    const Json& rpy = j.at("device").at("imu").at("mount_rpy_deg");
    config.imu_mount_rpy_deg = {rpy.at(0).get<double>(), rpy.at(1).get<double>(), rpy.at(2).get<double>()};

    const Json& model = j.at("model");
    config.model_urdf = model.at("urdf").get<std::string>();
    config.model_mjcf = model.at("mjcf").get<std::string>();

    const Json& task = j.at("motion_task");
    config.interpolation_time = task.at("interpolation_time").get<double>();
    config.run_command_timeout = task.at("run_command_timeout").get<double>();
    config.ready_by_run_command = task.at("ready_by_run_command").get<bool>();
    config.controller = task.at("controller").at("type").get<std::string>();
    config.tcp_dims = task.at("tcp_dims").get<int>();
    config.tcp_z_max = task.at("tcp_z_max").get<double>();
    config.grav_scale = task.at("grav_scale").get<double>();
    for (const auto& b : task.at("keepout_boxes")) {
      RobotConfig::KeepoutBox box;
      box.name = b.at("name").get<std::string>();
      for (int i = 0; i < 3; ++i) {
        box.center[i] = b.at("center").at(i).get<double>();
        box.size[i] = b.at("size").at(i).get<double>();
      }
      config.keepout_boxes.push_back(box);
    }
    return config;
  }

  std::string ReadFile(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs) {
      // 開けないまま空文字列を読むと意味不明な JSON のエラーになるので、パス入りで明示的に落とす。
      // 相対パスは ResolveConfigPath 経由ならリポジトリルート基準で解決済みのはず。
      Fail("ファイルを開けません: " + path);
    }
    return std::string((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
  }
} // anonymous namespace

RobotConfig Parse(const std::string& json_str) {
  Json j = ParseText(json_str);
  NormalizeDom(j);
  return FromNormalized(j);
}

RobotConfig LoadFromFile(const std::string& path) {
  return Parse(ReadFile(path));
}

std::string ResolveConfigPath() {
  const char* env = std::getenv("ROBOT_CONFIG");
  if (!env || !*env) {
    throw std::runtime_error(
        "robot_config: 環境変数 ROBOT_CONFIG が未指定です (dataflow の yaml で、"
        "このノードの env に指定する。例: robot_config/mimic_v2_5.json)");
  }
  return ResolveRepoPath(env);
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

} // namespace robot_config