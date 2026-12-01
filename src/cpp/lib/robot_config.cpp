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
  // キーの順序を保つ JSON (配る JSON がファイルと同じ並びになる)
  using Json = nlohmann::ordered_json;
  using Keys = std::initializer_list<const char*>;

  [[noreturn]] void Fail(const std::string& message) {
    throw std::runtime_error("robot_config: " + message);
  }

  const char* kOldLayoutHint =
      " (セクションで区切る前の古い形のファイルではありませんか。形は robot_config/README.md)";

  // obj[key] がオブジェクトであることを確かめて返す。無いとき: required ならエラー、
  // そうでなければ空のオブジェクトを入れる
  Json& Section(Json& obj, const char* key, const std::string& where, bool required) {
    if (!obj.contains(key)) {
      if (required) Fail(where + "\"" + key + "\" セクションがありません" + kOldLayoutHint);
      obj[key] = Json::object();
    }
    if (!obj[key].is_object()) Fail(where + "\"" + key + "\" はオブジェクトで書いてください");
    return obj[key];
  }

  // 知らないキーがあればエラー。flat = 区切る前の形でキーが並んでいた階層 (トップレベルと軸)。
  // そこでは「古い形では」の案内を付ける (セクションの中の知らないキーは、ただの綴り違い)
  void CheckKeys(const Json& obj, const std::string& where, Keys allowed, bool flat = false) {
    for (const auto& item : obj.items()) {
      bool known = false;
      for (const char* k : allowed) known = known || item.key() == k;
      if (!known) Fail(where + "知らないキー \"" + item.key() + "\"" + (flat ? kOldLayoutHint : ""));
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
    // 省略できるセクションを先に足しておく。Json はキーの順序を保つために配列で持っているので、
    // 参照を取った後にキーを足すと、その参照が無効になる
    for (const char* key : {"controller", "imu", "perception"}) {
      if (!j.contains(key)) j[key] = Json::object();
    }
    Json& device = Section(j, "device", top, /*required=*/true);
    Json& lifecycle = Section(j, "lifecycle", top, /*required=*/true);
    if (!j.contains("axes")) Fail(std::string("\"axes\" がありません") + kOldLayoutHint);
    Json& controller = Section(j, "controller", top, /*required=*/false);
    Json& imu = Section(j, "imu", top, /*required=*/false);
    Section(j, "perception", top, /*required=*/false);   // 中身は C++ では見ない
    CheckKeys(j, top, {"robot_name", "device", "lifecycle", "controller", "imu", "perception", "axes"},
              /*flat=*/true);
    NeedString(j, "robot_name", top);

    // --- device: どのハードをどう駆動するか。黙って既定値にしない (全部必須) ---
    const std::string dev = "device: ";
    CheckKeys(device, dev, {"transport", "protocol", "comm_ch"});
    NeedString(device, "transport", dev);
    NeedString(device, "protocol", dev);
    {
      const Json& ch = Need(device, "comm_ch", dev);
      bool ok = ch.is_array() && !ch.empty();
      std::set<std::string> uniq;
      for (size_t i = 0; ok && i < ch.size(); ++i) {
        ok = ch[i].is_string();
        if (ok && !uniq.insert(ch[i].get<std::string>()).second) {
          Fail(dev + "comm_ch に同じ netdev 名が 2 回あります: " + ch[i].get<std::string>());
        }
      }
      if (!ok) Fail(dev + "\"comm_ch\" は netdev 名 (文字列) の空でない配列で書いてください");
    }
    const int channel_count = static_cast<int>(device.at("comm_ch").size());

    // --- lifecycle ---
    const std::string life = "lifecycle: ";
    CheckKeys(lifecycle, life, {"interpolation_time", "rcm_motor_state", "run_command_timeout"});
    NeedNumber(lifecycle, "interpolation_time", life);
    if (lifecycle.contains("rcm_motor_state")) {
      NeedString(lifecycle, "rcm_motor_state", life);
      const auto name = lifecycle.at("rcm_motor_state").get<std::string>();
      if (!MotorStateFromName(name)) Fail(life + "rcm_motor_state が MotorState の名前ではありません: " + name);
    }
    Default(lifecycle, "run_command_timeout", 0.0);
    NeedNumber(lifecycle, "run_command_timeout", life);
    if (!(lifecycle.at("run_command_timeout").get<double>() >= 0.0)) {
      Fail(life + "run_command_timeout は 0 以上にしてください");
    }

    // --- controller ---
    const std::string ctl = "controller: ";
    CheckKeys(controller, ctl, {"name", "model_mjcf", "model_urdf", "grav_scale", "keepout_boxes"});
    Default(controller, "name", "angle_pid");
    Default(controller, "model_mjcf", "");
    Default(controller, "model_urdf", "");
    Default(controller, "grav_scale", 0.0);
    Default(controller, "keepout_boxes", Json::array());
    NeedString(controller, "name", ctl);
    NeedString(controller, "model_mjcf", ctl);
    NeedString(controller, "model_urdf", ctl);
    NeedNumber(controller, "grav_scale", ctl);
    if (!controller.at("keepout_boxes").is_array()) Fail(ctl + "\"keepout_boxes\" は配列で書いてください");
    for (auto& box : controller.at("keepout_boxes")) {
      const std::string where = ctl + "keepout_boxes: ";
      if (!box.is_object()) Fail(where + "要素はオブジェクトで書いてください");
      CheckKeys(box, where, {"name", "center", "size"});
      Default(box, "name", "");
      NeedString(box, "name", where);
      NeedVec3(box, "center", where);
      NeedVec3(box, "size", where);
    }

    // --- imu ---
    const std::string imu_where = "imu: ";
    CheckKeys(imu, imu_where, {"mount_rpy_deg"});
    Default(imu, "mount_rpy_deg", std::vector<double>{0.0, 0.0, 0.0});
    NeedVec3(imu, "mount_rpy_deg", imu_where);

    // --- axes ---
    Json& axes = j.at("axes");
    if (!axes.is_array() || axes.empty()) Fail("\"axes\" は空でない配列で書いてください");
    std::set<std::string> names;
    std::set<int> ids;
    for (size_t i = 0; i < axes.size(); ++i) {
      Json& ax = axes[i];
      std::string where = "axes[" + std::to_string(i) + "]: ";
      if (!ax.is_object()) Fail(where + "オブジェクトで書いてください");
      NeedString(ax, "name", where);
      const auto name = ax.at("name").get<std::string>();
      if (name.empty()) Fail(where + "name が空です");
      if (!names.insert(name).second) Fail("軸の名前が重複しています: " + name);
      where = "軸 '" + name + "': ";
      Json& ax_dev = Section(ax, "device", where, /*required=*/true);
      Json& ax_life = Section(ax, "lifecycle", where, /*required=*/true);
      CheckKeys(ax, where, {"name", "device", "lifecycle"}, /*flat=*/true);

      const std::string dwhere = where + "device: ";
      CheckKeys(ax_dev, dwhere, {"device_id", "comm_ch", "motdir"});
      NeedInteger(ax_dev, "device_id", dwhere);
      NeedInteger(ax_dev, "motdir", dwhere);
      Default(ax_dev, "comm_ch", 0);
      NeedInteger(ax_dev, "comm_ch", dwhere);
      const int ch = ax_dev.at("comm_ch").get<int>();
      if (ch < 0 || ch >= channel_count) {
        Fail(dwhere + "comm_ch が device.comm_ch の範囲外です: " + std::to_string(ch));
      }
      // 設定系の API (ReadParam 等) は device_id だけでモータを特定するので、
      // チャンネルをまたいだ重複も許さない (全体で一意)
      const int id = ax_dev.at("device_id").get<int>();
      if (!ids.insert(id).second) Fail("device_id が重複しています: " + std::to_string(id));

      const std::string lwhere = where + "lifecycle: ";
      CheckKeys(ax_life, lwhere,
                {"initial_position", "mech_lim_max", "mech_lim_min", "reset_at", "velocity_limit",
                 "accel_limit", "torque_limit", "kp_scale", "kd_scale", "ready_hold"});
      NeedNumber(ax_life, "initial_position", lwhere);
      NeedNumber(ax_life, "mech_lim_max", lwhere);
      NeedNumber(ax_life, "mech_lim_min", lwhere);
      NeedLimit(ax_life, "velocity_limit", lwhere);
      NeedLimit(ax_life, "accel_limit", lwhere);
      NeedNumber(ax_life, "torque_limit", lwhere);
      Default(ax_life, "reset_at", "min");
      NeedString(ax_life, "reset_at", lwhere);
      const auto reset_at = ax_life.at("reset_at").get<std::string>();
      if (reset_at != "max" && reset_at != "min") {
        Fail(lwhere + "reset_at は \"max\" か \"min\" にしてください: " + reset_at);
      }
      Default(ax_life, "kp_scale", 1.0);
      Default(ax_life, "kd_scale", 1.0);
      NeedNumber(ax_life, "kp_scale", lwhere);
      NeedNumber(ax_life, "kd_scale", lwhere);
      if (ax_life.contains("ready_hold")) {
        const std::string rwhere = lwhere + "ready_hold: ";
        const Json& rh = ax_life.at("ready_hold");
        if (!rh.is_object()) Fail(rwhere + "オブジェクトで書いてください");
        CheckKeys(rh, rwhere, {"motor_state", "kp_scale", "kd_scale"});
        NeedString(rh, "motor_state", rwhere);
        NeedNumber(rh, "kp_scale", rwhere);
        NeedNumber(rh, "kd_scale", rwhere);
        const auto state = rh.at("motor_state").get<std::string>();
        if (!MotorStateFromName(state)) Fail(rwhere + "motor_state が MotorState の名前ではありません: " + state);
      }
    }
  }

  Json ParseText(const std::string& json_str) {
    try {
      return Json::parse(json_str);
    } catch (const nlohmann::json::exception& e) {
      Fail(std::string("JSON として読めません: ") + e.what());
    }
  }

  // 正規化済みの JSON → 構造体。既定値は NormalizeDom が埋めてあるので、ここは読むだけ
  RobotConfig FromNormalized(const Json& j) {
    RobotConfig config;
    config.robot_name = j.at("robot_name").get<std::string>();

    const Json& device = j.at("device");
    config.transport = device.at("transport").get<std::string>();
    config.protocol = device.at("protocol").get<std::string>();
    config.comm_ch = device.at("comm_ch").get<std::vector<std::string>>();

    const Json& lifecycle = j.at("lifecycle");
    config.interpolation_time = lifecycle.at("interpolation_time").get<double>();
    if (lifecycle.contains("rcm_motor_state")) {
      config.rcm_motor_state = MotorStateFromName(lifecycle.at("rcm_motor_state").get<std::string>());
    }
    config.run_command_timeout = lifecycle.at("run_command_timeout").get<double>();

    const Json& controller = j.at("controller");
    config.controller = controller.at("name").get<std::string>();
    config.model_mjcf = controller.at("model_mjcf").get<std::string>();
    config.model_urdf = controller.at("model_urdf").get<std::string>();
    config.grav_scale = controller.at("grav_scale").get<double>();
    for (const auto& b : controller.at("keepout_boxes")) {
      RobotConfig::KeepoutBox box;
      box.name = b.at("name").get<std::string>();
      for (int i = 0; i < 3; ++i) {
        box.center[i] = b.at("center").at(i).get<double>();
        box.size[i] = b.at("size").at(i).get<double>();
      }
      config.keepout_boxes.push_back(box);
    }

    const Json& rpy = j.at("imu").at("mount_rpy_deg");
    config.imu_mount_rpy_deg = {rpy.at(0).get<double>(), rpy.at(1).get<double>(), rpy.at(2).get<double>()};

    for (const auto& ax : j.at("axes")) {
      AxisConfig a;
      a.name = ax.at("name").get<std::string>();
      const Json& d = ax.at("device");
      a.device_id = d.at("device_id").get<int>();
      a.comm_ch = d.at("comm_ch").get<int>();
      a.motdir = d.at("motdir").get<int>();
      const Json& l = ax.at("lifecycle");
      a.initial_position = l.at("initial_position").get<double>();
      a.mech_lim_max = l.at("mech_lim_max").get<double>();
      a.mech_lim_min = l.at("mech_lim_min").get<double>();
      a.reset_at_max = (l.at("reset_at").get<std::string>() == "max");
      a.velocity_limit = Limit(l.at("velocity_limit"));
      a.accel_limit = Limit(l.at("accel_limit"));
      a.torque_limit = l.at("torque_limit").get<double>();
      a.kp_scale = l.at("kp_scale").get<double>();
      a.kd_scale = l.at("kd_scale").get<double>();
      if (l.contains("ready_hold")) {
        const Json& rh = l.at("ready_hold");
        a.ready_hold = ReadyHold{*MotorStateFromName(rh.at("motor_state").get<std::string>()),
                                 rh.at("kp_scale").get<double>(), rh.at("kd_scale").get<double>()};
      }
      config.axes.push_back(a);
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

std::string Normalize(const std::string& json_str) {
  Json j = ParseText(json_str);
  NormalizeDom(j);
  return j.dump();
}

RobotConfig Parse(const std::string& json_str) {
  Json j = ParseText(json_str);
  NormalizeDom(j);
  return FromNormalized(j);
}

RobotConfig LoadFromFile(const std::string& path) {
  return Parse(ReadFile(path));
}

std::string LoadNormalized(const std::string& path) {
  return Normalize(ReadFile(path));
}

std::string ResolveConfigPath() {
  const char* env = std::getenv("ROBOT_CONFIG");
  if (!env || !*env) {
    throw std::runtime_error(
        "robot_config: 環境変数 ROBOT_CONFIG が未指定です (dataflow の yaml で "
        "robot_control_manager の env に指定する。例: robot_config/mimic_v2_5.json)");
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