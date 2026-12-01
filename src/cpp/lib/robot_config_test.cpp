// robot_config のパーサの単体テスト (assert ベース。ビルドには組み込んでいない)。実行:
//   cd src/cpp/lib && g++ -std=c++20 robot_config_test.cpp robot_config.cpp -o robot_config_test && ./robot_config_test
// 「実際の 4 本のファイルを読んだ結果が変わっていないか」は robot_control_manager_test の記録
// (testdata/<robot>.config.golden.txt) が見る。ここは形の検証と既定値。
#undef NDEBUG   // assert を必ず有効にする
#include "robot_config.hpp"
#include <cassert>
#include <cmath>
#include <iostream>
#include <string>

namespace {

// 軸 1 本ぶんの JSON。dev_extra / life_extra は device / lifecycle の末尾に足す断片 (例: R"(, "kd_scale": 0.3)")
std::string Axis(const std::string& name, int device_id, const std::string& dev_extra = "",
                 const std::string& life_extra = "", const std::string& axis_extra = "") {
    return R"({"name": ")" + name + R"(",
       "device": {"device_id": )" + std::to_string(device_id) + R"(, "motdir": 1)" + dev_extra + R"(},
       "lifecycle": {"initial_position": 0.0, "mech_lim_max": 0.0, "mech_lim_min": 0.0,
                     "velocity_limit": 1.0, "accel_limit": 1.0, "torque_limit": 1.0)" + life_extra + R"(})" +
           axis_extra + "}";
}

// 設定全体。top_extra はトップレベルに足す断片 (例: R"("imu": {...},)")
std::string Config(const std::string& axes, const std::string& top_extra = "",
                   const std::string& comm_ch = R"(["can0"])",
                   const std::string& lifecycle = R"({"interpolation_time": 3.0})") {
    return R"({
      "robot_name": "test",
      )" + top_extra + R"(
      "device": {"transport": "dummy", "protocol": "moteus", "comm_ch": )" + comm_ch + R"(},
      "lifecycle": )" + lifecycle + R"(,
      "axes": [)" + axes + R"(]
    })";
}

std::string OneAxis(const std::string& dev_extra = "", const std::string& life_extra = "",
                    const std::string& axis_extra = "") {
    return Config(Axis("a0", 1, dev_extra, life_extra, axis_extra));
}

// Parse が失敗すること。hint があれば、エラーの文面にそれが含まれること
bool ParseThrows(const std::string& json, const std::string& hint = "") {
    try {
        robot_config::Parse(json);
        return false;
    } catch (const std::runtime_error& e) {
        if (!hint.empty() && std::string(e.what()).find(hint) == std::string::npos) {
            std::cerr << "error text does not mention '" << hint << "': " << e.what() << "\n";
            return false;
        }
        return true;
    }
}

bool Contains(const std::string& text, const std::string& part) {
    return text.find(part) != std::string::npos;
}

} // anonymous namespace

int main() {
    // ===== 実際のファイル =====
    auto config = robot_config::LoadFromFile("../../../robot_config/mimic_v2.json");
    assert(config.robot_name == "mimic_v2");
    assert(config.interpolation_time == 3.0);
    assert(config.transport == "socketcan");
    assert(config.protocol == "moteus");
    assert(config.controller == "lqr");
    assert(config.axes.size() == 6);
    assert(config.comm_ch.size() == 1 && config.comm_ch[0] == "can0");
    for (const auto& ax : config.axes) assert(ax.comm_ch == 0);

    // 軸0: hip_pitch_r (数値のリミット)
    const auto& a0 = config.axes[0];
    assert(a0.name == "hip_pitch_r");
    assert(a0.device_id == 50);
    assert(a0.motdir == 1);
    assert(a0.initial_position == 1.2);
    assert(a0.mech_lim_min == -0.130899);
    assert(a0.mech_lim_max == 1.6);
    assert(!a0.reset_at_max);
    assert(a0.ResetLimit() == -0.130899);
    assert(config.axes[1].ResetLimit() == -2.373644);   // knee は min 側ストッパー
    assert(a0.velocity_limit == 100.0);
    assert(a0.accel_limit == 20.0);
    assert(a0.torque_limit == 15.0);
    assert(a0.kp_scale == 1.0 && a0.kd_scale == 1.0);   // 省略 → 1.0
    assert(!a0.ready_hold);                             // hip は READY で補間する

    // 軸2: wheel_r ("nan" のリミットと ready_hold)
    const auto& a2 = config.axes[2];
    assert(a2.name == "wheel_r");
    assert(std::isnan(a2.velocity_limit));
    assert(std::isnan(a2.accel_limit));
    assert(a2.torque_limit == 14.0);
    assert(a2.ready_hold);
    assert(a2.ready_hold->motor_state == MotorState::VELOCITY);
    assert(a2.ready_hold->kp_scale == 0.0);
    assert(a2.ready_hold->kd_scale == 20.0);

    assert(!config.rcm_motor_state);            // mimic: 未指定 (モータ側プロファイル)
    assert(config.run_command_timeout == 0.0);  // 未指定 → 無効
    {
        auto arm = robot_config::LoadFromFile("../../../robot_config/rsarm_v0.json");
        assert(arm.rcm_motor_state && *arm.rcm_motor_state == MotorState::PURE_IMPEDANCE);
        assert(arm.run_command_timeout == 0.1);
        assert(arm.axes[0].kp_scale == 0.8);
        assert(arm.grav_scale == 0.8);
        assert(arm.model_urdf == "robot_file/rsarm_v0/rsarm.urdf");
        assert(arm.keepout_boxes.size() == 1 && arm.keepout_boxes[0].name == "table_post");
        assert(arm.controller == "angle_pid");   // controller.name 省略 → 既定値
        auto v25 = robot_config::LoadFromFile("../../../robot_config/mimic_v2_5.json");
        assert(v25.comm_ch.size() == 2 && v25.axes[3].comm_ch == 1);
        assert(v25.imu_mount_rpy_deg[0] == 180.0);
        assert(v25.model_mjcf == "robot_file/mimic_v2_5/mimic_v2_5.xml");
        assert(v25.axes[0].reset_at_max && v25.axes[0].ResetLimit() == 1.57079);
    }

    // ===== 既定値 =====
    {
        auto c = robot_config::Parse(OneAxis());
        assert(c.controller == "angle_pid" && c.model_mjcf.empty() && c.model_urdf.empty());
        assert(c.grav_scale == 0.0 && c.keepout_boxes.empty());
        assert(c.imu_mount_rpy_deg[0] == 0.0 && c.imu_mount_rpy_deg[2] == 0.0);
        assert(c.axes[0].comm_ch == 0 && !c.axes[0].reset_at_max);
        assert(c.axes[0].kp_scale == 1.0 && c.axes[0].kd_scale == 1.0);
        auto g = robot_config::Parse(OneAxis("", R"(, "kp_scale": 0.8, "kd_scale": 0.3)"));
        assert(g.axes[0].kp_scale == 0.8 && g.axes[0].kd_scale == 0.3);
    }

    // ===== lifecycle =====
    {
        const auto life = [](const std::string& extra) {
            return Config(Axis("a0", 1), "", R"(["can0"])", R"({"interpolation_time": 3.0)" + extra + "}");
        };
        auto c = robot_config::Parse(life(R"(, "rcm_motor_state": "PURE_IMPEDANCE")"));
        assert(c.rcm_motor_state && *c.rcm_motor_state == MotorState::PURE_IMPEDANCE);
        assert(ParseThrows(life(R"(, "rcm_motor_state": "IMPEDANCE")"), "rcm_motor_state"));  // MotorState 名でない
        assert(ParseThrows(life(R"(, "run_command_timeout": -1.0)"), "run_command_timeout"));
        assert(ParseThrows(Config(Axis("a0", 1), "", R"(["can0"])", "{}"), "interpolation_time"));
    }
    // ready_hold: MotorState 名でない / キー不足 / 余計なキー
    assert(ParseThrows(OneAxis("", R"(, "ready_hold": {"motor_state": "SPIN", "kp_scale": 0.0, "kd_scale": 20.0})")));
    assert(ParseThrows(OneAxis("", R"(, "ready_hold": {"motor_state": "VELOCITY", "kp_scale": 0.0})"), "kd_scale"));
    assert(ParseThrows(OneAxis("", R"(, "ready_hold": {"motor_state": "VELOCITY", "kp_scale": 0.0, "kd_scale": 1.0, "x": 1})")));
    assert(ParseThrows(OneAxis("", R"(, "reset_at": "top")"), "reset_at"));

    // ===== comm_ch =====
    {
        const auto two = [](const std::string& comm_ch, int ch0, int id0, int ch1, int id1) {
            return Config(Axis("a0", id0, R"(, "comm_ch": )" + std::to_string(ch0)) + "," +
                              Axis("a1", id1, R"(, "comm_ch": )" + std::to_string(ch1)),
                          "", comm_ch);
        };
        auto c = robot_config::Parse(two(R"(["can0", "can1"])", 0, 50, 1, 80));
        assert(c.comm_ch.size() == 2 && c.comm_ch[1] == "can1");
        assert(c.axes[0].comm_ch == 0 && c.axes[1].comm_ch == 1);
        assert(ParseThrows(two(R"(["can0"])", 0, 50, 1, 80), "comm_ch"));              // 範囲外
        assert(ParseThrows(two(R"(["can0", "can1"])", 0, 50, -1, 80), "comm_ch"));
        assert(ParseThrows(two(R"(["can0", "can1"])", 0, 50, 1, 50), "device_id"));    // 重複 (チャンネルが違っても不可)
        assert(ParseThrows(two(R"([])", 0, 50, 0, 80), "comm_ch"));                    // 空
        assert(ParseThrows(two(R"(["can0", "can0"])", 0, 50, 1, 80), "comm_ch"));      // netdev 名の重複
    }

    // ===== 形の検証: セクションが無い・古い形・知らないキー・型 =====
    // セクションで区切る前の形 (古いファイル) は、既定値で読まずに断る
    assert(ParseThrows(R"({
      "robot_name": "old", "axis_count": 1, "interpolation_time": 3.0, "transport": "socketcan",
      "axes": [{"index": 0, "name": "a0", "device_id": 1, "motdir": 1, "initial_position": 0.0,
                "mech_lim_max": 0.0, "mech_lim_min": 0.0, "velocity_limit": 1.0, "accel_limit": 1.0,
                "torque_limit": 1.0}]
    })", "古い形"));
    // device の中身は必須 (黙って moteus / can0 にしない)
    for (const char* key : {"transport", "protocol", "comm_ch"}) {
        std::string j = OneAxis();
        const std::string quoted = std::string("\"") + key + "\"";
        j.replace(j.find(quoted), quoted.size(), "\"" + std::string(key) + "_x\"");
        assert(ParseThrows(j));
    }
    assert(ParseThrows(R"({"robot_name": "t", "lifecycle": {"interpolation_time": 3.0}, "axes": []})", "device"));
    assert(ParseThrows(Config(""), "axes"));                                      // 軸が空
    assert(ParseThrows(Config(Axis("a0", 1) + "," + Axis("a0", 2)), "重複"));     // 軸の名前の重複
    // 知らないキー (どの階層でも)
    assert(ParseThrows(Config(Axis("a0", 1), R"("grav_scale": 0.5,)"), "grav_scale"));           // トップレベル
    assert(ParseThrows(Config(Axis("a0", 1), R"("controller": {"gain": 1.0},)"), "gain"));
    assert(ParseThrows(Config(Axis("a0", 1), R"("imu": {"rpy": [0, 0, 0]},)"), "rpy"));
    assert(ParseThrows(OneAxis(R"(, "can_id": 3)"), "can_id"));                                   // 軸の device
    assert(ParseThrows(OneAxis("", R"(, "kv_scale": 1.0)"), "kv_scale"));                         // 軸の lifecycle
    assert(ParseThrows(OneAxis("", "", R"(, "index": 0)"), "index"));                             // 軸
    assert(ParseThrows(Config(Axis("a0", 1), R"("controller": {"keepout_boxes": [{"center": [0, 0, 0], "size": [1, 1, 1], "r": 1}]},)")));
    // 型
    assert(ParseThrows(OneAxis("", R"(, "kp_scale": "big")"), "kp_scale"));
    assert(ParseThrows(OneAxis(R"(, "comm_ch": "can0")"), "comm_ch"));
    assert(ParseThrows(Config(Axis("a0", 1), R"("imu": {"mount_rpy_deg": [0, 0]},)"), "mount_rpy_deg"));
    assert(ParseThrows(Config(Axis("a0", 1), R"("controller": {"keepout_boxes": [{"center": [0, 0], "size": [1, 1, 1]}]},)"), "center"));
    {
        // リミットは数値か "nan" だけ
        std::string j = OneAxis();
        const std::string from = R"("velocity_limit": 1.0)";
        std::string nan = j, bad = j;
        nan.replace(nan.find(from), from.size(), R"("velocity_limit": "nan")");
        bad.replace(bad.find(from), from.size(), R"("velocity_limit": "none")");
        assert(std::isnan(robot_config::Parse(nan).axes[0].velocity_limit));
        assert(ParseThrows(bad, "velocity_limit"));
    }
    assert(ParseThrows("{ not json", "JSON"));
    assert(ParseThrows("[1, 2]"));
    // perception は中身を見ない (知らないキーも通す)
    {
        auto c = robot_config::Parse(Config(Axis("a0", 1), R"("perception": {"anything": {"x": [1, "a"]}},)"));
        assert(c.axes.size() == 1);
    }

    // ===== Normalize: 既定値を埋めた JSON。2 回通しても同じ。"nan" と perception は残る =====
    {
        const std::string raw = Config(
            Axis("a0", 1, "", R"(, "ready_hold": {"motor_state": "VELOCITY", "kp_scale": 0.0, "kd_scale": 20.0})") + "," +
                Axis("a1", 2),
            R"("perception": {"realsense": {"extrinsic": "x.json"}},)");
        std::string with_nan = raw;
        const std::string from = R"("accel_limit": 1.0)";
        with_nan.replace(with_nan.find(from), from.size(), R"("accel_limit": "nan")");
        const std::string n1 = robot_config::Normalize(with_nan);
        assert(robot_config::Normalize(n1) == n1);
        for (const char* part : {R"("controller":{"name":"angle_pid","model_mjcf":"","model_urdf":"","grav_scale":0.0,"keepout_boxes":[]})",
                                 R"("imu":{"mount_rpy_deg":[0.0,0.0,0.0]})",
                                 R"("perception":{"realsense":{"extrinsic":"x.json"}})",
                                 R"("run_command_timeout":0.0)",
                                 R"("comm_ch":0)", R"("reset_at":"min")", R"("kp_scale":1.0)", R"("kd_scale":1.0)",
                                 R"("accel_limit":"nan")",
                                 R"("ready_hold":{"motor_state":"VELOCITY","kp_scale":0.0,"kd_scale":20.0})"}) {
            if (!Contains(n1, part)) std::cerr << "Normalize output lacks: " << part << "\n" << n1 << "\n";
            assert(Contains(n1, part));
        }
        assert(!Contains(n1, "rcm_motor_state"));   // 未指定のものを勝手に足さない
        // 配られた JSON (Normalize の結果) を読んでも、ファイルを読んだのと同じ
        const auto a = robot_config::Parse(with_nan), b = robot_config::Parse(n1);
        assert(a.axes.size() == b.axes.size() && std::isnan(b.axes[0].accel_limit));
        assert(b.axes[0].ready_hold && b.axes[0].ready_hold->kd_scale == 20.0 && !b.axes[1].ready_hold);
    }
    for (const char* name : {"mimic_v2", "mimic_v2_5", "rsarm_v0", "fly_wheel"}) {
        const std::string path = std::string("../../../robot_config/") + name + ".json";
        const std::string n1 = robot_config::LoadNormalized(path);
        assert(robot_config::Normalize(n1) == n1);
        assert(robot_config::Parse(n1).robot_name == name);
    }

    std::cout << "All assertions passed!\n";
    return 0;
}
