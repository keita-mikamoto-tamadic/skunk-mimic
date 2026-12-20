// robot_config のパーサの単体テスト (assert ベース。ビルドには組み込んでいない)。実行:
//   cd src/cpp/lib && g++ -std=c++20 robot_config_test.cpp robot_config.cpp -o robot_config_test && ./robot_config_test
// 「実際の 4 本のファイルを読んだ結果が変わっていないか」は robot_control_manager_test の記録
// (testdata/<robot>.config.golden.txt) が見る。ここは形の検証と既定値。
#undef NDEBUG   // assert を必ず有効にする
#include "robot_config.hpp"
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

namespace {

// 軸 1 本ぶんの JSON。extra は軸のブロックの末尾に足す断片 (例: R"(, "kd_scale": 0.3)")
std::string Axis(const std::string& name, int device_id, const std::string& extra = "") {
    return R"({"name": ")" + name + R"(", "device_id": )" + std::to_string(device_id) + R"(, "motdir": 1,
       "initial_position": 0.0, "mech_lim_max": 0.0, "mech_lim_min": 0.0,
       "velocity_limit": 1.0, "accel_limit": 1.0, "torque_limit": 1.0)" + extra + "}";
}

// 設定全体。どの断片も「その区画の末尾に足すキー」で、先頭にカンマを付けて書く (例: R"(, "imu": {...})")
struct Parts {
    std::string top;        // トップレベル
    std::string device;     // device
    std::string motor;      // device.motor
    std::string task;       // motion_task
    std::string comm_ch = R"(["can0"])";
};
std::string Config(const std::string& axes, const Parts& p = {}) {
    return R"({
      "robot_name": "test",
      "device": {
        "bus": {"transport": "dummy", "comm_ch": )" + p.comm_ch + R"(},
        "motor": {"protocol": "moteus", "axes": [)" + axes + "]" + p.motor + "}" + p.device + R"(
      },
      "motion_task": {"interpolation_time": 3.0)" + p.task + "}" + p.top + R"(
    })";
}

std::string OneAxis(const std::string& extra = "") {
    return Config(Axis("a0", 1, extra));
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

    assert(!config.fixed_motor_state);            // mimic: 未指定 (モータ側プロファイル)
    assert(config.run_command_timeout == 0.0);  // 未指定 → 無効
    assert(!config.ready_by_run_command);       // 未指定 → READY の移動は RCM が作る
    {
        auto arm = robot_config::LoadFromFile("../../../robot_config/rsarm_v0.json");
        assert(arm.fixed_motor_state && *arm.fixed_motor_state == MotorState::PURE_IMPEDANCE);
        assert(arm.run_command_timeout == 0.1);
        assert(arm.ready_by_run_command);             // READY の移動は rsarm_controller (TCP の直線)
        assert(arm.axes[0].kp_scale == 0.8);
        assert(arm.grav_scale == 0.8);
        assert(arm.tcp_dims == 2 && arm.tcp_z_max == 0.0);  // 高さ一定で動かす、上限は肩の高さ
        assert(arm.model_urdf == "robot_file/rsarm_v0/rsarm.urdf");
        assert(arm.keepout_boxes.size() == 1 && arm.keepout_boxes[0].name == "table_post");
        assert(arm.controller == "angle_pid");   // motion_task.controller 省略 → 既定値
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
        assert(c.tcp_dims == 2 && c.tcp_z_max == 0.0);
        assert(c.imu_mount_rpy_deg[0] == 0.0 && c.imu_mount_rpy_deg[2] == 0.0);
        assert(c.axes[0].comm_ch == 0 && !c.axes[0].reset_at_max);
        assert(c.axes[0].kp_scale == 1.0 && c.axes[0].kd_scale == 1.0);
        assert(!c.fixed_motor_state && c.run_command_timeout == 0.0);
        auto g = robot_config::Parse(OneAxis(R"(, "kp_scale": 0.8, "kd_scale": 0.3)"));
        assert(g.axes[0].kp_scale == 0.8 && g.axes[0].kd_scale == 0.3);
    }

    // ===== 各区画のキーが読めること =====
    {
        auto c = robot_config::Parse(Config(Axis("a0", 1), Parts{
            .top = R"(, "model": {"urdf": "a.urdf", "mjcf": "b.xml"})",
            .device = R"(, "imu": {"mount_rpy_deg": [180.0, 0.0, 90.0]})",
            .motor = R"(, "fixed_motor_state": "PURE_IMPEDANCE")",
            .task = R"(, "run_command_timeout": 0.1, "controller": {"type": "lqr"}, "grav_scale": 0.5,
                       "tcp_dims": 3, "tcp_z_max": -0.1,
                       "keepout_boxes": [{"center": [0, 1, 2], "size": [3, 4, 5]}], "cube_config": "cube.json")"}));
        assert(c.model_urdf == "a.urdf" && c.model_mjcf == "b.xml");
        assert(c.imu_mount_rpy_deg[0] == 180.0 && c.imu_mount_rpy_deg[2] == 90.0);
        assert(c.fixed_motor_state && *c.fixed_motor_state == MotorState::PURE_IMPEDANCE);
        assert(c.run_command_timeout == 0.1 && c.controller == "lqr" && c.grav_scale == 0.5);
        assert(c.tcp_dims == 3 && c.tcp_z_max == -0.1);
        assert(c.keepout_boxes.size() == 1 && c.keepout_boxes[0].name.empty());
        assert(c.keepout_boxes[0].center[2] == 2.0 && c.keepout_boxes[0].size[0] == 3.0);
        assert(c.transport == "dummy" && c.protocol == "moteus" && c.interpolation_time == 3.0);
    }
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.motor = R"(, "fixed_motor_state": "IMPEDANCE")"}),
                       "fixed_motor_state"));  // MotorState 名でない
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "run_command_timeout": -1.0)"}),
                       "run_command_timeout"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "ready_by_run_command": 1)"}),
                       "ready_by_run_command"));  // true / false だけ
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "tcp_dims": 1)"}), "tcp_dims"));    // 2 か 3 だけ
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "tcp_dims": 2.5)"}), "tcp_dims"));  // 整数
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "tcp_z_max": "0")"}), "tcp_z_max"));
    // ready_hold: MotorState 名でない / キー不足 / 余計なキー
    assert(ParseThrows(OneAxis(R"(, "ready_hold": {"motor_state": "SPIN", "kp_scale": 0.0, "kd_scale": 20.0})")));
    assert(ParseThrows(OneAxis(R"(, "ready_hold": {"motor_state": "VELOCITY", "kp_scale": 0.0})"), "kd_scale"));
    assert(ParseThrows(OneAxis(R"(, "ready_hold": {"motor_state": "VELOCITY", "kp_scale": 0.0, "kd_scale": 1.0, "x": 1})")));
    assert(ParseThrows(OneAxis(R"(, "reset_at": "top")"), "reset_at"));

    // ===== comm_ch =====
    {
        const auto two = [](const std::string& comm_ch, int ch0, int id0, int ch1, int id1) {
            return Config(Axis("a0", id0, R"(, "comm_ch": )" + std::to_string(ch0)) + "," +
                              Axis("a1", id1, R"(, "comm_ch": )" + std::to_string(ch1)),
                          Parts{.comm_ch = comm_ch});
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

    // ===== 形の検証: 区画が無い・古い形・知らないキー・型 =====
    // 以前の形 (区切る前の平らな形、持ち主ごとに区切った形) は、既定値で読まずに断る
    assert(ParseThrows(R"({
      "robot_name": "old", "axis_count": 1, "interpolation_time": 3.0, "transport": "socketcan",
      "axes": [{"index": 0, "name": "a0", "device_id": 1, "motdir": 1, "initial_position": 0.0,
                "mech_lim_max": 0.0, "mech_lim_min": 0.0, "velocity_limit": 1.0, "accel_limit": 1.0,
                "torque_limit": 1.0}]
    })", "古い形"));
    assert(ParseThrows(R"({
      "robot_name": "old",
      "device": {"transport": "socketcan", "protocol": "moteus", "comm_ch": ["can0"]},
      "lifecycle": {"interpolation_time": 3.0},
      "axes": [{"name": "a0", "device": {"device_id": 1, "motdir": 1},
                "lifecycle": {"initial_position": 0.0, "mech_lim_max": 0.0, "mech_lim_min": 0.0,
                              "velocity_limit": 1.0, "accel_limit": 1.0, "torque_limit": 1.0}}]
    })", "古い形"));
    assert(ParseThrows(OneAxis(R"(, "lifecycle": {"kp_scale": 1.0})"), "古い形"));   // 軸の中の以前の区画
    // 必須の区画とキー (黙って moteus / can0 / 3 秒にしない)
    for (const char* key : {"bus", "motor", "transport", "protocol", "comm_ch", "axes", "motion_task",
                            "interpolation_time", "device_id", "motdir", "initial_position", "mech_lim_max",
                            "velocity_limit", "torque_limit"}) {
        std::string j = OneAxis();
        const std::string quoted = std::string("\"") + key + "\"";
        assert(j.find(quoted) != std::string::npos);
        j.replace(j.find(quoted), quoted.size(), "\"" + std::string(key) + "_x\"");
        assert(ParseThrows(j));
    }
    assert(ParseThrows(Config(""), "axes"));                                      // 軸が空
    assert(ParseThrows(Config(Axis("a0", 1) + "," + Axis("a0", 2)), "重複"));     // 軸の名前の重複
    // 知らないキー (どの階層でも)
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.top = R"(, "grav_scale": 0.5)"}), "grav_scale"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.device = R"(, "force_sensor": {})"}), "force_sensor"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.device = R"(, "imu": {"rpy": [0, 0, 0]})"}), "rpy"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.motor = R"(, "rcm_motor_state": "PURE_IMPEDANCE")"}),
                       "rcm_motor_state"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.top = R"(, "model": {"model_urdf": "a.urdf"})"}), "model_urdf"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "run_command_timout": 0.1)"}), "run_command_timout"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "controller": {"type": "lqr", "gain": 1.0})"}), "gain"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{
        .task = R"(, "keepout_boxes": [{"center": [0, 0, 0], "size": [1, 1, 1], "r": 1}])"})));
    assert(ParseThrows(OneAxis(R"(, "can_id": 3)"), "can_id"));
    assert(ParseThrows(OneAxis(R"(, "kv_scale": 1.0)"), "kv_scale"));
    // 型
    assert(ParseThrows(OneAxis(R"(, "kp_scale": "big")"), "kp_scale"));
    assert(ParseThrows(OneAxis(R"(, "comm_ch": "can0")"), "comm_ch"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.device = R"(, "imu": {"mount_rpy_deg": [0, 0]})"}), "mount_rpy_deg"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.device = R"(, "camera": "realsense")"}), "camera"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "controller": "lqr")"}), "controller"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{.task = R"(, "cube_config": 3)"}), "cube_config"));
    assert(ParseThrows(Config(Axis("a0", 1), Parts{
        .task = R"(, "keepout_boxes": [{"center": [0, 0], "size": [1, 1, 1]}])"}), "center"));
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
    // device.camera は中身を見ない (知らないキーも通す)
    {
        auto c = robot_config::Parse(Config(Axis("a0", 1), Parts{
            .device = R"(, "camera": {"extrinsic": "x.json", "anything": {"x": [1, "a"]}})"}));
        assert(c.axes.size() == 1);
    }

    // ===== ROBOT_CONFIG は必須 (既定のファイルは無い) =====
    {
        unsetenv("ROBOT_CONFIG");
        bool threw = false;
        try { robot_config::ResolveConfigPath(); } catch (const std::runtime_error&) { threw = true; }
        assert(threw);
        setenv("ROBOT_CONFIG", "../../../robot_config/fly_wheel.json", 1);
        assert(robot_config::LoadFromFile(robot_config::ResolveConfigPath()).robot_name == "fly_wheel");
    }

    std::cout << "All assertions passed!\n";
    return 0;
}
