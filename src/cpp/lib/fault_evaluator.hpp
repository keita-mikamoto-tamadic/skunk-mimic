#pragma once
#include <cstdint>
#include <optional>
#include <string>

#include "enum_def.hpp"
#include "moteus_fault.hpp"

// robot_config の protocol に合ったフォルト判定 (AxisAct.fault → 遷移先) を作る。RCM に注入して使う。
// 判定の中身は node/robot_control_manager/README.md「安全機構」
inline FaultEvaluator MakeFaultEvaluator(const std::string& protocol) {
    if (protocol == "foctive") {
        return [](uint8_t fault) -> std::optional<State> {
            if (fault != 0) return State::OFF;
            return std::nullopt;
        };
    }
    return makeMoteusFaultEvaluator(State::OFF);
}
