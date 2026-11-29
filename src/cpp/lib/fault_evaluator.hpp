#pragma once
#include <cstdint>
#include <optional>
#include <string>

#include "enum_def.hpp"
#include "moteus_fault.hpp"

// robot_config の protocol に合ったフォルト判定 (AxisAct.fault → 遷移先) を作る。
// RCM に注入して使う。フォルトと判定したら OFF へ落とす。
//
//   moteus  : フォルトコード 32-48 と、DCM が立てる通信途絶 255 (NoResponse) で OFF。
//             警告 (96-103: 速度・電流リミット到達など) は継続
//   foctive : AxisAct.fault は FOCTIVE の alarm バイトの生値。0 以外はすべて OFF
//             (255 = NoResponse も含む)。警告として流せるコードの定義が無いので区別しない
inline FaultEvaluator MakeFaultEvaluator(const std::string& protocol) {
    if (protocol == "foctive") {
        return [](uint8_t fault) -> std::optional<State> {
            if (fault != 0) return State::OFF;
            return std::nullopt;
        };
    }
    return makeMoteusFaultEvaluator(State::OFF);
}
