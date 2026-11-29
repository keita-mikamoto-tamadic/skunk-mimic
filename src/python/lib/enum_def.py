"""enum_def.hpp の Python ミラー (手動同期)。

C++ 側 src/cpp/lib/enum_def.hpp が正本。値を変えるときは両方更新すること。
既存ノード (dummy_input / auto_input / sysid_controller / data_viewer /
web_controller) には手書きの重複定義が残っている — 新規コードはこのモジュールを
import する。
"""

from enum import IntEnum, IntFlag


class MotorState(IntEnum):
    """AxisRef.motor_state (enum_def.hpp:7-21)。"""
    OFF = 0
    STOP = 1
    POSITION = 2          # 位置(インピーダンス)
    VELOCITY = 3          # 速度(インピーダンス)
    TORQUE = 4
    SET_POSITION = 5      # エンコーダ位置リセット (OFF時のみ)
    CURRENT = 6
    VOLTAGE = 7
    POSITION_PD = 8       # 位置/速度PDゲイン+FFトルク (インピーダンス制御)
    CASCADE_POS_PID = 9   # 位置カスケードPID (FOCTIVE 専用)
    CASCADE_VEL_PID = 10  # 速度カスケードPID (FOCTIVE 専用)
    PURE_IMPEDANCE = 11   # 上位の pos/vel/FFトルクをそのまま使うインピーダンス (FOCTIVE msg_bit 8)


class State(IntEnum):
    """robot_control_manager の状態 (enum_def.hpp:24-29)。state_status の 1 byte。"""
    OFF = 0
    STOP = 1
    READY = 2
    RUN = 3


class StateCommand(IntEnum):
    """state_command の 1 byte (enum_def.hpp の StateCommand)。"""
    STOP = 0
    RUN = 1
    SERVO_OFF = 2
    SERVO_ON = 3
    INIT_POSITION_RESET = 4
    READY = 5


class RcmReject(IntEnum):
    """RcmStatus.reject: RCM が state_command を受理しなかった理由 (enum_def.hpp の RcmReject)。"""
    NONE = 0
    WRONG_STATE = 1      # 今の状態では受け付けないコマンド
    READY_NOT_DONE = 2   # RUN: READY の初期姿勢移動が終わっていない
    NO_MOTOR_STATUS = 3  # SERVO_ON / READY: 保持位置にする motor_status がまだ無い (rcm_motor_state 指定時)
    FAULT_ACTIVE = 4     # SERVO_ON: フォルト中の軸がある (rcm_motor_state 指定時)


class RcmCause(IntEnum):
    """RcmStatus.cause: RCM が自分で状態を変えた理由 (enum_def.hpp の RcmCause)。"""
    NONE = 0
    FAULT = 1                  # 軸のフォルト → OFF
    MOTOR_STATUS_TIMEOUT = 2   # watchdog: motor_status が途絶えた → OFF
    RUN_COMMAND_TIMEOUT = 3    # RUN でパススルー中に run_command が途絶えた → STOP


class RcmFlag(IntFlag):
    """RcmStatus.flags のビット (enum_def.hpp の rcm_flag)。"""
    # RUN で run_command をパススルー中。RUN なのに 0 = まだ届いておらず READY 最終姿勢を保持
    PASS_THROUGH = 1 << 0
    # 以下は robot_config に rcm_motor_state があるときだけ立つ
    FF_FRESH = 1 << 1              # ff_torque が届いている (0 = 未受信か途絶)
    RUN_COMMAND_REJECTED = 1 << 2  # 直近に届いた run_command を通さなかった
    HOLD_PENDING = 1 << 3          # SERVO_ON 受理後、保持位置にする motor_status を待っている
    GAIN_COMMAND_REJECTED = 1 << 4  # 直近に届いた gain_command を受け付けなかった
