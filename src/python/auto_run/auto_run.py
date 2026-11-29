"""auto_run: 操作する人も GUI も無い dataflow で、RCM を RUN まで進める。

  auto_run ──state_command──▶ robot_control_manager
           ◀── rcm_status ───┘

robot_control_manager (RCM) の rcm_status を見て、SERVO_ON → READY → RUN を順に送る。
待ち時間で進めず、RCM が実際にその状態になった (保持位置が決まった / 初期姿勢への移動が終わった) のを
確かめてから次を送る。RUN に着いたら何もしない。その後フォルトなどで RCM が OFF / STOP に落ちても
自動では入れ直さない (理由をログに出すだけ)。

シミュレータ (isaac_sim) を相手にした dataflow 用。実機では人が操作パネル (foctive_robot_gui など) から
進めること。dora の入力は 1 名前 1 ソースなので、state_command を出す操作パネルとは同時に配線できない。

  dataflow yaml:
    - id: auto_run
      path: ../src/python/run_node.bash
      args: auto_run/auto_run.py
      inputs:
        rcm_status: robot_control_manager/rcm_status
      outputs:
        - state_command

環境変数:
  AUTO_RUN_RETRY   同じコマンドを送り直す間隔 [s] (既定 1.0。RCM が受理しなかったとき用)
"""

import os
import sys
import time

import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from lib.command_data_format import RCM_STATUS_SIZE, unpack_rcm_status  # noqa: E402  自動生成
from lib.enum_def import RcmCause, RcmFlag, RcmReject, State, StateCommand  # noqa: E402

RETRY_S = float(os.environ.get("AUTO_RUN_RETRY", "1.0"))


def next_command(status):
    """今の RCM の状態から、次に送るコマンド (無ければ None)。"""
    state = State(status.state)
    if state == State.OFF:
        return StateCommand.SERVO_ON
    if state == State.STOP:
        # SERVO_ON の後、保持位置が決まるまでは READY を受け付けない
        return None if status.flags & RcmFlag.HOLD_PENDING else StateCommand.READY
    if state == State.READY:
        return StateCommand.RUN if status.ready_done else None
    return None


def main():
    node = Node("auto_run")
    print("[auto_run] RCM を RUN まで進める (rcm_status 待ち)", flush=True)
    reached = False
    last_state = None
    last_sent, last_sent_t = None, 0.0
    for event in node:
        if event["type"] == "STOP":
            break
        if event["type"] != "INPUT" or event["id"] != "rcm_status":
            continue
        raw = bytes(event["value"].to_pylist())
        if len(raw) != RCM_STATUS_SIZE:
            continue
        status = unpack_rcm_status(raw)
        state = State(status.state)
        if state != last_state:
            print(f"[auto_run] RCM: {state.name}", flush=True)
            last_state = state

        if reached:
            if state != State.RUN:
                cause = RcmCause(status.cause).name if status.cause else "操作"
                print(f"[auto_run] RUN を抜けた ({state.name}、理由 {cause})。自動では入れ直さない", flush=True)
                reached = None      # 以後は見ているだけ
            continue
        if reached is None:
            continue
        if state == State.RUN:
            print("[auto_run] RUN に到達", flush=True)
            reached = True
            continue

        cmd = next_command(status)
        now = time.monotonic()
        if cmd is None or (cmd == last_sent and now - last_sent_t < RETRY_S):
            continue
        if cmd == last_sent and status.reject:
            print(f"[auto_run] {cmd.name} を RCM が受理しなかった "
                  f"({RcmReject(status.reject).name})。送り直す", flush=True)
        node.send_output("state_command", pa.array([int(cmd)], type=pa.uint8()))
        print(f"[auto_run] sent {cmd.name}", flush=True)
        last_sent, last_sent_t = cmd, now


if __name__ == "__main__":
    main()
