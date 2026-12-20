# Do not edit!
"""AUTO-GENERATED from src/data_format/sensor_data.json by tools/gen_data_format.py.

DO NOT EDIT. 再生成: python3 tools/gen_data_format.py
"""
import struct
from collections import namedtuple

IMU_DATA_FMT = "<dddddddddddddd"
IMU_DATA_SIZE = struct.calcsize(IMU_DATA_FMT)  # 112
IMU_DATA_FIELDS = ['timestamp', 'ax', 'ay', 'az', 'gx', 'gy', 'gz', 'q0', 'q1', 'q2', 'q3', 'roll', 'pitch', 'yaw']
ImuData = namedtuple("ImuData", IMU_DATA_FIELDS)
ImuData.__new__.__defaults__ = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,)

def pack_imu_data(rec):
    return struct.pack(IMU_DATA_FMT, *rec)

def unpack_imu_data(buf, offset=0):
    return ImuData(*struct.unpack_from(IMU_DATA_FMT, buf, offset))

LATENCY_DATA_FMT = "<dddddd"
LATENCY_DATA_SIZE = struct.calcsize(LATENCY_DATA_FMT)  # 48
LATENCY_DATA_FIELDS = ['can_avg_us', 'can_max_us', 'ctrl_avg_us', 'ctrl_max_us', 'send_avg_us', 'send_max_us']
LatencyData = namedtuple("LatencyData", LATENCY_DATA_FIELDS)
LatencyData.__new__.__defaults__ = (0, 0, 0, 0, 0, 0,)

def pack_latency_data(rec):
    return struct.pack(LATENCY_DATA_FMT, *rec)

def unpack_latency_data(buf, offset=0):
    return LatencyData(*struct.unpack_from(LATENCY_DATA_FMT, buf, offset))

ESTIMATED_STATE_FMT = "<dddd"
ESTIMATED_STATE_SIZE = struct.calcsize(ESTIMATED_STATE_FMT)  # 32
ESTIMATED_STATE_FIELDS = ['velocity', 'yaw', 'yaw_rate', 'position']
EstimatedState = namedtuple("EstimatedState", ESTIMATED_STATE_FIELDS)
EstimatedState.__new__.__defaults__ = (0, 0, 0, 0,)

def pack_estimated_state(rec):
    return struct.pack(ESTIMATED_STATE_FMT, *rec)

def unpack_estimated_state(buf, offset=0):
    return EstimatedState(*struct.unpack_from(ESTIMATED_STATE_FMT, buf, offset))

TCP_STATE_FMT = "<dddddddddddB7x"
TCP_STATE_SIZE = struct.calcsize(TCP_STATE_FMT)  # 96
TCP_STATE_FIELDS = ['timestamp', 'x', 'y', 'z', 'goal_x', 'goal_y', 'goal_z', 'center_x', 'center_y', 'center_z', 'r_max', 'tcp_dims']
TcpState = namedtuple("TcpState", TCP_STATE_FIELDS)
TcpState.__new__.__defaults__ = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,)

def pack_tcp_state(rec):
    return struct.pack(TCP_STATE_FMT, *rec)

def unpack_tcp_state(buf, offset=0):
    return TcpState(*struct.unpack_from(TCP_STATE_FMT, buf, offset))

BOX_POSE_FMT = "<dddddB7x"
BOX_POSE_SIZE = struct.calcsize(BOX_POSE_FMT)  # 48
BOX_POSE_FIELDS = ['timestamp', 'x', 'y', 'z', 'yaw', 'valid']
BoxPose = namedtuple("BoxPose", BOX_POSE_FIELDS)
BoxPose.__new__.__defaults__ = (0, 0, 0, 0, 0, 0,)

def pack_box_pose(rec):
    return struct.pack(BOX_POSE_FMT, *rec)

def unpack_box_pose(buf, offset=0):
    return BoxPose(*struct.unpack_from(BOX_POSE_FMT, buf, offset))
