# Do not edit!
"""AUTO-GENERATED from src/data_format/command_data.json by tools/gen_data_format.py.

DO NOT EDIT. 再生成: python3 tools/gen_data_format.py
"""
import struct
from collections import namedtuple

DRIVE_COMMAND_FMT = "<dddd"
DRIVE_COMMAND_SIZE = struct.calcsize(DRIVE_COMMAND_FMT)  # 32
DRIVE_COMMAND_FIELDS = ['timestamp', 'forward', 'yaw', 'height']
DriveCommand = namedtuple("DriveCommand", DRIVE_COMMAND_FIELDS)
DriveCommand.__new__.__defaults__ = (0, 0, 0, 0,)

def pack_drive_command(rec):
    return struct.pack(DRIVE_COMMAND_FMT, *rec)

def unpack_drive_command(buf, offset=0):
    return DriveCommand(*struct.unpack_from(DRIVE_COMMAND_FMT, buf, offset))

TCP_COMMAND_FMT = "<ddddB7x"
TCP_COMMAND_SIZE = struct.calcsize(TCP_COMMAND_FMT)  # 40
TCP_COMMAND_FIELDS = ['timestamp', 'x', 'y', 'z', 'engaged']
TcpCommand = namedtuple("TcpCommand", TCP_COMMAND_FIELDS)
TcpCommand.__new__.__defaults__ = (0, 0, 0, 0, 0,)

def pack_tcp_command(rec):
    return struct.pack(TCP_COMMAND_FMT, *rec)

def unpack_tcp_command(buf, offset=0):
    return TcpCommand(*struct.unpack_from(TCP_COMMAND_FMT, buf, offset))

ARM_COMMAND_FMT = "<BBB5xdddd"
ARM_COMMAND_SIZE = struct.calcsize(ARM_COMMAND_FMT)  # 40
ARM_COMMAND_FIELDS = ['op', 'mode', 'axis', 'pos', 'torq', 'grav_scale', 'move_time']
ArmCommand = namedtuple("ArmCommand", ARM_COMMAND_FIELDS)
ArmCommand.__new__.__defaults__ = (0, 0, 0, 0, 0, 0, 0,)

def pack_arm_command(rec):
    return struct.pack(ARM_COMMAND_FMT, *rec)

def unpack_arm_command(buf, offset=0):
    return ArmCommand(*struct.unpack_from(ARM_COMMAND_FMT, buf, offset))

ARM_STATUS_FMT = "<BBBB4xddddddddddddddddddddddddd"
ARM_STATUS_SIZE = struct.calcsize(ARM_STATUS_FMT)  # 208
ARM_STATUS_FIELDS = ['mode', 'error', 'axis_count', 'sin_mask', 'grav_scale', 'target', 'torq_ff', 'grav_torq']
ArmStatus = namedtuple("ArmStatus", ARM_STATUS_FIELDS)
ArmStatus.__new__.__defaults__ = (0, 0, 0, 0, 0, (), (), (),)

ARM_STATUS_COUNTS = [1, 1, 1, 1, 1, 8, 8, 8]
def pack_arm_status(rec):
    flat = []
    for v, c in zip(rec, ARM_STATUS_COUNTS):
        flat.extend(v) if c > 1 else flat.append(v)
    return struct.pack(ARM_STATUS_FMT, *flat)

def unpack_arm_status(buf, offset=0):
    flat = struct.unpack_from(ARM_STATUS_FMT, buf, offset)
    vals = []; pos = 0
    for c in ARM_STATUS_COUNTS:
        if c > 1: vals.append(flat[pos:pos + c]); pos += c
        else: vals.append(flat[pos]); pos += 1
    return ArmStatus(*vals)

RCM_STATUS_FMT = "<BBBBBBBBIId"
RCM_STATUS_SIZE = struct.calcsize(RCM_STATUS_FMT)  # 24
RCM_STATUS_FIELDS = ['state', 'ready_done', 'cause', 'reject', 'reject_cmd', 'fault_axis', 'fault_code', 'flags', 'trip_mask', 'reject_count', 'progress']
RcmStatus = namedtuple("RcmStatus", RCM_STATUS_FIELDS)
RcmStatus.__new__.__defaults__ = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,)

def pack_rcm_status(rec):
    return struct.pack(RCM_STATUS_FMT, *rec)

def unpack_rcm_status(buf, offset=0):
    return RcmStatus(*struct.unpack_from(RCM_STATUS_FMT, buf, offset))
