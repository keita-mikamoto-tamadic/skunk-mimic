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
