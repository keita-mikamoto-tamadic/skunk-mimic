# Do not edit!
"""AUTO-GENERATED from src/data_format/axis_data.json by tools/gen_data_format.py.

DO NOT EDIT. 再生成: python3 tools/gen_data_format.py
"""
import struct
from collections import namedtuple

AXIS_REF_FMT = "<B7xdddddddd"
AXIS_REF_SIZE = struct.calcsize(AXIS_REF_FMT)  # 72
AXIS_REF_FIELDS = ['motor_state', 'ref_val', 'ref_val_1', 'ref_val_2', 'kp_scale', 'kv_scale', 'velocity_limit', 'accel_limit', 'torque_limit']
AxisRef = namedtuple("AxisRef", AXIS_REF_FIELDS)
AxisRef.__new__.__defaults__ = (0, 0, 0, 0, 0, 0, 0, 0, 0,)

def pack_axis_ref(rec):
    return struct.pack(AXIS_REF_FMT, *rec)

def unpack_axis_ref(buf, offset=0):
    return AxisRef(*struct.unpack_from(AXIS_REF_FMT, buf, offset))

AXIS_ACT_FMT = "<dddddBBB5x"
AXIS_ACT_SIZE = struct.calcsize(AXIS_ACT_FMT)  # 48
AXIS_ACT_FIELDS = ['position', 'velocity', 'torque', 'cur_d', 'cur_q', 'fault', 'mode', 'silent_ticks']
AxisAct = namedtuple("AxisAct", AXIS_ACT_FIELDS)
AxisAct.__new__.__defaults__ = (0, 0, 0, 0, 0, 0, 0, 0,)

def pack_axis_act(rec):
    return struct.pack(AXIS_ACT_FMT, *rec)

def unpack_axis_act(buf, offset=0):
    return AxisAct(*struct.unpack_from(AXIS_ACT_FMT, buf, offset))

AXIS_FEEDFORWARD_FMT = "<d"
AXIS_FEEDFORWARD_SIZE = struct.calcsize(AXIS_FEEDFORWARD_FMT)  # 8
AXIS_FEEDFORWARD_FIELDS = ['torque']
AxisFeedforward = namedtuple("AxisFeedforward", AXIS_FEEDFORWARD_FIELDS)
AxisFeedforward.__new__.__defaults__ = (0,)

def pack_axis_feedforward(rec):
    return struct.pack(AXIS_FEEDFORWARD_FMT, *rec)

def unpack_axis_feedforward(buf, offset=0):
    return AxisFeedforward(*struct.unpack_from(AXIS_FEEDFORWARD_FMT, buf, offset))

AXIS_GAIN_FMT = "<dd"
AXIS_GAIN_SIZE = struct.calcsize(AXIS_GAIN_FMT)  # 16
AXIS_GAIN_FIELDS = ['kp_scale', 'kd_scale']
AxisGain = namedtuple("AxisGain", AXIS_GAIN_FIELDS)
AxisGain.__new__.__defaults__ = (0, 0,)

def pack_axis_gain(rec):
    return struct.pack(AXIS_GAIN_FMT, *rec)

def unpack_axis_gain(buf, offset=0):
    return AxisGain(*struct.unpack_from(AXIS_GAIN_FMT, buf, offset))

SETTINGS_REQUEST_FMT = "<BBB1xI"
SETTINGS_REQUEST_SIZE = struct.calcsize(SETTINGS_REQUEST_FMT)  # 8
SETTINGS_REQUEST_FIELDS = ['device_id', 'cmd', 'param_index', 'value']
SettingsRequest = namedtuple("SettingsRequest", SETTINGS_REQUEST_FIELDS)
SettingsRequest.__new__.__defaults__ = (0, 0, 0, 0,)

def pack_settings_request(rec):
    return struct.pack(SETTINGS_REQUEST_FMT, *rec)

def unpack_settings_request(buf, offset=0):
    return SettingsRequest(*struct.unpack_from(SETTINGS_REQUEST_FMT, buf, offset))

SETTINGS_RESULT_FMT = "<BBB1xII"
SETTINGS_RESULT_SIZE = struct.calcsize(SETTINGS_RESULT_FMT)  # 12
SETTINGS_RESULT_FIELDS = ['cmd', 'param_index', 'ok', 'value', 'old_value']
SettingsResult = namedtuple("SettingsResult", SETTINGS_RESULT_FIELDS)
SettingsResult.__new__.__defaults__ = (0, 0, 0, 0, 0,)

def pack_settings_result(rec):
    return struct.pack(SETTINGS_RESULT_FMT, *rec)

def unpack_settings_result(buf, offset=0):
    return SettingsResult(*struct.unpack_from(SETTINGS_RESULT_FMT, buf, offset))

PARAM_SCALARS_FMT = "<IIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIIII"
PARAM_SCALARS_SIZE = struct.calcsize(PARAM_SCALARS_FMT)  # 452
PARAM_SCALARS_FIELDS = ['motor_id', 'device_id', 'rot_dir', 'mech_angle_dir', 'elec_angle_dir', 'mot_pole_pairs', 'gear_enable', 'gear_ratio', 'anyval_pos_offset', 'p_gain_cur', 'i_gain_cur', 'd_gain_cur', 'p_gain_vel', 'i_gain_vel', 'd_gain_vel', 'p_gain_pos', 'i_gain_pos', 'd_gain_pos', 'cur_q_mx', 'cur_q_mn', 'trq_out_mx', 'trq_out_mn', 'velocity_limit', 'accel_limit', 'pos_out_mx', 'pos_out_mn', 'imp_kp', 'imp_kd', 'torq_const', 'multiturn_bit', 'multiturn_dir', 'vernier_rev', 'vernier_offset', 'filter_reg1', 'filter_reg2', 'control_reg', 'inertia', 'static_friction', 'viscous_friction', 'back_emf_const', 'phase_resistance', 'phase_ld', 'phase_lq', 'free1', 'free2', 'free3', 'free4', 'coulomb_friction', 'stribeck_velocity', 'elec_angle_ofs']
PARAM_SCALARS_WIRE_INDEX = {'motor_id': 0, 'device_id': 1, 'rot_dir': 2, 'mech_angle_dir': 3, 'elec_angle_dir': 4, 'mot_pole_pairs': 5, 'gear_enable': 6, 'gear_ratio': 7, 'anyval_pos_offset': 9, 'p_gain_cur': 10, 'i_gain_cur': 11, 'd_gain_cur': 12, 'p_gain_vel': 13, 'i_gain_vel': 14, 'd_gain_vel': 15, 'p_gain_pos': 16, 'i_gain_pos': 17, 'd_gain_pos': 18, 'cur_q_mx': 19, 'cur_q_mn': 20, 'trq_out_mx': 21, 'trq_out_mn': 22, 'velocity_limit': 23, 'accel_limit': 24, 'pos_out_mx': 25, 'pos_out_mn': 26, 'imp_kp': 27, 'imp_kd': 28, 'torq_const': 29, 'multiturn_bit': 30, 'multiturn_dir': 31, 'vernier_rev': 32, 'vernier_offset': 33, 'filter_reg1': 34, 'filter_reg2': 35, 'control_reg': 36, 'inertia': 37, 'static_friction': 38, 'viscous_friction': 39, 'back_emf_const': 40, 'phase_resistance': 41, 'phase_ld': 42, 'phase_lq': 43, 'free1': 44, 'free2': 45, 'free3': 46, 'free4': 47, 'coulomb_friction': 48, 'stribeck_velocity': 49, 'elec_angle_ofs': 8}
PARAM_SCALARS_WIRE_REPR = {'motor_id': 'uint32', 'device_id': 'uint32', 'rot_dir': 'uint32', 'mech_angle_dir': 'uint32', 'elec_angle_dir': 'uint32', 'mot_pole_pairs': 'uint32', 'gear_enable': 'uint32', 'gear_ratio': 'float', 'anyval_pos_offset': 'float', 'p_gain_cur': 'float', 'i_gain_cur': 'float', 'd_gain_cur': 'float', 'p_gain_vel': 'float', 'i_gain_vel': 'float', 'd_gain_vel': 'float', 'p_gain_pos': 'float', 'i_gain_pos': 'float', 'd_gain_pos': 'float', 'cur_q_mx': 'float', 'cur_q_mn': 'float', 'trq_out_mx': 'float', 'trq_out_mn': 'float', 'velocity_limit': 'float', 'accel_limit': 'float', 'pos_out_mx': 'float', 'pos_out_mn': 'float', 'imp_kp': 'float', 'imp_kd': 'float', 'torq_const': 'float', 'multiturn_bit': 'uint32', 'multiturn_dir': 'uint32', 'vernier_rev': 'float', 'vernier_offset': 'float', 'filter_reg1': 'uint32', 'filter_reg2': 'uint32', 'control_reg': 'uint32', 'inertia': 'float', 'static_friction': 'float', 'viscous_friction': 'float', 'back_emf_const': 'float', 'phase_resistance': 'float', 'phase_ld': 'float', 'phase_lq': 'float', 'free1': 'float', 'free2': 'float', 'free3': 'float', 'free4': 'float', 'coulomb_friction': 'float', 'stribeck_velocity': 'float', 'elec_angle_ofs': 'uint32'}
ParamScalars = namedtuple("ParamScalars", PARAM_SCALARS_FIELDS)
ParamScalars.__new__.__defaults__ = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, (),)

PARAM_SCALARS_COUNTS = [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 64]
def pack_param_scalars(rec):
    flat = []
    for v, c in zip(rec, PARAM_SCALARS_COUNTS):
        flat.extend(v) if c > 1 else flat.append(v)
    return struct.pack(PARAM_SCALARS_FMT, *flat)

def unpack_param_scalars(buf, offset=0):
    flat = struct.unpack_from(PARAM_SCALARS_FMT, buf, offset)
    vals = []; pos = 0
    for c in PARAM_SCALARS_COUNTS:
        if c > 1: vals.append(flat[pos:pos + c]); pos += c
        else: vals.append(flat[pos]); pos += 1
    return ParamScalars(*vals)

CAPTURE_REQUEST_FMT = "<BB2xIff"
CAPTURE_REQUEST_SIZE = struct.calcsize(CAPTURE_REQUEST_FMT)  # 16
CAPTURE_REQUEST_FIELDS = ['device_id', 'channel', 'num_samples', 'cur_d', 'cur_q']
CaptureRequest = namedtuple("CaptureRequest", CAPTURE_REQUEST_FIELDS)
CaptureRequest.__new__.__defaults__ = (0, 0, 0, 0, 0,)

def pack_capture_request(rec):
    return struct.pack(CAPTURE_REQUEST_FMT, *rec)

def unpack_capture_request(buf, offset=0):
    return CaptureRequest(*struct.unpack_from(CAPTURE_REQUEST_FMT, buf, offset))

CAPTURE_RESULT_FMT = "<BB2xIffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffffff"
CAPTURE_RESULT_SIZE = struct.calcsize(CAPTURE_RESULT_FMT)  # 1608
CAPTURE_RESULT_FIELDS = ['ok', 'channel', 'count', 'data']
CaptureResult = namedtuple("CaptureResult", CAPTURE_RESULT_FIELDS)
CaptureResult.__new__.__defaults__ = (0, 0, 0, (),)

CAPTURE_RESULT_COUNTS = [1, 1, 1, 400]
def pack_capture_result(rec):
    flat = []
    for v, c in zip(rec, CAPTURE_RESULT_COUNTS):
        flat.extend(v) if c > 1 else flat.append(v)
    return struct.pack(CAPTURE_RESULT_FMT, *flat)

def unpack_capture_result(buf, offset=0):
    flat = struct.unpack_from(CAPTURE_RESULT_FMT, buf, offset)
    vals = []; pos = 0
    for c in CAPTURE_RESULT_COUNTS:
        if c > 1: vals.append(flat[pos:pos + c]); pos += c
        else: vals.append(flat[pos]); pos += 1
    return CaptureResult(*vals)
