# -*- coding: utf-8 -*-
# Thirdparty
import os
import copy
import platform
import ctypes
import math
import time
import threading
import numpy
from enum import Enum


CHARP = ctypes.c_char_p
CHAR = ctypes.c_char
BYTE = ctypes.c_ubyte
DWORD = ctypes.c_ulong
WORD = ctypes.c_ushort
SHORT = ctypes.c_short
BOOL = ctypes.c_bool
INT = ctypes.c_int
UINT = ctypes.c_uint
POINTER = ctypes.c_void_p
FLOAT = ctypes.c_float
LONG = ctypes.c_long
INT32_T = ctypes.c_int32
INT16_T = ctypes.c_int16
DOUBLE = ctypes.c_double


# DLL Handle
_JAKAAPI = None


sysstr = platform.system()
if sysstr != "Windows":
    _JAKAAPI = ctypes.CDLL(os.path.abspath(os.path.join(os.path.dirname(__file__),
                                                        'linux',
                                                        'libs',
                                                        'libjakaAPI.so')))


ERR_SUCC = 0
ERR_FUCTION_CALL_ERROR = 2      # interface error or controller not support
ERR_INVALID_HANDLER = -1        # invalid handler
ERR_INVALID_PARAMETER = -2      # invalid parameter
ERR_COMMUNICATION_ERR = -3      # fail to connect
ERR_KINE_INVERSE_ERR = -4       # kine_inverse error
ERR_EMERGENCY_PRESSED = -5      # e-stop
ERR_NOT_POWERED = -6            # not power on
ERR_NOT_ENABLED = -7            # not enable
ERR_DISABLE_SERVOMODE = -8      # not in servo mode
ERR_NOT_OFF_ENABLE = -9         # must turn off enable before power off
ERR_PROGRAM_IS_RUNNING = -10    # cannot operate, program is running
ERR_CANNOT_OPEN_FILE = -11      # cannot open file, or file doesn't exist
ERR_MOTION_ABNORMAL = -12       # motion abnormal
ERR_FTP_PERFORM = -14           # ftp error
ERR_VALUE_OVERSIZE = -15        # socket msg or value oversize
ERR_KINE_FORWARD = -16          # kine_forward error
ERR_EMPTY_FOLDER = -17          # not support empty folder
ERR_PROTECTIVE_STOP = -20       # protective stop
ERR_EMERGENCY_STOP = -21        # protective stop
ERR_SOFT_LIMIT = -22            # on soft limit
ERR_CMD_ENCODE = -30            # fail to encode cmd string
ERR_CMD_DECODE = -31            # fail to decode cmd string
ERR_UNCOMPRESS = -32            # fail to uncompress port 10004 string
ERR_MOVEL = -40                 # move linear error
ERR_MOVEJ = -41                 # move joint error
ERR_MOVEC = -42                 # move circular error
ERR_MOTION_TIMEOUT = -50        # block_wait timeout


# Enum
# 程序运行状态枚举类型
class ProgramState(int, Enum):
    PROGRAM_IDLE = 0        # 机械臂停止运行
    PROGRAM_RUNNING = 1     # 机械臂正在运行
    PROGRAM_PAUSED = 2      # 机械臂暂停


# 坐标系选择枚举类型
class CoordType(int, Enum):
    COORD_BASE = 0      # 基坐标系
    COORD_JOINT = 1     # 关节空间
    COORD_TOOL = 2      # 工具坐标系


# 运动模式枚举
class MoveMode(int, Enum):
    ABS = 0         # 绝对运动
    INCR = 1        # 增量运动
    CONTINUE = 2    # 连续运动


# IO 类型枚举
class IOType(int, Enum):
    IO_CABINET = 0  # 控制柜面板 IO
    IO_TOOL = 1     # 工具 IO
    IO_EXTEND = 2   # 扩展 IO
    IO_REALY = 3   # 继电器IO，目前仅CAB V3支持DO
    IO_MODBUS_SLAVE = 4   # Modbus从站IO,从0索引
    IO_PROFINET_SLAVE = 5   # Profinet从站IO,从0索引
    IO_EIP_SLAVE = 6   # ETHRENET/IP从站IO,从0索引


# collision option setting type
class CollisionOptionSettingType(int, Enum):
    CollitionOption_ALL = 0
    CollitionOption_Method = 1
    CollitionOption_ReactionType = 2
    CollitionOption_ReboundAngle = 3


# 网络异常机器人运动自动终止类型枚举
class ProcessType(int, Enum):
    MOT_KEEP = 0
    MOT_PAUSE = 1
    MOT_ABORT = 2


# Structure
# 笛卡尔空间位置数据类型
class CartesianTran(ctypes.Structure):
    _fields_ = [
        ("x", DOUBLE),      # x 轴坐标，单位 mm
        ("y", DOUBLE),      # y 轴坐标，单位 mm
        ("z", DOUBLE),      # z 轴坐标，单位 mm
    ]

    @property
    def fields(self):
        return self._fields_


# 欧拉角姿态数据类型
class Rpy(ctypes.Structure):
    _fields_ = [
        ("rx", DOUBLE),      # 绕固定轴 X 旋转角度，单位：rad
        ("ry", DOUBLE),      # 绕固定轴 Y 旋转角度，单位：rad
        ("rz", DOUBLE),      # 绕固定轴 Z 旋转角度，单位：rad
    ]

    @property
    def fields(self):
        return self._fields_


# 四元数姿态数据类型
class Quaternion(ctypes.Structure):
    _fields_ = [
        ("s", DOUBLE),
        ("x", DOUBLE),
        ("y", DOUBLE),
        ("z", DOUBLE),
    ]

    @property
    def fields(self):
        return self._fields_


# 笛卡尔空间位姿类型
class CartesianPose(ctypes.Structure):
    _fields_ = [
        ("tran", CartesianTran),    # 笛卡尔空间位置
        ("rpy", Rpy),               # 笛卡尔空间姿态
    ]

    @property
    def fields(self):
        return self._fields_


# 旋转矩阵数据类型
class RotMatrix(ctypes.Structure):
    _fields_ = [
        ("x", CartesianTran),   # x 轴列分量
        ("y", CartesianTran),   # y 轴列分量
        ("z", CartesianTran),   # z 轴列分量
    ]

    @property
    def fields(self):
        return self._fields_


# 系统监测数据类型
class SystemMonitorData(ctypes.Structure):
    _fields_ = [
        ("scbMajorVersion", INT),           # scb 主版本号
        ("scbMinorVersion", INT),           # scb 次版本号
        ("cabTemperature", INT),            # 控制柜温度
        ("robotAveragePower", DOUBLE),      # 控制柜总线平均功率
        ("robotAverageCurrent", DOUBLE),    # 控制柜总线平均电流
        ("instCurrent", DOUBLE * 6),        # 机械臂 6 个关节轴的瞬时电流
        ("instVoltage", DOUBLE * 6),        # 机械臂 6 个关节轴的瞬时电压
        ("instTemperature", DOUBLE * 6),    # 机械臂 6 个关节轴的瞬时温度
    ]

    @property
    def fields(self):
        return self._fields_


# 负载数据类型
class PayLoad(ctypes.Structure):
    _fields_ = [
        ("mass", DOUBLE),               # 负载质量，单位：kg
        ("centroid", CartesianTran),    # 负载质心, 单位：mm
    ]

    @property
    def fields(self):
        return self._fields_


# 关节位置数据类型
class JointValue(ctypes.Structure):
    _fields_ = [
        ("jVal", DOUBLE * 6),   # 6 关节位置值，单位：rad
    ]

    @property
    def fields(self):
        return self._fields_


# collision option
class CollisionOption(ctypes.Structure):
    _fields_ = [
        ("collisionMethod", INT),
        ("reactionType", INT),
        ("reboundAngle", FLOAT),
    ]

    @property
    def fields(self):
        return self._fields_


# 机械臂状态数据
class RobotState(ctypes.Structure):
    _fields_ = [
        ("estoped", DOUBLE),        # 是否急停
        ("poweredOn", DOUBLE),      # 是否打开电源
        ("servoEnabled", DOUBLE),   # 是否使能
    ]

    @property
    def fields(self):
        return self._fields_


# 机械臂力矩数据类型
class TorqueValue(ctypes.Structure):
    _fields_ = [
        ("jTorque", DOUBLE * 6),    # 各关节力矩值，单位：N
    ]

    @property
    def fields(self):
        return self._fields_


# 机器人关节监测数据
class JointMonitorData(ctypes.Structure):
    _fields_ = [
        ("instCurrent", DOUBLE),        # 瞬时电流
        ("instVoltage", DOUBLE),        # 瞬时电压
        ("instTemperature", DOUBLE),    # 瞬时温度
        ("instVel", DOUBLE),            # 瞬时速度 控制器 1.7.0.20 及以上
        ("instTorq", DOUBLE),           # 瞬时力矩
    ]

    @property
    def fields(self):
        return self._fields_


# EXtio数据
class Io_group(ctypes.Structure):
    _fields_ = [
        ("din", INT * 256),       # 瞬时电流
        ("dout", INT * 256),      # 瞬时电压
        ("ain", DOUBLE * 256),    # 瞬时温度
        ("aout", DOUBLE * 256),   # 瞬时速度 控制器 1.7.0.20 及以上
    ]

    @property
    def fields(self):
        return self._fields_


# 机械臂监测数据类型
class RobotMonitorData(ctypes.Structure):
    _fields_ = [
        ("scbMajorVersion", INT),                       # scb 主版本号
        ("scbMinorVersion", INT),                       # scb 次版本号
        ("cabTemperature", INT),                        # 控制柜温度
        ("robotAveragePower", DOUBLE),                  # 控制柜总线平均功率
        ("robotAverageCurrent", DOUBLE),                # 控制柜总线平均电流
        ("jointMonitorData", JointMonitorData * 6),     # 机械臂 6 个关节的监测数据
    ]

    @property
    def fields(self):
        return self._fields_


# 力矩传感器监测数据类型
class TorqSensorMonitorData(ctypes.Structure):
    _fields_ = [
        ("ip", CHAR * 20),              # 力矩传感器 ip 地址
        ("port", INT),                  # 力矩传感器端口号
        ("payLoad", PayLoad),           # 工具负载
        ("status", INT),                # 力矩传感器状态
        ("errcode", INT),               # 力矩传感器异常错误码
        ("actTorque", DOUBLE * 6),      # 力矩传感器实际接触力值
        ("torque", DOUBLE * 6),         # 力矩传感器原始读数值
        ("realTorque", DOUBLE * 6),     # 力矩传感器实际接触力值（不随初始化选项变化）
    ]

    @property
    def fields(self):
        return self._fields_


# 机器人状态监测数据,使用 get_robot_status 函数更新机器人状态数据
class RobotStatus(ctypes.Structure):
    _fields_ = [
        ("errcode", INT),                                       # 机器人运行出错时错误编号，0 为运行正常，其它为运行异常
        ("inpos", INT),                                         # 机器人运动是否到位标志，0 为没有到位，1 为运动到位
        ("powered_on", INT),                                    # 机器人是否上电标志，0 为没有上电，1 为上电
        ("enabled", INT),                                       # 机器人是否使能标志，0 为没有使能，1 为使能
        ("rapidrate", DOUBLE),                                  # 机器人运动倍率
        ("protective_stop", INT),                               # 机器人是否检测到碰撞，0 为没有检测到碰撞，1 为检测到碰撞
        ("emergency_stop", INT),                                # 机器人是否急停，0 为没有急停，1 为急停
        ("dout", INT * 256),                                    # 机器人控制柜数字输出信号,dout[0]为信号的个数
        ("ain", DOUBLE * 256),                                  # 机器人控制柜模拟输入信号,ain[0]为信号的个数
        ("aout", DOUBLE * 256),                                 # 机器人控制柜模拟输出信号,aout[0]为信号的个数
        ("tio_dout", INT * 16),                                 # 机器人末端工具数字输出信号,tio_dout[0]为信号的个数
        ("tio_din", INT * 16),                                  # 机器人末端工具数字输入信号,tio_din[0]为信号的个数
        ("tio_ain", DOUBLE * 16),                               # 机器人末端工具模拟输入信号,tio_ain[0]为信号的个数
        ("tio_key", INT * 3),                                   # 机器人末端工具按钮 [0]free;[1]point; [2]pause_resume;
        ("extio", Io_group),                                    # 机器人外部应用IO
        ("modbus_slave", Io_group),                             # 机器人Modbus从站
        ("profinet_slave", Io_group),                           # 机器人Profinet从站
        ("eip_slave", Io_group),                                # 机器人Ethernet/IP从站
        ("current_tool_id", UINT),                              # 机器人目前使用的工具坐标系id
        ("cartesiantran_position", DOUBLE * 6),                 # 机器人末端所在的笛卡尔空间位置
        ("joint_position", DOUBLE * 6),                         # 机器人关节空间位置
        ("on_soft_limit", UINT),                                # 机器人是否处于限位，0为没有触发限位保护，1为触发限位保护
        ("current_user_id", UINT),                              # 机器人目前使用的用户坐标系id
        ("drag_status", INT),                                   # 机器人是否处于拖拽状态，0为没有处于拖拽状态，1为处于拖拽状态
        ("robot_monitor_data", RobotMonitorData),               # 机器人状态监测数据
        ("torq_sensor_monitor_data", TorqSensorMonitorData),    # 机器人力矩传感器状态监测数据
        ("is_socket_connect", INT),                             # sdk与控制器连接通道是否正常，0为连接通道异常，1为连接通道正常
    ]

    @property
    def fields(self):
        return self._fields_


# 机械臂错误码数据类型
class ErrorCode(ctypes.Structure):
    _fields_ = [
        ("code", LONG),     # 错误码编号
        ("message", CHAR * 120),   # 错误码对应提示信息
    ]

    @property
    def fields(self):
        return self._fields_


# 轨迹复现配置参数存储数据类型
class TrajTrackPara(ctypes.Structure):
    _fields_ = [
        ("xyz_interval", DOUBLE),   # 空间位置采集精度
        ("rpy_interval", DOUBLE),   # 姿态采集精度
        ("vel", DOUBLE),            # 执行脚本运行速度
        ("acc", DOUBLE),            # 执行脚本运行加速度
    ]

    @property
    def fields(self):
        return self._fields_


# 多个字符串存储数据类型
class MultStrStorType(ctypes.Structure):
    _fields_ = [
        ("len", DOUBLE),   # 空间位置采集精度
        ("name", (CHAR * 256) * 256),   # 姿态采集精度
    ]

    @property
    def fields(self):
        return self._fields_


# 运动参数可选项
class OptionalCond(ctypes.Structure):
    _fields_ = [
        ("executingLineId", INT),   # 控制命令id编号
    ]

    @property
    def fields(self):
        return self._fields_


# 柔顺控制参数类型
class AdmitCtrlType(ctypes.Structure):
    _fields_ = [
        ("opt", INT),   # 柔顺方向，可选值为 1 2 3 4 5 6分别对应 fx fy fz mx my mz,0代表没有勾选
        ("ft_user", DOUBLE),  # 用户用多大的力才能让机器人的沿着某个方向以最大速度进行运动
        ("ft_rebound", DOUBLE),  # 回弹力:机器人回到初始状态的能力
        ("ft_constant", DOUBLE),  # 恒力
        ("ft_normal_track", INT),  # 法向跟踪是否开启，0为没有开启，1为开启
    ]

    @property
    def fields(self):
        return self._fields_


# 机器人柔顺控制参数类型
class RobotAdmitCtrl(ctypes.Structure):
    _fields_ = [
        ("admit_ctrl", AdmitCtrlType * 6),
    ]

    @property
    def fields(self):
        return self._fields_


# 速度柔顺控制等级和比率等级设置
# 速度柔顺控制分三个等级，并且  1>rate1>rate2>rate3>rate4>0
# 等级为1时，只能设置rate1,rate2两个等级。rate3,rate4的值为0
# 等级为2时，只能设置rate1,rate2，rate3 三个等级。rate4的值为0
# 等级为3时，能设置 rate1,rate2，rate3,rate4 4个等级
class VelCom(ctypes.Structure):
    _fields_ = [
        ("vc_level", INT),      # 速度柔顺控制等级
        ("rate1", DOUBLE),      # 比率1等级
        ("rate2", DOUBLE),      # 比率2等级
        ("rate3", DOUBLE),      # 比率3等级
        ("rate4", DOUBLE),      # 比率4等级
    ]

    @property
    def fields(self):
        return self._fields_


# 力传感器的受力分量和力矩分量
class FTxyz(ctypes.Structure):
    _fields_ = [
        ("fx", INT),        # 沿x轴受力分量
        ("fY", DOUBLE),     # 沿y轴受力分量
        ("fZ", DOUBLE),     # 沿z轴受力分量
        ("tx", DOUBLE),     # 绕x轴力矩分量
        ("ty", DOUBLE),     # 绕y轴力矩分量
        ("tz", DOUBLE),     # 绕z轴力矩分量
    ]

    @property
    def fields(self):
        return self._fields_


# DH参数
class DHParam(ctypes.Structure):
    _fields_ = [
        ("alpha", DOUBLE * 6),
        ("a", DOUBLE * 6),
        ("d", DOUBLE * 6),
        ("joint_homeoff", DOUBLE * 6),
    ]

    @property
    def fields(self):
        return self._fields_


# rs485信号量参数
class SignInfo(ctypes.Structure):
    _fields_ = [
        ("sig_name", CHAR * 20),    # 标识名
        ("chn_id", INT),            # RS485通道ID
        ("sig_type", INT),          # 信号量类型
        ("sig_addr", INT),          # 寄存器地址
        ("value", INT),             # 值  设置时无效
        ("frequency", INT),         # 信号量在控制器内部刷新频率不大于10
    ]

    @property
    def fields(self):
        return self._fields_


# rs485RTU配置参数
class ModRtuComm(ctypes.Structure):
    _fields_ = [
        ("chn_id", CHAR * 20),  # RS485通道ID  查询时chn_id作为输入参数
        ("slaveId", INT),       # 当通道模式设置为Modbus RTU时，需额外指定Modbus从站节点ID，其余模式可忽略
        ("baudrate", INT),      # 波特率4800,9600,14400,19200,38400,57600,115200,230400
        ("databit", INT),       # 数据位7，8
        ("stopbit", INT),       # 停止位1，2
        ("parity", INT),        # 校验位78-> 无校验 79->奇校验 69->偶校验
    ]

    @property
    def fields(self):
        return self._fields_


def struct2dict(struct):
    """
        Convert a structure to a dict
    """
    _sf = struct.fields
    _dict = {}
    for (_fn, _ft) in _sf:
        _v = struct.__getattribute__(_fn)
        if (type(_v)) == bytes:
            _v = _v.decode("utf-8")
        if (type(_v)) in [CartesianTran, Rpy, Quaternion,
                          CartesianPose, RotMatrix,
                          SystemMonitorData, PayLoad, JointValue,
                          CollisionOption, RobotState, TorqueValue,
                          JointMonitorData, Io_group, RobotMonitorData,
                          TorqSensorMonitorData, RobotStatus, ErrorCode,
                          TrajTrackPara, MultStrStorType, OptionalCond,
                          AdmitCtrlType, RobotAdmitCtrl, VelCom, FTxyz,
                          DHParam, SignInfo, ModRtuComm]:
            _v = struct2dict(_v)
        if isinstance(_v, ctypes.Array):
            _vl = list()
            for _vi in _v:
                if (type(_vi)) == bytes:
                    _vi = _vi.decode("utf-8")
                if (type(_vi)) in [CartesianTran, Rpy, Quaternion,
                                   CartesianPose, RotMatrix,
                                   SystemMonitorData, PayLoad, JointValue,
                                   CollisionOption, RobotState, TorqueValue,
                                   JointMonitorData, Io_group, RobotMonitorData,
                                   TorqSensorMonitorData, RobotStatus, ErrorCode,
                                   TrajTrackPara, MultStrStorType, OptionalCond,
                                   AdmitCtrlType, RobotAdmitCtrl, VelCom, FTxyz,
                                   DHParam, SignInfo, ModRtuComm]:
                    _vi = struct2dict(_vi)
                _vl.append(_vi)
            _v = _vl
        _dict[_fn] = _v
    return _dict


# Callback
# 机械臂回调函数指针
CallBackFuncType = ctypes.CFUNCTYPE(None, INT)


class JakaAPI:
    def __init__(self):
        pass

    # ///////////////////////////////////////////////////////////
    # Jaka API function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def login_in(ip):
        """
            连接机械臂控制器，该接口启动成功，是其他接口调用的基础

            :param ip: 控制器ip地址

            :return:
        """
        create_handler = _JAKAAPI.create_handler
        create_handler.argtypes = [CHARP, ctypes.POINTER(INT)]
        create_handler.restype = INT
        _handle = INT(0)
        errno = create_handler(ip.encode("utf-8"), ctypes.pointer(_handle))
        return errno, _handle.value

    @staticmethod
    def login_out(handle):
        """
            断开控制器连接

            :param handle: 机器人控制句柄

            :return:
        """
        destory_handler = _JAKAAPI.destory_handler
        destory_handler.argtypes = [ctypes.POINTER(INT)]
        destory_handler.restype = INT
        _handle = INT(handle)
        return destory_handler(ctypes.pointer(_handle))

    @staticmethod
    def power_on(handle):
        """
            打开机械臂电源

            :param handle: 机器人控制句柄

            :return:
        """
        power_on = _JAKAAPI.power_on
        power_on.argtypes = [ctypes.POINTER(INT)]
        power_on.restype = INT
        _handle = INT(handle)
        return power_on(ctypes.pointer(_handle))

    @staticmethod
    def power_off(handle):
        """
            关闭机器人电源

            :param handle: 机器人控制句柄

            :return:
        """
        power_off = _JAKAAPI.power_off
        power_off.argtypes = [ctypes.POINTER(INT)]
        power_off.restype = INT
        _handle = INT(handle)
        return power_off(ctypes.pointer(_handle))

    @staticmethod
    def shut_down(handle):
        """
            机器人控制柜关机

            :param handle: 机器人控制句柄

            :return:
        """
        shut_down = _JAKAAPI.shut_down
        shut_down.argtypes = [ctypes.POINTER(INT)]
        shut_down.restype = INT
        _handle = INT(handle)
        return shut_down(ctypes.pointer(_handle))

    @staticmethod
    def enable_robot(handle):
        """
            控制机器人上使能

            :param handle: 机器人控制句柄

            :return:
        """
        enable_robot = _JAKAAPI.enable_robot
        enable_robot.argtypes = [ctypes.POINTER(INT)]
        enable_robot.restype = INT
        _handle = INT(handle)
        return enable_robot(ctypes.pointer(_handle))

    @staticmethod
    def disable_robot(handle):
        """
            控制机器人下使能

            :param handle: 机器人控制句柄

            :return:
        """
        disable_robot = _JAKAAPI.disable_robot
        disable_robot.argtypes = [ctypes.POINTER(INT)]
        disable_robot.restype = INT
        _handle = INT(handle)
        return disable_robot(ctypes.pointer(_handle))

    @staticmethod
    def jog(aj_num, move_mode, coord_type, vel_cmd, pos_cmd):
        # TODO
        pass

    @staticmethod
    def jog_stop():
        # TODO
        pass

    @staticmethod
    def joint_move(handle, joint_pos, move_mode, is_block, speed):
        """
            机器人关节运动

            :param handle: 机器人控制句柄
            :param joint_pos: 机器人关节运动目标位置
            :param move_mode: 指定运动模式：增量运动或绝对运动
            :param is_block: 设置接口是否为阻塞接口，TRUE为阻塞接口 FALSE为非阻塞接口
            :param speed: 机器人关节运动速度，单位：rad/s

            :return:
        """
        joint_move = _JAKAAPI.joint_move
        joint_move.argtypes = [ctypes.POINTER(INT), POINTER, INT, INT, DOUBLE]
        joint_move.restype = INT
        _handle = INT(handle)
        _joint_value = JointValue()
        for i in range(len(joint_pos)):
            _joint_value.jVal[i] = joint_pos[i]
        return joint_move(ctypes.pointer(_handle),
                          ctypes.byref(_joint_value),
                          move_mode, is_block, speed)

    @staticmethod
    def linear_move(handle, end_pos, move_mode, is_block, speed):
        """
            机器人末端直线运动

            :param handle: 机器人控制句柄
            :param end_pos: 机器人末端运动目标位置
            :param move_mode: 指定运动模式：增量运动或绝对运动
            :param is_block: 设置接口是否为阻塞接口，TRUE 为阻塞接口 FALSE 为非阻塞接口
            :param speed: 机器人直线运动速度，单位：mm/s

            :return:
        """
        linear_move = _JAKAAPI.linear_move
        linear_move.argtypes = [ctypes.POINTER(INT), POINTER, INT, INT, DOUBLE]
        linear_move.restype = INT
        _handle = INT(handle)
        _cartesian_pose = CartesianPose()
        _cartesian_pose.tran.x = end_pos[0]
        _cartesian_pose.tran.y = end_pos[1]
        _cartesian_pose.tran.z = end_pos[2]
        _cartesian_pose.rpy.rx = end_pos[3]
        _cartesian_pose.rpy.ry = end_pos[4]
        _cartesian_pose.rpy.rz = end_pos[5]
        return linear_move(ctypes.pointer(_handle),
                           ctypes.byref(_cartesian_pose),
                           move_mode, is_block, speed)

    @staticmethod
    def circular_move():
        # TODO
        pass

    @staticmethod
    def servo_move_enable():
        # TODO
        pass

    @staticmethod
    def servo_j():
        # TODO
        pass

    @staticmethod
    def servo_p():
        # TODO
        pass

    @staticmethod
    def set_digital_output(handle, type, index, value):
        """
            设置数字输出变量(DO)的值

            :param handle: 机器人控制句柄
            :param type: DO类型
            :param index: DO索引
            :param value: DO设置值

            :return:
        """
        set_digital_output = _JAKAAPI.set_digital_output
        set_digital_output.argtypes = [ctypes.POINTER(INT), INT, INT, INT]
        set_digital_output.restype = INT
        _handle = INT(handle)
        return set_digital_output(ctypes.pointer(_handle), type, index, value)

    @staticmethod
    def set_analog_output():
        # TODO
        pass

    @staticmethod
    def get_digital_input(handle, type, index):
        """
            查询数字输入(DI)状态

            :param handle: 机器人控制句柄
            :param type: DI类型
            :param index: DI索引

            :return:
        """
        get_digital_input = _JAKAAPI.get_digital_input
        get_digital_input.argtypes = [ctypes.POINTER(INT), INT, INT, ctypes.POINTER(INT)]
        get_digital_input.restype = INT
        _handle = INT(handle)
        _result = INT()
        errno = get_digital_input(ctypes.pointer(_handle), type, index, ctypes.pointer(_result))
        return errno, _result.value

    @staticmethod
    def get_digital_output(handle, type, index):
        """
            查询数字输出(DO)状态

            :param handle: 机器人控制句柄
            :param type: DO类型
            :param index: DO索引

            :return:
        """
        get_digital_output = _JAKAAPI.get_digital_output
        get_digital_output.argtypes = [ctypes.POINTER(INT), INT, INT, ctypes.POINTER(INT)]
        get_digital_output.restype = INT
        _handle = INT(handle)
        _result = INT()
        errno = get_digital_output(ctypes.pointer(_handle), type, index, ctypes.pointer(_result))
        return errno, _result.value

    @staticmethod
    def get_analog_input():
        # TODO
        pass

    @staticmethod
    def get_analog_output():
        # TODO
        pass

    @staticmethod
    def is_extio_running():
        # TODO
        pass

    @staticmethod
    def program_run():
        # TODO
        pass

    @staticmethod
    def program_pause():
        # TODO
        pass

    @staticmethod
    def program_resume():
        # TODO
        pass

    @staticmethod
    def program_abort():
        # TODO
        pass

    @staticmethod
    def program_load():
        # TODO
        pass

    @staticmethod
    def get_loaded_program():
        # TODO
        pass

    @staticmethod
    def get_current_line():
        # TODO
        pass

    @staticmethod
    def get_program_state(handle):
        """
            获取机器人作业程序执行状态

            :param handle: 机器人控制句柄

            :return:
        """
        get_program_state = _JAKAAPI.get_program_state
        get_program_state.argtypes = [ctypes.POINTER(INT), ctypes.POINTER(INT)]
        get_program_state.restype = INT
        _handle = INT(handle)
        _status = INT()
        errno = get_program_state(ctypes.pointer(_handle), ctypes.pointer(_status))
        return errno, _status.value

    @staticmethod
    def set_rapidrate():
        # TODO
        pass

    @staticmethod
    def get_rapidrate():
        # TODO
        pass

    @staticmethod
    def set_tool_data():
        # TODO
        pass

    @staticmethod
    def set_tool_id():
        # TODO
        pass

    @staticmethod
    def get_tool_id():
        # TODO
        pass

    @staticmethod
    def get_tool_data():
        # TODO
        pass

    @staticmethod
    def set_user_frame_data():
        # TODO
        pass

    @staticmethod
    def set_user_frame_id():
        # TODO
        pass

    @staticmethod
    def get_user_frame_id():
        # TODO
        pass

    @staticmethod
    def get_user_frame_data():
        # TODO
        pass

    @staticmethod
    def drag_mode_enable():
        # TODO
        pass

    @staticmethod
    def is_in_drag_mode():
        # TODO
        pass

    @staticmethod
    def get_robot_state():
        # TODO
        pass

    @staticmethod
    def get_tcp_position():
        # TODO
        pass

    @staticmethod
    def get_joint_position(handle):
        """
            获取当前机器人的六个关节角度值

            :param handle: 机器人控制句柄

            :return:
        """
        get_joint_position = _JAKAAPI.get_joint_position
        get_joint_position.argtypes = [ctypes.POINTER(INT), POINTER]
        get_joint_position.restype = INT
        _handle = INT(handle)
        _joint_value = JointValue()
        errno = get_joint_position(ctypes.pointer(_handle), ctypes.byref(_joint_value))
        return errno, list(_joint_value.jVal)

    @staticmethod
    def is_in_collision():
        # TODO
        pass

    @staticmethod
    def is_on_limit():
        # TODO
        pass

    @staticmethod
    def is_in_pos():
        # TODO
        pass

    @staticmethod
    def set_in_pos_thresholding():
        # TODO
        pass

    @staticmethod
    def get_in_pos_thresholding():
        # TODO
        pass

    @staticmethod
    def collision_recover():
        # TODO
        pass

    @staticmethod
    def clear_error(handle):
        """
            错误状态清除

            :param handle: 机器人控制句柄

            :return:
        """
        clear_error = _JAKAAPI.clear_error
        clear_error.argtypes = [ctypes.POINTER(INT)]
        clear_error.restype = INT
        _handle = INT(handle)
        return clear_error(ctypes.pointer(_handle))

    @staticmethod
    def set_collision_level(handle, level):
        """
            设置机器人碰撞等级

            :param handle: 机器人控制句柄
            :param level: 碰撞等级，等级0-5 ，0为关闭碰撞，
                          1为碰撞阈值25N，2为碰撞阈值50N，3为碰撞阈值75N，4为碰撞阈值100N，5为碰撞阈值125N

            :return:
        """
        set_collision_level = _JAKAAPI.set_collision_level
        set_collision_level.argtypes = [ctypes.POINTER(INT), INT]
        set_collision_level.restype = INT
        _handle = INT(handle)
        return set_collision_level(ctypes.pointer(_handle), level)

    @staticmethod
    def get_collision_level(handle):
        """
            获取机器人碰撞等级

            :param handle: 机器人控制句柄

            :return:
        """
        get_collision_level = _JAKAAPI.get_collision_level
        get_collision_level.argtypes = [ctypes.POINTER(INT), ctypes.POINTER(INT)]
        get_collision_level.restype = INT
        _handle = INT(handle)
        _level = INT()
        errno = get_collision_level(ctypes.pointer(_handle), ctypes.pointer(_level))
        return errno, _level.value

    @staticmethod
    def set_collision_option():
        # TODO
        pass

    @staticmethod
    def kine_inverse(handle, ref_pos, cartesian_pose):
        """
            计算指定位姿在当前工具、当前安装角度以及当前用户坐标系设置下的逆解

            :param handle: 机器人控制句柄
            :param ref_pos: 逆解计算用的参考关节空间位置
            :param cartesian_pose: 笛卡尔空间位姿值

            :return:
        """
        kine_inverse = _JAKAAPI.kine_inverse
        kine_inverse.argtypes = [ctypes.POINTER(INT), POINTER, POINTER, POINTER]
        kine_inverse.restype = INT
        _handle = INT(handle)
        _ref_pos = JointValue()
        for i in range(len(ref_pos)):
            _ref_pos.jVal[i] = ref_pos[i]
        _cartesian_pose = CartesianPose()
        _cartesian_pose.tran.x = cartesian_pose[0]
        _cartesian_pose.tran.y = cartesian_pose[1]
        _cartesian_pose.tran.z = cartesian_pose[2]
        _cartesian_pose.rpy.rx = cartesian_pose[3]
        _cartesian_pose.rpy.ry = cartesian_pose[4]
        _cartesian_pose.rpy.rz = cartesian_pose[5]
        _joint_value = JointValue()
        errno = kine_inverse(ctypes.pointer(_handle),
                             ctypes.byref(_ref_pos),
                             ctypes.byref(_cartesian_pose),
                             ctypes.byref(_joint_value))
        return errno, list(_joint_value.jVal)

    @staticmethod
    def kine_forward(handle, joint_pos):
        """
            计算指定关节位置在当前工具、当前安装角度以及当前用户坐标系设置下的位姿值

            :param handle: 机器人控制句柄
            :param joint_pos: 关节空间位置

            :return:
        """
        kine_forward = _JAKAAPI.kine_forward
        kine_forward.argtypes = [ctypes.POINTER(INT), POINTER, POINTER]
        kine_forward.restype = INT
        _handle = INT(handle)
        _joint_value = JointValue()
        for i in range(len(joint_pos)):
            _joint_value.jVal[i] = joint_pos[i]
        _cartesian_pose = CartesianPose()
        errno = kine_forward(ctypes.pointer(_handle), ctypes.byref(_joint_value), ctypes.byref(_cartesian_pose))
        return errno, [_cartesian_pose.tran.x, _cartesian_pose.tran.y, _cartesian_pose.tran.z,
                       _cartesian_pose.rpy.rx, _cartesian_pose.rpy.ry, _cartesian_pose.rpy.rz]

    @staticmethod
    def rpy_to_rot_matrix():
        # TODO
        pass

    @staticmethod
    def rot_matrix_to_rpy():
        # TODO
        pass

    @staticmethod
    def quaternion_to_rot_matrix():
        # TODO
        pass

    @staticmethod
    def rot_matrix_to_quaternion():
        # TODO
        pass

    @staticmethod
    def set_error_handler(handle, func):
        """
            机器人负载设置

            :param handle: 机器人控制句柄
            :param func: 指向用户定义的函数的函数指针

            :return:
        """
        set_error_handler = _JAKAAPI.set_error_handler
        # set_error_handler.argtypes = [ctypes.POINTER(INT), CallBackFuncType]
        set_error_handler.restype = INT
        _handle = INT(handle)
        return set_error_handler(ctypes.pointer(_handle), func)

    @staticmethod
    def set_payload(handle, mass, centroid):
        """
            机器人负载设置

            :param handle: 机器人控制句柄
            :param mass: 负载质量，单位: kg
            :param centroid: 负载质心坐标[x, y ,z], 单位: mm

            :return:
        """
        set_payload = _JAKAAPI.set_payload
        set_payload.argtypes = [ctypes.POINTER(INT), POINTER]
        set_payload.restype = INT
        _handle = INT(handle)
        _centroid = CartesianTran(centroid[0], centroid[1], centroid[2])
        _payload = PayLoad(mass, _centroid)
        return set_payload(ctypes.pointer(_handle), ctypes.byref(_payload))

    @staticmethod
    def get_payload(handle):
        """
            获取机器人负载数据

            :param handle: 机器人控制句柄

            :return:
        """
        get_payload = _JAKAAPI.get_payload
        get_payload.argtypes = [ctypes.POINTER(INT), POINTER]
        get_payload.restype = INT
        _handle = INT(handle)
        _payload = PayLoad()
        errno = get_payload(ctypes.pointer(_handle), ctypes.byref(_payload))
        return errno, _payload.mass, [_payload.centroid.x,
                                      _payload.centroid.y,
                                      _payload.centroid.z]

    @staticmethod
    def get_sdk_version():
        # TODO
        pass

    @staticmethod
    def get_controller_ip():
        # TODO
        pass

    @staticmethod
    def get_robot_status(handle):
        """
            获取机器人状态数据

            :param handle: 机器人控制句柄

            :return:
        """
        get_robot_status = _JAKAAPI.get_robot_status
        get_robot_status.argtypes = [ctypes.POINTER(INT), POINTER]
        get_robot_status.restype = INT
        _handle = INT(handle)
        _robot_status = RobotStatus()
        errno = get_robot_status(ctypes.pointer(_handle), ctypes.byref(_robot_status))
        return errno, struct2dict(_robot_status)

    @staticmethod
    def motion_abort(handle):
        """
            终止当前机械臂运动

            :param handle: 机器人控制句柄

            :return:
        """
        motion_abort = _JAKAAPI.motion_abort
        motion_abort.argtypes = [ctypes.POINTER(INT)]
        motion_abort.restype = INT
        _handle = INT(handle)
        return motion_abort(ctypes.pointer(_handle))

    @staticmethod
    def set_errorcode_file_path():
        # TODO
        pass

    @staticmethod
    def get_last_error():
        # TODO
        pass

    @staticmethod
    def set_debug_mode():
        # TODO
        pass

    @staticmethod
    def set_traj_config():
        # TODO
        pass

    @staticmethod
    def get_traj_config():
        # TODO
        pass

    @staticmethod
    def set_traj_sample_mode():
        # TODO
        pass

    @staticmethod
    def get_traj_sample_status():
        # TODO
        pass

    @staticmethod
    def get_exist_traj_file_name():
        # TODO
        pass

    @staticmethod
    def rename_traj_file_name():
        # TODO
        pass

    @staticmethod
    def remove_traj_file():
        # TODO
        pass

    @staticmethod
    def generate_traj_exe_file():
        # TODO
        pass

    @staticmethod
    def servo_move_use_none_filter():
        # TODO
        pass

    @staticmethod
    def servo_move_use_joint_LPF():
        # TODO
        pass

    @staticmethod
    def servo_move_use_joint_NLF():
        # TODO
        pass

    @staticmethod
    def servo_move_use_carte_NLF():
        # TODO
        pass

    @staticmethod
    def servo_move_use_joint_MMF():
        # TODO
        pass

    @staticmethod
    def servo_speed_foresight():
        # TODO
        pass

    @staticmethod
    def static_Get_SDK_filepath():
        # TODO
        pass

    @staticmethod
    def get_SDK_filepath():
        # TODO
        pass

    @staticmethod
    def set_SDK_filepath():
        # TODO
        pass

    @staticmethod
    def static_Set_SDK_filepath():
        # TODO
        pass

    @staticmethod
    def set_torsenosr_brand():
        # TODO
        pass

    @staticmethod
    def get_torsenosr_brand():
        # TODO
        pass

    @staticmethod
    def set_torque_sensor_mode():
        # TODO
        pass

    @staticmethod
    def set_admit_ctrl_config():
        # TODO
        pass

    @staticmethod
    def start_torq_sensor_payload_identify():
        # TODO
        pass

    @staticmethod
    def get_torq_sensor_identify_staus():
        # TODO
        pass

    @staticmethod
    def get_torq_sensor_payload_identify_result():
        # TODO
        pass

    @staticmethod
    def set_torq_sensor_tool_payload():
        # TODO
        pass

    @staticmethod
    def get_torq_sensor_tool_payload():
        # TODO
        pass

    @staticmethod
    def enable_admittance_ctrl():
        # TODO
        pass

    @staticmethod
    def set_compliant_type():
        # TODO
        pass

    @staticmethod
    def get_compliant_type():
        # TODO
        pass

    @staticmethod
    def get_admit_ctrl_config():
        # TODO
        pass

    @staticmethod
    def set_torque_sensor_comm():
        # TODO
        pass

    @staticmethod
    def get_torque_sensor_comm():
        # TODO
        pass

    @staticmethod
    def set_torque_sensor_filter():
        # TODO
        pass

    @staticmethod
    def get_torque_sensor_filter():
        # TODO
        pass

    @staticmethod
    def set_torque_sensor_soft_limit():
        # TODO
        pass

    @staticmethod
    def get_torque_sensor_soft_limit():
        # TODO
        pass

    @staticmethod
    def disable_force_control():
        # TODO
        pass

    @staticmethod
    def set_vel_compliant_ctrl():
        # TODO
        pass

    @staticmethod
    def set_compliance_condition():
        # TODO
        pass

    @staticmethod
    def set_network_exception_handle():
        # TODO
        pass

    @staticmethod
    def set_status_data_update_time_interval():
        # TODO
        pass

    @staticmethod
    def set_block_wait_timeout():
        # TODO
        pass

    @staticmethod
    def set_ft_ctrl_frame():
        # TODO
        pass

    @staticmethod
    def get_ft_ctrl_frame():
        # TODO
        pass

    @staticmethod
    def get_dh_param():
        # TODO
        pass

    @staticmethod
    def set_installation_angle():
        # TODO
        pass

    @staticmethod
    def get_installation_angle():
        # TODO
        pass

    @staticmethod
    def set_tio_vout_param():
        # TODO
        pass

    @staticmethod
    def get_tio_vout_param():
        # TODO
        pass

    @staticmethod
    def add_tio_rs_signal():
        # TODO
        pass

    @staticmethod
    def del_tio_rs_signal():
        # TODO
        pass

    @staticmethod
    def send_tio_rs_command():
        # TODO
        pass

    @staticmethod
    def get_rs485_signal_info():
        # TODO
        pass

    @staticmethod
    def set_tio_pin_mode():
        # TODO
        pass

    @staticmethod
    def get_tio_pin_mode():
        # TODO
        pass

    @staticmethod
    def set_rs485_chn_comm():
        # TODO
        pass

    @staticmethod
    def get_rs485_chn_comm():
        # TODO
        pass

    @staticmethod
    def set_rs485_chn_mode():
        # TODO
        pass

    @staticmethod
    def get_rs485_chn_mode():
        # TODO
        pass

    @staticmethod
    def init_ftp_client():
        # TODO
        pass

    @staticmethod
    def init_ftp_client_with_ssl():
        # TODO
        pass

    @staticmethod
    def close_ftp_client():
        # TODO
        pass

    @staticmethod
    def download_file():
        # TODO
        pass

    @staticmethod
    def upload_file():
        # TODO
        pass

    @staticmethod
    def del_ftp_file():
        # TODO
        pass

    @staticmethod
    def rename_ftp_file():
        # TODO
        pass

    @staticmethod
    def get_ftp_dir():
        # TODO
        pass


# if __name__ == "__main__":
#     @CallBackFuncType
#     def robot_event_callback(event):
#         print("robot_event_callback")
#         print("jaka robot_event_callback event: %s" % event)
#
#     _position = [-1.722149709537365, 0.9476469930561969, 2.167405599807393,
#                  3.233100901416754, 1.390279933684479, -0.9817923569984879]
#
#     _pos = [126.50509108902725, 197.66315358393697, 357.45020154740774,
#             1.6835458458046078, 0.9671388168280479, -3.019106808803185]
#
#     _ip = "192.168.193.20"
#     jaka_robot = JakaAPI()
#     _errno, _jaka_handle = jaka_robot.login_in(_ip)
#     print(_errno, _jaka_handle)
#     time.sleep(1)
#     ret = jaka_robot.power_on(_jaka_handle)
#     print("jaka power_on ret: %s" % ret)
#     time.sleep(1)
#     ret = jaka_robot.enable_robot(_jaka_handle)
#     print("jaka enable_robot ret: %s" % ret)
#     time.sleep(1)
#
#     # ret = jaka_robot.set_collision_level(_jaka_handle, 5)
#     # print("jaka set_collision_level ret: %s" % ret)
#     # time.sleep(1)
#     # ret, level = jaka_robot.get_collision_level(_jaka_handle)
#     # print("jaka get_collision_level ret: %s, level: %s" % (ret, level))
#     # time.sleep(1)
#     # ret = jaka_robot.set_collision_level(_jaka_handle, 4)
#     # print("jaka set_collision_level ret: %s" % ret)
#     # time.sleep(1)
#     # ret, level = jaka_robot.get_collision_level(_jaka_handle)
#     # print("jaka get_collision_level ret: %s, level: %s" % (ret, level))
#     # time.sleep(1)
#     #
#     # ret = jaka_robot.set_payload(_jaka_handle, 0.0, [0.0, 0.0, 0.0])
#     # print("jaka set_payload ret: %s" % ret)
#     # time.sleep(1)
#     # ret, mass, centroid = jaka_robot.get_payload(_jaka_handle)
#     # print("jaka get_payload ret: %s, mass: %s, centroid: %s" % (ret, mass, centroid))
#     # time.sleep(1)
#     # ret = jaka_robot.set_payload(_jaka_handle, 0.1, [0.2, 0.3, 0.4])
#     # print("jaka set_payload ret: %s" % ret)
#     # time.sleep(1)
#     # ret, mass, centroid = jaka_robot.get_payload(_jaka_handle)
#     # print("jaka get_payload ret: %s, mass: %s, centroid: %s" % (ret, mass, centroid))
#     # time.sleep(1)
#
#     # ret = jaka_robot.set_error_handler(_jaka_handle, robot_event_callback)
#     # print("jaka set_error_handler ret: %s" % ret)
#     # time.sleep(15)
#     # ret = jaka_robot.clear_error(_jaka_handle)
#     # print("jaka set_error_handler ret: %s" % ret)
#     # time.sleep(1)
#     # ret = jaka_robot.power_on(_jaka_handle)
#     # print("jaka power_on ret: %s" % ret)
#     # time.sleep(1)
#     # ret = jaka_robot.enable_robot(_jaka_handle)
#     # print("jaka enable_robot ret: %s" % ret)
#     # time.sleep(1)
#
#     # ret, result = jaka_robot.get_digital_input(_jaka_handle, IOType.IO_TOOL, 0)
#     # print("jaka get_digital_input ret: %s, result: %s" % (ret, result))
#     # time.sleep(1)
#     # ret, result = jaka_robot.get_digital_output(_jaka_handle, IOType.IO_TOOL, 0)
#     # print("jaka get_digital_output ret: %s, result: %s" % (ret, result))
#     # time.sleep(1)
#     # ret = jaka_robot.set_digital_output(_jaka_handle, IOType.IO_TOOL, 0, 1)
#     # print("jaka get_digital_output ret: %s" % ret)
#     # time.sleep(1)
#     # ret, result = jaka_robot.get_digital_output(_jaka_handle, IOType.IO_TOOL, 0)
#     # print("jaka get_digital_output ret: %s, result: %s" % (ret, result))
#     # time.sleep(1)
#     # ret = jaka_robot.set_digital_output(_jaka_handle, IOType.IO_TOOL, 0, 0)
#     # print("jaka get_digital_output ret: %s" % ret)
#     # time.sleep(1)
#     # ret, result = jaka_robot.get_digital_output(_jaka_handle, IOType.IO_TOOL, 0)
#     # print("jaka get_digital_output ret: %s, result: %s" % (ret, result))
#
#     # ret, position = jaka_robot.get_joint_position(_jaka_handle)
#     # print("jaka get_joint_position ret: %s, position: %s" % (ret, position))
#     # ret, status = jaka_robot.get_program_state(_jaka_handle)
#     # print("jaka get_program_state ret: %s, status: %s" % (ret, status))
#     # ret, status = jaka_robot.get_robot_status(_jaka_handle)
#     # print("jaka get_robot_status ret: %s, status: %s" % (ret, status))
#
#     # ret, pose = jaka_robot.kine_forward(_jaka_handle, _position)
#     # print("jaka kine_forward ret: %s, pose: %s" % (ret, pose))
#     # ret, position = jaka_robot.kine_inverse(_jaka_handle, _position, pose)
#     # print("jaka kine_inverse ret: %s, position: %s" % (ret, position))
#
#     ret = jaka_robot.joint_move(_jaka_handle, _position, MoveMode.ABS, True, 1)
#     print("jaka joint_move ret: %s, target: %s" % (ret, _position))
#     time.sleep(1)
#     _position = [-1.822149709537365, 0.9476469930561969, 2.167405599807393,
#                  3.233100901416754, 1.390279933684479, -0.9817923569984879]
#     ret = jaka_robot.joint_move(_jaka_handle, _position, MoveMode.ABS, True, 1)
#     print("jaka joint_move ret: %s, target: %s" % (ret, _position))
#     time.sleep(1)
#     _position = [-1.722149709537365, 0.9476469930561969, 2.167405599807393,
#                  3.233100901416754, 1.390279933684479, -0.9817923569984879]
#     ret = jaka_robot.joint_move(_jaka_handle, _position, MoveMode.ABS, True, 1)
#     print("jaka joint_move ret: %s, target: %s" % (ret, _position))
#     time.sleep(1)
#
#     _pos = [126.50509108902725, 197.66315358393697, 357.45020154740774,
#             1.6835458458046078, 0.9671388168280479, -3.019106808803185]
#     ret = jaka_robot.linear_move(_jaka_handle, _pos, MoveMode.ABS, True, 10)
#     print("jaka linear_move ret: %s, target: %s" % (ret, _pos))
#     time.sleep(1)
#     _pos = [126.50509108902725, 197.66315358393697, 365.45020154740774,
#             1.6835458458046078, 0.9671388168280479, -3.019106808803185]
#     ret = jaka_robot.linear_move(_jaka_handle, _pos, MoveMode.ABS, True, 10)
#     print("jaka linear_move ret: %s, target: %s" % (ret, _pos))
#     time.sleep(1)
#     _pos = [126.50509108902725, 197.66315358393697, 357.45020154740774,
#             1.6835458458046078, 0.9671388168280479, -3.019106808803185]
#     ret = jaka_robot.linear_move(_jaka_handle, _pos, MoveMode.ABS, True, 10)
#     print("jaka linear_move ret: %s, target: %s" % (ret, _pos))
#
#     # ret = jaka_robot.disable_robot(_jaka_handle)
#     # print("jaka disable_robot ret: %s" % ret)
#     # time.sleep(1)
#     # ret = jaka_robot.power_off(_jaka_handle)
#     # print("jaka power_off ret: %s" % ret)
#     # time.sleep(1)
#     _errno = jaka_robot.login_out(_jaka_handle)
#     print(_errno)
