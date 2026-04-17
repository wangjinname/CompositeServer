# -*- coding: utf-8 -*-
from Utils.error import BaseError, TS_IGNORE_OR_RETRY_OR_ABORT, EQUIP_STATUS_READY


# TODO 动态加载支持的机器人模组
class SupportedModule:
    ABB = "abb"
    AUBO = "aubo"
    AUBONEW = "aubonew"
    EPSON = "epson"
    JAKA = "jaka"
    JAKA2025 = "jaka2025"
    RS4 = "rs4"
    RS5 = "rs5"
    JAKA7 = "jaka7"
    Hitbot = "hitbot"
    YDKY = "ydky"
    SDSMY = "sdsmy"
    RS4Lite = "rs4lite"
    JAKACPP = "jakacpp"
    HELENX3G = "helenx3g"
    HELENX4 = "helenx4"
    HELENX4LITE = "helenx4lite"
    YASKAWA = "yaskawa"

    Modules = [ABB, AUBO, AUBONEW, EPSON, JAKA, RS4, RS5, JAKA2025,
               JAKA7, Hitbot, YDKY, SDSMY, RS4Lite, JAKACPP,
               HELENX3G, HELENX4, HELENX4LITE, YASKAWA]


# Edge direction
X_FORWARD = 'x+'
X_REVERSE = 'x-'
Y_FORWARD = 'y+'
Y_REVERSE = 'y-'
Z_FORWARD = 'z+'
Z_REVERSE = 'z-'
RX_FORWARD = 'rx+'
RX_REVERSE = 'rx-'
RY_FORWARD = 'ry+'
RY_REVERSE = 'ry-'
RZ_FORWARD = 'rz+'
RZ_REVERSE = 'rz-'

# Minimum accuracy
EPS = 0.0000001


class RobotErrorType:
    RobotError_None = 0
    RobotError_LibNotInit = 1
    RobotError_ConnectFailed = 2
    RobotError_Disconnected = 3
    RobotError_EmergencyStop = 4
    RobotError_Collision = 5
    RobotError_MoveError = 6
    RobotError_ExecuteError = 6
    RobotError_IllegalParams = 7
    RobotError_Event = 8

    RobotError_Assert = 99999

    # Robot set to -1001 ~ -2000
    RobotError_NotCalibration = -1001

    SpecialError = [RobotError_NotCalibration]


class RobotError(BaseError):
    __qualname__ = 'RobotError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT,
                 status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'RobotError', message_code, message_text, troubleshoot, status)


class RobotDefaultParameters:
    # 缺省的动力学参数
    tool_dynamics = {"position": (0.0, 0.0, 0.0), "payload": 1.0, "inertia": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)}

    # 缺省碰撞等级
    collision_grade = 6

    def __init__(self):
        pass

    def __str__(self):
        return "Robot Default parameters, tool_dynamics:{0}, collision_grade:{1}".format(self.tool_dynamics,
                                                                                         self.collision_grade)


class RobotMoveTrackType:
    # 圆弧
    ARC_CIR = 2
    # 轨迹
    CARTESIAN_MOVEP = 3
    # 以下四种三阶样条插值曲线都有起始和结束点加速度不连续的情况,不适合与新关节驱动版本
    # 三次样条插值(过控制点),自动优化轨迹运行时间,目前不支持姿态变化
    CARTESIAN_CUBICSPLINE = 4
    # 需要设定三次均匀B样条插值(过控制点)的时间间隔,目前不支持姿态变化
    CARTESIAN_UBSPLINEINTP = 5
    # 三阶样条插值曲线
    JIONT_CUBICSPLINE = 6
    # 可用于轨迹回放
    JOINT_UBSPLINEINTP = 7

    def __init__(self):
        pass


class RobotIOType:
    # 控制柜IO
    ControlBox_DI = 0
    ControlBox_DO = 1
    ControlBox_AI = 2
    ControlBox_AO = 3
    # 用户IO
    User_DI = 4
    User_DO = 5
    User_AI = 6
    User_AO = 7

    def __init__(self):
        pass


class RobotToolIoName:
    tool_io_0 = "T_DI/O_00"
    tool_io_1 = "T_DI/O_01"
    tool_io_2 = "T_DI/O_02"
    tool_io_3 = "T_DI/O_03"

    tool_ai_0 = "T_AI_00"
    tool_ai_1 = "T_AI_01"

    def __init__(self):
        pass


class RobotUserIoName:
    # 控制柜用户ＤＩ
    user_di_00 = "U_DI_00"
    user_di_01 = "U_DI_01"
    user_di_02 = "U_DI_02"
    user_di_03 = "U_DI_03"
    user_di_04 = "U_DI_04"
    user_di_05 = "U_DI_05"
    user_di_06 = "U_DI_06"
    user_di_07 = "U_DI_07"
    user_di_10 = "U_DI_10"
    user_di_11 = "U_DI_11"
    user_di_12 = "U_DI_12"
    user_di_13 = "U_DI_13"
    user_di_14 = "U_DI_14"
    user_di_15 = "U_DI_15"
    user_di_16 = "U_DI_16"
    user_di_17 = "U_DI_17"

    # 控制柜用户ＤＯ
    user_do_00 = "U_DO_00"
    user_do_01 = "U_DO_01"
    user_do_02 = "U_DO_02"
    user_do_03 = "U_DO_03"
    user_do_04 = "U_DO_04"
    user_do_05 = "U_DO_05"
    user_do_06 = "U_DO_06"
    user_do_07 = "U_DO_07"
    user_do_10 = "U_DO_10"
    user_do_11 = "U_DO_11"
    user_do_12 = "U_DO_12"
    user_do_13 = "U_DO_13"
    user_do_14 = "U_DO_14"
    user_do_15 = "U_DO_15"
    user_do_16 = "U_DO_16"
    user_do_17 = "U_DO_17"

    # 控制柜模拟量ＩＯ
    user_ai_00 = "VI0"
    user_ai_01 = "VI1"
    user_ai_02 = "VI2"
    user_ai_03 = "VI3"

    user_ao_00 = "VO0"
    user_ao_01 = "VO1"
    user_ao_02 = "VO2"
    user_ao_03 = "VO3"

    def __init__(self):
        pass


class RobotStatus:
    # 机械臂当前停止
    Stopped = 0
    # 机械臂当前运行
    Running = 1
    # 机械臂当前暂停
    Paused = 2
    # 机械臂当前恢复
    Resumed = 3
    # 机械臂异常
    Error = 4
    # 机械臂解锁
    Release = 5

    def __init__(self):
        pass


class RobotRunningMode:
    # 机械臂仿真模式
    RobotModeSimulator = 0
    # 机械臂真实模式
    RobotModeReal = 1

    def __init__(self):
        pass


class RobotToolPowerType:
    OUT_0V = 0
    OUT_12V = 1
    OUT_24V = 2

    def __init__(self):
        pass


class RobotToolIoAddr:
    TOOL_DIGITAL_IO_0 = 0
    TOOL_DIGITAL_IO_1 = 1
    TOOL_DIGITAL_IO_2 = 2
    TOOL_DIGITAL_IO_3 = 3

    def __init__(self):
        pass


class RobotCoordType:
    # 基座坐标系
    Base_Coordinate = 'base'
    # 末端坐标系
    Tool_Coordinate = 'tool'
    # 用户坐标系
    User_Coordinate = 'user'

    def __init__(self):
        pass


class RobotCoordCalMethod:
    CoordCalMethod_xOy = 0
    CoordCalMethod_yOz = 1
    CoordCalMethod_zOx = 2
    CoordCalMethod_xOxy = 3
    CoordCalMethod_xOxz = 4
    CoordCalMethod_yOyx = 5
    CoordCalMethod_yOyz = 6
    CoordCalMethod_zOzx = 7
    CoordCalMethod_zOzy = 8

    def __init__(self):
        pass


class RobotToolDigitalIoDir:
    # 输入
    IO_IN = 0
    # 输出
    IO_OUT = 1

    def __init__(self):
        pass
