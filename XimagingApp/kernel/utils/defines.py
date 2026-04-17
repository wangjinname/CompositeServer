# -*- coding: utf-8 -*-
import json
from enum import Enum
from Utils.error import *


# *********************************************************************************************************************#
#
# 类定义
#
# *********************************************************************************************************************#
class Process(object):
    """
        流程数据类
    """
    def __init__(self, value):
        self.id = value["Id"]
        self.process_type = value["ProcessType"]
        self.process_id = value["ProcessId"]
        self.area = value["Area"]
        self.pose = value["Pose"]
        self.motion = Motion(value["MotionType"], value["VelRate"], value["AccRate"])
        self.switch = value["Switch"]
        self.action = value["Action"]
        self.grasp = value["Grasp"]
        self.next_process_id = value["NextProcessId"]
        self.is_offset = value["IsOffset"]

    def __str__(self):
        return "(Id: %s, ProcessType: %s, Area: %s, ProcessId: %s, Pose: %s, " \
               "Motion: %s, Switch: %s, Action: %s, Grasp: %s, NextProcessId: %s, IsOffset: %s)" \
               % (self.id, self.process_type, self.area, self.process_id, self.pose,
                  self.motion, self.switch, self.action, self.grasp, self.next_process_id, self.is_offset)


class LinkProcess(object):
    """
        捷径流程数据类
    """
    def __init__(self, value, reverse=False):
        self.id = value["Id"]
        self.link = value["Link"]
        self.area = value["Area"]
        self.pose = value["Pose"]
        self.motion = Motion(value["MotionType"], value["VelRate"], value["AccRate"])
        self.switch = value["Switch"]
        self.action = value["Action"]
        self.grasp = value["Grasp"]
        self.is_offset = value["IsOffset"]
        if not reverse:
            self.process_id = value["ProcessId"]
            self.next_process_id = value["NextProcessId"]
        else:
            self.process_id = value["NextProcessId"]
            self.next_process_id = value["ProcessId"]

    def __str__(self):
        return "(Id: %s, Link: %s, Area: %s, ProcessId: %s, Pose: %s, " \
               "Motion: %s, Switch: %s, Action: %s, Grasp: %s, NextProcessId: %s, IsOffset: %s)" \
               % (self.id, self.link, self.area, self.process_id, self.pose,
                  self.motion, self.switch, self.action, self.grasp, self.next_process_id, self.is_offset)

    def to_process(self):
        return Process({"Id": self.id, "ProcessType": ProcessType.Link.name, "ProcessId": self.process_id,
                        "Area": self.area, "Pose": self.pose,
                        "MotionType": self.motion.motion_type,
                        "VelRate": self.motion.vel_percent,
                        "AccRate": self.motion.acc_percent,
                        "Switch": self.switch, "Action": self.action, "Grasp": self.grasp,
                        "NextProcessId": self.next_process_id, "IsOffset": self.is_offset})


class Motion(object):
    """
        运动参数数据类
    """
    def __init__(self, motion_type, vel_percent, acc_percent):
        self.motion_type = motion_type
        self.vel_percent = vel_percent
        self.acc_percent = acc_percent

    def __str__(self):
        return "Motion(MotionType: %s, VelRate: %s, AccRate: %s)" \
               % (self.motion_type, self.vel_percent, self.acc_percent)


class Event(object):
    """
        事件类
    """
    def __init__(self, timestamp, model, level, code, message):
        self.timestamp = timestamp
        self.model = model
        self.level = level
        self.code = code
        self.message = message

    # 2023.07.10 sjhuang update
    def __str__(self):
        return json.dumps({"timestamp": self.timestamp, "model": self.model,
                           "level": self.level, "code": self.code,
                           "message": self.message}, ensure_ascii=False)


# *********************************************************************************************************************#
#
# 枚举定义
#
# *********************************************************************************************************************#
class BaseEnum(Enum):
    @classmethod
    def values(cls):
        role_names = [member.value for role, member in cls.__members__.items()]
        return role_names

    @classmethod
    def names(cls):
        role_names = [role for role, member in cls.__members__.items()]
        return role_names

    @classmethod
    def check(cls, element):
        if isinstance(element, Enum):
            element = element.name
        if not isinstance(element, str):
            raise AssertError(XIMAGING_ERROR_ASSERT, "Illegal type for %s checking" % cls.__name__)
        for role, member in cls.__members__.items():
            if element == member or element == member.name:
                return member
        raise AssertError(XIMAGING_ERROR_ASSERT, "Unrecognized %s" % cls.__name__)


# 特殊工作区域定义
class SpecialArea(str, BaseEnum):
    SAFE = "SAFE"
    BARCODE_SCANNER = "BARCODE_SCANNER"
    ROTATION = "ROTATION"
    SCRIPT = "SCRIPT"
    LINK = "LINK"


# 2023.11.21 nyz add
class AreaKind(str, BaseEnum):
    FIXED = "fixed"
    DYNAMICALLY = "dynamically"
    DYROTATION = "dyrotation"
    APRILTAG = "apriltag"
    ROTATIONTAG = "rotationtag"
# 2023.11.21 nyz add end


# 区域类型枚举
class AreaType(int, BaseEnum):
    Safe = 0            # 全局安全位
    Normal = 1          # 普通抓放板位
    Temporary = 2       # 自动暂存位

    Rotary = 11         # 旋转板位
    RotaryFollow = 12   # 跟随式旋转板位

    SwitchEOAT = 20     # 末端工具切换
    Location = 21       # 视觉定位
    Scan = 22           # 扫码位


# 抓手状态枚举
class GripStatus(int, BaseEnum):
    Empty = 0
    InHand = 1


# 流程类型枚举
class ProcessType(int, BaseEnum):
    Safe = 0
    Pick = 1
    Place = 2
    Work = 3
    Link = 4


# 2023.07.06 nyz add
# 开关盖动作类型枚举
class CoverType(int, BaseEnum):
    Normal = 0
    Uncover = 1
    Cover = 2
# 2023.07.06 nyz end


# 机械臂运动类型枚举
class MotionType(int, BaseEnum):
    JMove = 1           # 下装移动工具先动、后机械臂关节空间运动
    LMove = 2           # 下装移动工具先动、后机械臂末端直线运动
    JMoveFirst = 3      # 机械臂关节空间运动，后下装移动工具运动
    LMoveFirst = 4      # 机械臂末端直线运动，后下装移动工具运动
    Adapting = 10       # 下装移动工具先动、后机械臂根据当前Switch状态判断是关节空间运动还是末端直线运动


# 转板方向枚举
class RotationType(int, BaseEnum):
    Home = 6
    Forward0 = 2
    Forward90 = 3
    Forward180 = 4
    Forward270 = 5
    Adapting = 10
    VAdapting = 11
    HAdapting = 12


# 动作设备类型枚举
class ActionDeviceType(int, BaseEnum):
    Gripper = 0  # 抓手
    Peripheral = 1  # 外围设备
    Other = 2  # 其他
    Camera = 3  # 标签定位相机


# 外围设备类型枚举
class PeripheralType(int, BaseEnum):
    Rotary = 0          # 旋转板位
    Scanner = 1         # 扫码位
    PlateSite = 2       # 普通带定位装置板位
    Slider = 3          # 导轨板位
    Sensing = 4         # 北微电子水平仪
    DHMCEPipette = 5    # 大寰MCE推杆+移液枪
    Switch = 6          # IO开关控制
    # 2024.07.08 check class by nyz add
    Check = 7           # check库
    # 2023.07.08 check class by nyz add end
    RGI = 8             # RGI旋转抓手
    SuckerStack = 9          # 自研吸盘
    CG = 10             # 对心夹爪
    SopaPipette = 11    # 硕控移液枪
    InkjetE800t = 12    # InkjetE800t喷码器


# 2023.11.21 nyz add
class CameraActionType(str, BaseEnum):
    PoseCorrect = 'PoseCorrect'
    PoseTrackCorrect = 'PoseTrackCorrect'
# 2023.11.21 nyz add end


# 外围设备通讯类
class PeripheralClassType(str, BaseEnum):
    Peripheral = 'Peripheral'
    ScanCode = 'ScanCode'
    BWSensing = 'BWSensing'
    DHMCE = 'DHMCE'
    # 2024.07.08 check class by nyz add
    Check = 'Check'                 # check库
    # 2023.07.08 check class by nyz add end
    DHRGI = 'DHRGI'                 # 大寰RGI抓手
    DHCG = 'DHCG'                 # 大寰CG抓手
    JodellERG = 'JodellERG'         # 钧舵ERG抓手
    SuckerStack = 'SuckerStack'     # 吸盘堆栈
    # Add by sjhuang 20241105
    InbornScanCode = 'InbornScanCode'  # 机械臂末端自带扫码器
    DHRGITCP = 'DHRGITCP'  # 大寰RGI抓手，485转TCP
    SopaPipette = 'SopaPipette' # 硕控移液枪
    InkjetE800t = 'InkjetE800t' #InkjetE800t喷码器


# 抓手类型枚举
class GripperType(int, BaseEnum):
    Normal = 1
    Rotary = 2


# 抓手动作类型枚举
class GripperActionType(int, BaseEnum):
    Open = 1
    Close = 2
    Position = 3
    Force = 4
    Velocity = 5

    Rotary = 11
    Encap = 12
    Decap = 13
    RotaryVelocity = 14


# 外围设备-IO控制
class PeripheralIOName(int, BaseEnum):
    EndTool_O_0 = 0
    EndTool_O_1 = 1
    EndTool_O_2 = 2
    EndTool_O_3 = 3
    ControlBox_O_0 = 4
    ControlBox_O_1 = 5
    ControlBox_O_2 = 6
    ControlBox_O_3 = 7
    ControlBox_O_4 = 8
    ControlBox_O_5 = 9
    ControlBox_O_6 = 10
    ControlBox_O_7 = 11
    Extend_O_0 = 12
    Extend_O_1 = 13
    Extend_O_2 = 14
    Extend_O_3 = 15
    EndTool_I_0 = 16
    EndTool_I_1 = 17
    EndTool_I_2 = 18
    EndTool_I_3 = 19
    ControlBox_I_0 = 20
    ControlBox_I_1 = 21
    ControlBox_I_2 = 22
    ControlBox_I_3 = 23
    ControlBox_I_4 = 24
    ControlBox_I_5 = 25
    ControlBox_I_6 = 26
    ControlBox_I_7 = 27
    Extend_I_0 = 28
    Extend_I_1 = 29
    Extend_I_2 = 30
    Extend_I_3 = 31


# 外围设备-IO控制值枚举
class PeripheralIOValueType(int, BaseEnum):
    Off = 0
    On = 1


# 外围设备-转板位动作类型枚举
class PeripheralRotaryActionType(int, BaseEnum):
    Home = 0
    Rotation = 1
    RotationAsync = 2


# 外围设备-转板位动作参数枚举
class PeripheralRotaryValueType(int, BaseEnum):
    Forward0 = 1
    Forward90 = 2
    Forward180 = 3
    Forward270 = 4


# 外围设备-扫码动作类型枚举
class PeripheralScannerActionType(int, BaseEnum):
    Scan = 0
    GetScan = 1
    StopScan = 2

# 外围设备-Sopa移液枪动作类型枚举
class PeripheralSopaPipetteActionType(int, BaseEnum):
    EjectTip = 0
    AbsAspirate = 1
    RelAspirate = 2
    RelDrainage = 3
    Home = 4
	
# 2025.08.8 auto teaching by wj start
# 外围设备-InkjetE800t喷码器动作类型枚举
class PeripheralInkjetE800tActionType(int,BaseEnum):
    OPEN_PRINT = 0  # 开启喷印 将设置好的内容（print_txt）喷出来
    CLOSE_PRINT = 1
    CLEAN_OPEN_INK = 2
    CLEAN_CLOSE_INK = 3
    PRINT_TXT = 4   # 设置要喷印的文字
    GET_STATUS = 5
    CLOSE_INK = 6
    OPEN_INK = 7    # 开启墨线
# 2025.08.8 auto teaching by wj end

# 外围设备-带定位板位动作类型枚举
class PeripheralPlateSiteActionType(int, BaseEnum):
    PlateLockHome = 0
    PlateLock = 1
    PlateRelease = 2
    PlateLocate = 3


# 外围设备-带导轨板位动作类型枚举
class PeripheralSliderActionType(int, BaseEnum):
    SliderHome = 0
    SliderInput = 1
    SliderInputAsync = 2
    WaitSliderInput = 3
    SliderOutput = 4
    SliderOutputAsync = 5
    WaitSliderOutput = 6

    SliderLockHome = 10
    SliderLock = 11
    SliderRelease = 12


# 外围设备-大寰MEC抓手+手动移液枪动作类型枚举
class PeripheralDHMCEPipetteType(int, BaseEnum):
    Home = 0
    Hold = 1
    Empty = 2
    Drain = 3
    Pipette = 4
    Position = 5


# 外围设备-RGI旋转抓手动作类型枚举
class PeripheralRGIType(int, BaseEnum):
    Home = 0
    Open = 1
    Close = 2
    Position = 3
    Force = 4
    Velocity = 5

    Rotary = 11
    RotaryVelocity = 12
    RotaryReset = 13
    # 2024.10.08 update by NYZ start
    Screw = 14  # 旋拧动作
    # 2024.10.08 update by NYZ end


# 其他--动作参数枚举
class OtherActionType(int, BaseEnum):
    # 2024.05.09 fast by NYZ start
    Inaction = 0
    # 2024.05.09 fast by NYZ end
    Wait = 1
# 2024.06.28 update by NYZ start
    PickBacteria = 2    # 挑菌
# 2024.06.28 update by NYZ end
    SwitchGripper = 3    # 更换末端夹爪


# 暂存位板架点位计算类型枚举
class CalcType(int, BaseEnum):
    NO_DEEP_HOTEL = 1
    DEEP_HOTEL = 2
    ROTATION_HOTEL = 3


# 暂存位板架点位计算类型枚举
class PoseModelType(int, BaseEnum):
    ROTATION_MATRIX = 1
    QUATERNION = 2
    EULER = 3


# 暂存位板架点位计算类型枚举
class LinkDirectionType(int, BaseEnum):
    FORWARD = 1
    REVERSE = 2


# 2023.11.14 nyz add
# 关节类型枚举
class AxisType(str, BaseEnum):
    REVOLUTE = 'revolute'
    PRISMATIC = 'prismatic'


# 2023.12.11 sjhuang add
# 坐标系类型枚举
class CoordType(str, BaseEnum):
    BASE = 'base'
    TOOL = 'tool'
    USER = 'user'


def GetEnumDict(e=None):
    enum_dict = dict()
    if e == "SpecialArea" or e is None:
        enum_dict["SpecialArea"] = SpecialArea.names()
    if e == "AreaType" or e is None:
        enum_dict["AreaType"] = AreaType.names()
    if e == "GripStatus" or e is None:
        enum_dict["GripStatus"] = GripStatus.names()
    if e == "ProcessType" or e is None:
        enum_dict["ProcessType"] = ProcessType.names()
    if e == "MotionType" or e is None:
        enum_dict["MotionType"] = MotionType.names()
    if e == "RotationType" or e is None:
        enum_dict["RotationType"] = RotationType.names()
    if e == "ActionDeviceType" or e is None:
        enum_dict["ActionDeviceType"] = ActionDeviceType.names()
    if e == "PeripheralType" or e is None:
        enum_dict["PeripheralType"] = PeripheralType.names()
    if e == "PeripheralClassType" or e is None:
        enum_dict["PeripheralClassType"] = PeripheralClassType.names()
    if e == "GripperType" or e is None:
        enum_dict["GripperType"] = GripperType.names()
    if e == "GripperActionType" or e is None:
        enum_dict["GripperActionType"] = GripperActionType.names()
    if e == "PeripheralRotaryActionType" or e is None:
        enum_dict["PeripheralRotaryActionType"] = PeripheralRotaryActionType.names()
    if e == "PeripheralRotaryValueType" or e is None:
        enum_dict["PeripheralRotaryValueType"] = PeripheralRotaryValueType.names()
    if e == "PeripheralScannerActionType" or e is None:
        enum_dict["PeripheralScannerActionType"] = PeripheralScannerActionType.names()
    if e == "PeripheralPlateSiteActionType" or e is None:
        enum_dict["PeripheralPlateSiteActionType"] = PeripheralPlateSiteActionType.names()
    if e == "PeripheralSliderActionType" or e is None:
        enum_dict["PeripheralSliderActionType"] = PeripheralSliderActionType.names()
    if e == "CalcType" or e is None:
        enum_dict["CalcType"] = CalcType.names()
    if e == "PoseModelType" or e is None:
        enum_dict["PoseModelType"] = PoseModelType.names()
    if e == "LinkDirectionType" or e is None:
        enum_dict["LinkDirectionType"] = LinkDirectionType.names()
    # 2023.12.11 sjhuang add
    if e == "CoordType" or e is None:
        enum_dict["CoordType"] = CoordType.names()
    return enum_dict


# 流程check用 警报类型定义
WARN_ISOFFSET_ERROR = 'IsOffsetError'               # IsOffset可能有误
WARN_SWITCH_ERROR = 'SwitchError'                   # Switch可能有误
WARN_GRASP_ERROR = 'GraspError'                     # Grasp可能有误
WARN_POSS_ERROR = 'PoseError'                       # Grasp可能有误
WARN_SAFE_ERROR = 'SafeError'                       # Safe流程可能有缺失或多余
WARN_WORK_ERROR = 'WorkError'                       # Work流程可能有缺失
WARN_MOTION_ERROR = 'MotionTypeError'               # MotionType可能有误
WARN_PROCESSID_ERROR = 'ProcessIdError'             # ProcessId可能有误
WARN_NEXTPROCESSID_ERROR = 'NextProcessIdError'     # NextProcessId可能有误
WARN_OUTPREPARE_DIFF = 'OutPrepareDiff'             # Out和Prepare高度不同
WARN_OVERSPEED = 'VelAccOver'                       # 运动速度可能过快
