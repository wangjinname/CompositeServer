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
        for role, member in cls.__members__.items():
            if element == member or element == member.name:
                return member
        raise AssertError(XIMAGING_ERROR_ASSERT, "Unrecognized %s" % cls.__name__)


# 工作模式枚举
class Mode(int, BaseEnum):
    OFFLINE = 0
    ONLINE = 1


# 特殊工作区域定义
class SpecialArea(str, BaseEnum):
    SAFE = "SAFE"
    BARCODE_SCANNER = "BARCODE_SCANNER"
    ROTATION = "ROTATION"
    SCRIPT = "SCRIPT"
    LINK = "LINK"


# 区域类型枚举
class AreaType(int, BaseEnum):
    Safe = 0
    Normal = 1
    Temporary = 2

    Rotary = 11
    RotaryFollow = 12

    SwitchEOAT = 20
    Location = 21
    Scan = 22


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


# 机械臂运动类型枚举
class MotionType(int, BaseEnum):
    Stay = 0
    JMove = 1           # 下装移动工具先动、后机械臂关节空间运动
    LMove = 2           # 下装移动工具先动、后机械臂末端直线运动
    JMoveFirst = 3      # 机械臂关节空间运动，后下装移动工具运动
    LMoveFirst = 4      # 机械臂末端直线运动，后下装移动工具运动
    Adapting = 10       # 下装移动工具先动、后机械臂根据当前Switch状态判断是关节空间运动还是末端直线运动


# 设备动作类型枚举
class ActionType(int, BaseEnum):
    Open = 1
    Close = 2
    Position = 3
    Force = 4

    Rotation = 10

    RotaryLock = 15
    RotaryRelease = 16

    Scan = 20
    GetScan = 21
    StopScan = 22

    PP = 30

    @classmethod
    def check(cls, element):
        for role, member in cls.__members__.items():
            if element == member:
                return member, None
        for role, member in cls.__members__.items():
            if member.name == ActionType.Position.name:
                if element.startswith(member.name):
                    try:
                        variable = element.replace(member.name, "")
                        if variable == "Home":
                            return member, variable
                        else:
                            variable = int(variable)
                    except Exception as err:
                        raise AssertError(XIMAGING_ERROR_ASSERT,
                                          "Unrecognized %s with illegal variable (%s): %s"
                                          % (cls.__name__, element, repr(err)))
                    else:
                        return member, variable
            elif member.name == ActionType.Force.name:
                if element.startswith(member.name):
                    try:
                        variable = int(element.replace(member.name, ""))
                    except Exception as err:
                        raise AssertError(XIMAGING_ERROR_ASSERT,
                                          "Unrecognized %s with illegal variable (%s): %s"
                                          % (cls.__name__, element, repr(err)))
                    else:
                        return member, variable
            elif member.name == ActionType.PP.name:
                if element.startswith("%s-" % member.name):
                    variable = element.replace("%s-" % member.name, "")
                    if variable == "":
                        raise AssertError(XIMAGING_ERROR_ASSERT,
                                          "Unrecognized %s with illegal variable (%s)" % (cls.__name__, element))
                    return member, variable
            else:
                if member.name == element:
                    return member, None
        raise AssertError(XIMAGING_ERROR_ASSERT, "Unrecognized %s" % cls.__name__)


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


# 外围设备类型枚举
class PeripheralType(int, BaseEnum):
    PlateSite = 0       # 普通带定位装置板位
    Slider = 1          # 导轨板位


# 外围设备动作类型枚举
class PeripheralActionType(int, BaseEnum):
    # PlateSite
    PlateLockHome = 0
    PlateLock = 1
    PlateRelease = 2
    PlateLocate = 3

    # Slider
    SliderHome = 10
    SliderInput = 11
    SliderInputAsync = 12
    WaitSliderInput = 13
    SliderOutput = 14
    SliderOutputAsync = 15
    WaitSliderOutput = 16
    SliderLockHome = 20
    SliderLock = 21
    SliderRelease = 22


# 定位装置动作类型枚举
class LockType(int, BaseEnum):
    Home = 0
    Lock = 1
    Release = 2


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
    NONE = 0
    FORWARD = 1
    REVERSE = 2


def GetEnumDict(e=None):
    enum_dict = dict()
    if e == "Mode" or e is None:
        enum_dict["Mode"] = Mode.names()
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
    if e == "ActionType" or e is None:
        enum_dict["ActionType"] = ActionType.names()
    if e == "RotationType" or e is None:
        enum_dict["RotationType"] = RotationType.names()
    if e == "PeripheralType" or e is None:
        enum_dict["PeripheralType"] = PeripheralType.names()
    if e == "PeripheralActionType" or e is None:
        enum_dict["PeripheralActionType"] = PeripheralActionType.names()
    if e == "LockType" or e is None:
        enum_dict["LockType"] = LockType.names()
    if e == "CalcType" or e is None:
        enum_dict["CalcType"] = CalcType.names()
    if e == "PoseModelType" or e is None:
        enum_dict["PoseModelType"] = PoseModelType.names()
    if e == "LinkDirectionType" or e is None:
        enum_dict["LinkDirectionType"] = LinkDirectionType.names()
    return enum_dict
