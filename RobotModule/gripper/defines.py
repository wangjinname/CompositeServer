# -*- coding: utf-8 -*-
from Utils.error import BaseError, TS_IGNORE_OR_RETRY_OR_ABORT, EQUIP_STATUS_READY


# TODO 动态加载支持的抓手模组
class SpecialModule:
    INBORN = "inborn"

    Modules = [INBORN]


class SupportedModule:
    DH485 = "dh485"
    DHRGI485 = "dhrgi485"
    JodellEPG485 = "jodellepg485"
    RobotIO = "robotio"
    HitbotEPG485 = "hitbotepg485"

    Modules = [DH485, DHRGI485, JodellEPG485, RobotIO, HitbotEPG485]


# 夹持状态
STATUS_GRIPING = 0x00  # 运动中
STATUS_GRIP_NO_CATCH = 0x01  # 到达位置
STATUS_GRIP_CATCH = 0x02  # 夹住物体
STATUS_GRIP_FALL = 0x03  # 物体掉落

# 旋转状态
STATUS_RATATING = 0x00  # 旋转运动中
STATUS_RATATED = 0x01  # 旋转到达位置
STATUS_ROTARY_BLOCKING = 0x02  # 旋转堵转


class GripErrorType:
    GripError_None = 0
    GripError_ConnectFailed = 1  # 连接错误
    GripError_ExecuteError = 2  # 交互错误
    GripError_Collision = 3  # 碰撞错误
    GripError_EmergencyStop = 4  # 急停错误
    GripError_IllegalParams = 5  # 非法参数
    GripError_Disconnected = 6  # 断开连接

    # Grip set to -6001 ~ -7000
    GripError_NotHomed = -6001

    SpecialError = [GripError_NotHomed]


class GripError(BaseError):
    __qualname__ = 'GripError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT,
                 status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'GripError', message_code, message_text, troubleshoot, status)
