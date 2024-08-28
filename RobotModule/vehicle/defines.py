# -*- coding: utf-8 -*-
from Utils.error import BaseError, TS_IGNORE_OR_RETRY_OR_ABORT, EQUIP_STATUS_READY


# TODO 动态加载支持的下装模组
class SupportedVehicleModule:
    PLC = "plc"
    SEER = "seer"
    OMNI = "omni"

    Modules = [PLC, SEER, OMNI]


class VehiclePositionType:
    Map2D = 0       # 2D地图名称定位的下装
    NumberAxis = 1  # 数值控制绝对运动的下装


class VehicleErrorType:
    VehicleError_None = 0
    VehicleError_ConnectFailed = 1  # 连接错误
    VehicleError_ExecuteError = 2  # 执行错误
    VehicleError_Collision = 3  # 碰撞错误
    VehicleError_EmergencyStop = 4  # 急停错误
    VehicleError_IllegalParams = 5  # 非法参数
    VehicleError_Disconnected = 6  # 断开连接
    VehicleError_AuthorityError = 7  # 权限错误

    # Vehicle set to -2001 ~ -3000
    VehicleError_NotHomed = -2001

    SpecialError = [VehicleError_NotHomed]


class VehicleError(BaseError):
    __qualname__ = 'VehicleError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT,
                 status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'VehicleError', message_code, message_text, troubleshoot, status)
