# -*- coding: utf-8 -*-
from Utils.error import BaseError, TS_IGNORE_OR_RETRY_OR_ABORT, EQUIP_STATUS_READY


class CameraErrorType:
    CameraError_None = 0
    CameraError_ConnectFailed = 1  # 连接错误
    CameraError_ExecuteError = 2  # 交互错误
    CameraError_Collision = 3  # 碰撞错误
    CameraError_EmergencyStop = 4  # 急停错误
    CameraError_IllegalParams = 5  # 非法参数
    CameraError_Disconnected = 6  # 断开连接

    # Camera set to -5001 ~ -6000

    SpecialError = []


class CameraError(BaseError):
    __qualname__ = 'CameraError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT,
                 status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'CameraError', message_code, message_text, troubleshoot, status)
