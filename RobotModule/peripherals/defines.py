# -*- coding: utf-8 -*-
from Utils.error import BaseError, TS_IGNORE_OR_RETRY_OR_ABORT, EQUIP_STATUS_READY


class PeripheralErrorType:
    PeripheralError_None = 0
    PeripheralError_ConnectFailed = 1  # 连接错误
    PeripheralError_ExecuteError = 2  # 交互错误
    PeripheralError_Collision = 3  # 碰撞错误
    PeripheralError_EmergencyStop = 4  # 急停错误
    PeripheralError_IllegalParams = 5  # 非法参数
    PeripheralError_Disconnected = 6  # 断开连接

    PeripheralError_Assert = 99999

    # Peripheral set to -4001 ~ -5000
    PeripheralError_NotHomed = -4001

    SpecialError = [PeripheralError_NotHomed]


class PeripheralError(BaseError):
    __qualname__ = 'PeripheralError'

    def __init__(self, message_code, message_text,
                 troubleshoot=TS_IGNORE_OR_RETRY_OR_ABORT,
                 status=EQUIP_STATUS_READY):
        BaseError.__init__(self, 'PeripheralError', message_code, message_text, troubleshoot, status)
