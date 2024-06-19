# -*- coding: utf-8 -*-
class SupportedVehicleModule:
    PLC = "plc"
    SEER = "seer"
    OMNI = "omni"

    Modules = [PLC, SEER, OMNI]


# class VehicleMoveReturnType:
#     VehicleMove_SUCC_NOT_CLEAR = 0  # MOVE成功，无需清除缓存
#     VehicleMove_SUCC_NEED_CLEAR = 1  # MOVE成功，需要清除缓存
#     VehicleMove_ERROR_LOCKED = -1
#     VehicleMove_ERROR = -2


class VehiclePositionType:
    Map2D = 0       # 2D地图名称定位的下装
    NumberAxis = 1  # 数值控制绝对运动的下装


class VehicleErrorType:
    VehicleError_SUCC = 0  # 无错误
    VehicleError_Base = 4000
    VehicleError_CONNECT = VehicleError_Base + 1  # 连接错误
    VehicleError_INTERACT = VehicleError_Base + 2  # 交互错误
    VehicleError_COLLISION = VehicleError_Base + 3  # 碰撞错误
    VehicleError_ESTOP = VehicleError_Base + 4  # 急停错误

    def __init__(self):
        pass


class VehicleError(Exception):
    def __init__(self, error_type=VehicleErrorType.VehicleError_SUCC, error_code=0, error_msg=''):
        self.error_type = error_type
        self.error_code = error_code
        self.error_msg = error_msg

    # Add by sjhuang 20240617
    def __str__(self):
        return "RobotError type{0} code={1} msg={2}".format(self.error_type, self.error_code, self.error_msg)
