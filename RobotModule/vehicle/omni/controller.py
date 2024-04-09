# -*- coding: utf-8 -*-
import time
import OmniLibs.driver.driver as omni
from RobotModule.vehicle.defines import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('plc')


class OMNIErrorType:
    OMNIError_SUCC = 0  # 无错误
    OMNIError_Error_Base = 1

    def __init__(self):
        pass


class OMNIError(Exception):
    def __init__(self, error_type=OMNIErrorType.OMNIError_SUCC, error_code=0, error_msg=''):
        self.error_type = error_type
        self.error_cdoe = error_code
        self.error_msg = error_msg


class OMNI(object):
    def __init__(self):
        self.__is_initialized = False
        self.__driver = omni.Driver()
        self.__name = ""

    @property
    def is_initialized(self):
        return self.__is_initialized

    def initialize(self, address, model):
        self.__name = model.split("_")[1]
        if self.__name == "ROTATE":
            parameters = address[0]
            logger.info("OMNI initialize")
            self.__driver.load(self.__name, parameters={parameters['motor']: parameters['parameters']})
            self.__driver.power_on([1])
        else:
            raise

    def finalize(self):
        self.__driver.finalize()

    def vehicle_home(self):
        if self.__name == "ROTATE":
            # self.__driver.calibrate([1])
            pass
        else:
            pass

    # 2023.01.19 nyz update
    def is_support_direction_motion(self):
        """
            下装是否支持 持续的方向运动
            :return: False
        """
        return False

    def get_vehicle_position_type(self):
        """
            下装运动定位类型
            :return: 数轴型
        """
        return VehiclePositionType.NumberAxis

    def GetCurLock(self):
        return {'create_on': '', 'locked': False, 'ret_code': 0}

    def GetBattery(self):
        return {'auto_charge': False, 'battery_cycle': 0, 'battery_level': 0.0,
                'battery_temp': 0.0, 'battery_user_data': '', 'charging': False,
                'create_on': '', 'current': 0.0, 'manual_charge': False,
                'max_charge_current': 0.0, 'max_charge_voltage': 0.0, 'ret_code': 0, 'voltage': 0.0}
    # 2023.01.19 nyz update end

    def read_emergency_stop(self):
        if self.__name == "ROTATE":
            ret = self.__driver.get_input([1])
            if ret[0] == 3:
                return 0
            else:
                return 1
        else:
            return 0

    def get_vehicle_location(self):
        if self.__name == "ROTATE":
            return self.__driver.get_joints([1])
        else:
            return 0

    def vehicle_goto_position(self, position, velocity, acceleration):
        if self.__name == "ROTATE":
            if velocity < 1:
                velocity = 1
            if acceleration < 1:
                acceleration = 1
            self.__driver.move_joints([1], position, velocity, acceleration, True)
        else:
            pass
        # return VehicleMoveReturnType.VehicleMove_SUCC_NOT_CLEAR
        return True

    # 2023.01.19 nyz update
    def vehicle_stop(self):
        self.__driver.stop()
    # def servo_stop(self):
    #     self.__driver.stop()
    # 2023.01.19 nyz update end

    def vehicle_reset(self):
        pass
















