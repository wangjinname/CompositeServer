# -*- coding: utf-8 -*-
# Thirdparty
import time

# Location
import OmniLibs.driver.driver as omni

# Utils
from RobotModule.vehicle.defines import *

from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('OmniVehicle')


class OMNI(object):
    def __init__(self):
        # Initialization flag
        self.__is_initialized = False
        # Device parameters in OmniLibs
        self.__name = ""
        self.__address = dict()
        # OmniLibs handle
        self.__driver = omni.Driver()

    @property
    def is_initialized(self):
        return self.__is_initialized

    # Modify by sjhuang 20240612
    @staticmethod
    def get_vehicle_position_type():
        """
            下装运动定位类型

            :return: 数轴型
        """
        return VehiclePositionType.NumberAxis

    @staticmethod
    def is_support_direction_motion():
        """
            下装是否支持 持续的方向运动

            :return: False
        """
        return False
    # Modify by sjhuang 20240612 end

    def initialize(self, address, model):
        try:
            self.__name = model.split("_")[1]
            self.__address = address
            logger.info("Initialize vehicle(%s) with OmniLibs" % self.__name)
            self.__driver.load(self.__name, parameters=address)
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)

    def finalize(self):
        try:
            self.__driver.finalize()
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)

    def vehicle_home(self):
        try:
            self.__driver.calibrate(self.__driver.get_joint_ids())
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)

    def get_cur_lock(self):
        return None

    def get_battery(self):
        return None

    def read_emergency_stop(self):
        try:
            return self.__driver.motion_status.value & omni.ST_BIT0
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)

    def get_vehicle_location(self):
        try:
            position = self.__driver.get_joints(self.__driver.get_joint_ids())
            return position[0]
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)

    def vehicle_goto_position(self, position, velocity, acceleration):
        try:
            self.__driver.move_joints(self.__driver.get_joint_ids(), position, velocity, acceleration, True)
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)

    def vehicle_stop(self):
        try:
            self.__driver.stop()
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)

    def vehicle_reset(self):
        try:
            if self.__driver.motion_status.value & omni.ST_BIT0:
                self.__driver.recover()
            if self.__driver.event.event_type == omni.EVENT_COLLISION \
                    or self.__driver.event.event_type == omni.EVENT_ESTOP:
                self.__driver.recover()
            if self.__driver.event.event_type == omni.EVENT_DISCONNECTED:
                # Finalize
                self.__driver.finalize()
                time.sleep(0.5)
                self.__driver = omni.Driver()
                self.__driver.load(self.__name, parameters=self.__address)
                logger.info("Reinitialize vehicle(%s) with OmniLibs" % self.__name)
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_Base, err.message_code, err.message)
