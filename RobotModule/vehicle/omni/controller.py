# -*- coding: utf-8 -*-
# Thirdparty
import time

# Location
import OmniLibs.driver.driver as omni
from RobotModule.vehicle.defines import *

# Utils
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
        # Add by sjhuang 20240617
        # Callback handle
        self.callback = None
        # Add by sjhuang 20240709
        # Homing flag
        self.__is_homed = False
        # Add by sjhuang 20240709 end
        # Error record
        self.last_error = None

    @property
    def is_initialized(self):
        """
            是否初始化状态，True代表已初始化，False代表未初始化

            :return: 初始化状态
        """
        return self.__is_initialized

    @property
    def is_homed(self):
        """
            是否校准回零状态，True代表已校准回零，False代表未校准回零

            :return: 校准回零状态
        """
        return self.__is_homed

    # Modify by sjhuang 20240612
    @staticmethod
    def is_support_direction_motion():
        """
            下装是否支持 持续的方向运动

            :return: 是否支持方向运动，Omni类型下装常见为单一运动模组。无需实现持续的方向控制
        """
        return False

    @staticmethod
    def get_vehicle_position_type():
        """
            下装运动定位类型

            :return: 定位类型
        """
        return VehiclePositionType.NumberAxis
    # Modify by sjhuang 20240612 end

    def initialize(self, address, model):
        """
            Omni下装初始化

            :param address: 初始化连接参数.
            :param model: 连接的Omni设备型号，该型号通过下划线’_‘分隔，常见为Omni_XXXX.

            :return:
        """
        try:
            self.__name = model.split("_")[1]
            self.__address = address
            logger.info("Initialize vehicle(%s) with OmniLibs" % self.__name)
            self.__driver.load(self.__name, parameters=address)
            # Add by sjhuang 20240709
            self.__is_homed = False
            # Add by sjhuang 20240709 end
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def finalize(self):
        """
            Omni下装反初始化

            :return:
        """
        try:
            self.__driver.finalize()
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def vehicle_home(self):
        """
            Omni下装校准归零

            :return:
        """
        try:
            self.__driver.calibrate(self.__driver.get_joint_ids())
            # Add by sjhuang 20240709
            self.__is_homed = True
            # Add by sjhuang 20240709 end
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def get_cur_lock(self):
        """
            Omni下装获取当前控制权限信息

            :return: 当前控制权限信息，Omni类型下装常见为单一运动模组。控制权信息为None
        """
        return None

    def get_battery(self):
        """
            Omni下装获取当前电池信息

            :return: 当前电池信息，Omni类型下装常见为单一运动模组。电池信息为None
        """
        return None

    def read_emergency_stop(self):
        """
            Omni下装获取当前急停信息

            :return: 当前急停信息
        """
        try:
            return self.__driver.motion_status.value & omni.ST_BIT0
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def get_vehicle_location(self):
        """
            Omni下装获取当前位置信息

            :return: 当前位置信息
        """
        try:
            position = self.__driver.get_joints(self.__driver.get_joint_ids())
            return position[0]
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def vehicle_goto_position(self, position, velocity, acceleration):
        """
            Omni下装运动到目标位置

            :param position: 目标位置
            :param velocity: 运动速度
            :param acceleration: 运动加速度

            :return:
        """
        self.check_event()
        try:
            motion_complete_limit = self.__driver.get_joint_parameters(self.__driver.get_joint_ids(),
                                                                       "motion_complete_limit")
            current = self.__driver.get_joints(self.__driver.get_joint_ids())
            if abs(float(position) - current[0]) > motion_complete_limit[0]:
                self.__driver.move_joints(self.__driver.get_joint_ids(),
                                          float(position), float(velocity), float(acceleration), True, advance=True)
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def vehicle_stop(self):
        """
            Omni下装运动停止

            :return:
        """
        try:
            self.__driver.stop()
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def check_event(self):
        """
            检查Omni下装是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error
        if not self.__is_homed:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, "Vehicle %s is not homed" % self.__name)
        # if not self.connected:
        #     raise VehicleError(VehicleErrorType.VehicleError_Disconnected, "Vehicle disconnected")

    def vehicle_reset(self):
        """
            Omni下装事件重置

            :return:
        """
        # 清除机械臂错误
        if self.last_error is not None:
            try:
                if self.last_error.message_code == VehicleErrorType.VehicleError_Disconnected:
                    # Finalize
                    try:
                        self.__driver.finalize()
                    except omni.OmniError as err:
                        logger.warning(err.message)
                    time.sleep(0.5)
                    self.__driver = omni.Driver()
                    self.__driver.load(self.__name, parameters=self.__address)
                    logger.info("Reinitialize vehicle(%s) with OmniLibs" % self.__name)
                    # 重新绑定机械臂事件
                    self.__driver.set_event_callback(self.vehicle_event_callback)
                    # Add by sjhuang 20240709
                    self.__is_homed = False
                    # Add by sjhuang 20240709 end
                else:
                    # if self.last_error.message_code == VehicleErrorType.VehicleError_Collision \
                    #         or self.last_error.message_code == VehicleErrorType.VehicleError_EmergencyStop:
                    self.__driver.recover()
                self.last_error = None
            except omni.OmniError as err:
                raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240617
    def enable_vehicle_event(self):
        """
            使能事件回调

            :return:
        """
        try:
            self.__driver.set_event_callback(self.vehicle_event_callback)
        except omni.OmniError as err:
            raise VehicleError(VehicleErrorType.VehicleError_ExecuteError, err.message)

    def vehicle_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        callback_event = {
            'type': event["event_type"],
            'content': event["content"]
        }
        if callback_event['type'] == omni.EVENT_COLLISION:
            callback_event['type'] = VehicleErrorType.VehicleError_Collision
        elif callback_event['type'] == omni.EVENT_DISCONNECTED:
            callback_event['type'] = VehicleErrorType.VehicleError_Disconnected
        elif callback_event['type'] == omni.EVENT_ESTOP:
            callback_event['type'] = VehicleErrorType.VehicleError_EmergencyStop
        else:
            callback_event['type'] = VehicleErrorType.VehicleError_ExecuteError
        self.last_error = VehicleError(callback_event['type'], callback_event['content'])
        # 外部回调
        if callable(self.callback):
            self.callback(callback_event)

    def vehicle_register_callback(self, callback):
        """
            注册事件回调

            :return:
        """
        self.callback = callback
    # Add by sjhuang 20240617 end
