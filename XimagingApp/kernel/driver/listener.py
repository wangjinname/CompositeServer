# -*- coding: utf-8 -*-
import datetime
import time
import threading
import copy

from RobotModule.vehicle.defines import VehicleErrorType
from XimagingApp.views.utils.accesstoken import AccessToken

from ..utils.defines import PoseModelType, GripStatus

from Utils.error import BaseError, ExecuteError
from Utils.defines import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('driver')


# *********************************************************************************************************************#
#
# 监听
#
# *********************************************************************************************************************#
class StatusListener(object):
    """
        监听管理
    """
    def __init__(self, interface):
        self.__interface = interface
        self.__monitor = None
        self.__poller = None
        self.__simulator = None

    @property
    def monitor(self):
        return self.__monitor

    @property
    def poller(self):
        return self.__poller

    @property
    def simulator(self):
        return self.__simulator

    def start_monitor(self):
        if self.__monitor is None:
            self.__monitor = Monitor(self.__interface)
        if self.__poller is None:
            self.__poller = Poller(self.__interface)
        if self.__simulator is None:
            self.__simulator = Simulator(self.__interface)

    def stop_monitor(self):
        if self.__monitor is not None:
            self.__monitor.shutdown()
        if self.__poller is not None:
            self.__poller.shutdown()
        if self.__simulator is not None:
            self.__simulator.shutdown()


class Monitor(threading.Thread):
    """
        监听线程
    """
    def __init__(self, interface):
        super(Monitor, self).__init__()
        self.__interface = interface
        self.__is_active = False
        # Emergency stop flag
        self.__robot_estop_flag = False
        self.__vehicle_estop_flag = False
        self.__last_estop_flag = False
        # Event stop flag
        self.__event_flag = False
        self.__last_event = None
        self.setDaemon(True)
        self.start()

    @property
    def is_active(self):
        return self.__is_active

    def run(self):
        # Emergency trigger
        self.__last_estop_flag = self.__interface.is_estop
        self.__is_active = True
        while self.__is_active:
            try:
                if self.__interface.is_initialized == INITIALIZED and self.__interface.base_mode:
                    # Emergency Stop checking
                    self.__emergency_stop_checking()
                    # Event checking
                    self.__event_checking()
                time.sleep(0.2)
            except Exception as err:
                print("Listener: %s" % err)
                # self.__is_active = False

    def __emergency_stop_checking(self):
        # 下装移动工具急停
        if self.__interface.get_vehicle_emergency():
            self.__interface.is_vehicle_estop = True
            self.__vehicle_estop_flag = True
            self.__interface.is_estop = True
        else:
            self.__interface.is_vehicle_estop = False

        # 上装机械臂急停
        if self.__interface.get_robot_emergency():
            self.__interface.is_robot_estop = True
            self.__robot_estop_flag = True
            self.__interface.is_estop = True
        else:
            self.__interface.is_robot_estop = False
        # Emergency Stop
        if self.__interface.is_estop and not self.__last_estop_flag:
            self.__interface.emergency_stop()
        self.__last_estop_flag = self.__interface.is_estop
        self.__recover_from_estop()

    def __recover_from_estop(self):
        # 上装机械臂急停后打开
        if self.__robot_estop_flag and not self.__interface.is_robot_estop:
            # self.__interface.load_robot()
            self.__robot_estop_flag = False

        # 下装移动工具急停后打开
        if self.__vehicle_estop_flag and not self.__interface.is_vehicle_estop and not self.__robot_estop_flag:
            # self.__interface.load_vehicle()
            self.__vehicle_estop_flag = False

        # 急停状态恢复
        if not self.__robot_estop_flag and not self.__vehicle_estop_flag:
            self.__interface.is_estop = False

    def __event_checking(self):
        if self.__last_event is None:
            self.__last_event = copy.deepcopy(self.__interface.events)
        else:
            events = copy.deepcopy(self.__interface.events)
            # 新增事件状态改变actual_device_status
            if events != {}:
                self.__interface.fao.actual_device_status = ACTUAL_DEVICE_STATUS_ERROR
            else:
                if self.__interface.is_initialized == INITIALIZED:
                    self.__interface.fao.actual_device_status = ACTUAL_DEVICE_STATUS_CONNECT
                else:
                    self.__interface.fao.actual_device_status = ACTUAL_DEVICE_STATUS_WARNING
            if events != {} and self.__last_event == {}:
                if not self.__event_flag:
                    self.__event_flag = True
            elif self.__last_event != {} and events == {}:
                if self.__event_flag:
                    self.__event_flag = False
                if self.__interface.is_software_estop:
                    logger.info("Event software stop clear")
                    self.__interface.is_software_estop = False
            if self.__event_flag:
                logger.info("Event software stop")
                self.__interface.emergency_stop()
                self.__event_flag = False
            self.__last_event = copy.deepcopy(events)

    def shutdown(self):
        self.__is_active = False
        self.join()


class Poller(threading.Thread):
    """
        轮询线程
    """
    def __init__(self, interface):
        super(Poller, self).__init__()
        # 初始参数
        self.__location = None
        # 句柄及关键标志
        self.__interface = interface
        self.__is_active = False
        # 控制权
        self.__access_token = AccessToken()
        # 启动线程
        self.setDaemon(True)
        self.start()

    @property
    def is_active(self):
        return self.__is_active

    def run(self):
        """
            轮询循环
        """
        self.__is_active = True
        location_check = False
        auto_charge = False
        charge_params = {'charge_need': 50, 'charge_only': 20, 'charged_full': 90, 'charged_ok': 40,
                         'wait_time': 600, 'charge_point': 'CP1', 'park_point': 'LM2'}
        if self.__interface.vehicle_model == "SEER":
            location_check = True
            if 'enable' in self.__interface.vehicle_auto_charge.keys() \
                    and 'charge_need' in self.__interface.vehicle_auto_charge.keys() \
                    and 'charge_only' in self.__interface.vehicle_auto_charge.keys() \
                    and 'charged_full' in self.__interface.vehicle_auto_charge.keys() \
                    and 'charged_ok' in self.__interface.vehicle_auto_charge.keys() \
                    and 'wait_time' in self.__interface.vehicle_auto_charge.keys() \
                    and 'charge_point' in self.__interface.vehicle_auto_charge.keys() \
                    and 'park_point' in self.__interface.vehicle_auto_charge.keys():
                if int(self.__interface.vehicle_auto_charge['enable']):
                    auto_charge = True
                    charge_params = {'charge_need': self.__interface.vehicle_auto_charge['charge_need'],
                                     'charge_only': self.__interface.vehicle_auto_charge['charge_only'],
                                     'charged_full': self.__interface.vehicle_auto_charge['charged_full'],
                                     'charged_ok': self.__interface.vehicle_auto_charge['charged_ok'],
                                     'wait_time': self.__interface.vehicle_auto_charge['wait_time'],
                                     'charge_point': self.__interface.vehicle_auto_charge['charge_point'],
                                     'park_point': self.__interface.vehicle_auto_charge['park_point']}
        while self.__is_active:
            if self.__interface.is_initialized == INITIALIZED and self.__interface.base_mode:
                # 当前下装位置检查
                try:
                    self.location_check(location_check)
                except Exception as err:
                    logger.warning("Location checking failed with error: %s" % repr(err))

                try:
                    self.auto_charge(auto_charge, charge_params)
                except Exception as err:
                    logger.warning("auto_charge failed with error: %s" % repr(err))
                    time.sleep(10)
            time.sleep(1)

    def location_check(self, location_check):
        if location_check and self.__interface.vehicle_enable:
            # 2023.01.19 nyz update
            # cur_location = self.__interface.vehicle.GetLocation()
            cur_location = self.__interface.vehicle.get_vehicle_location()
            # 2023.01.19 nyz update end
            if self.__location is None:
                self.__location = cur_location
            else:
                if self.__location != cur_location:
                    self.__location = cur_location
                    self.__interface.clear_cur_location_offset()

    def auto_charge(self, auto_charge, charge_params):
        if auto_charge and self.__interface.vehicle_enable and \
                (self.__interface.read_robot_status() != EQUIP_STATUS_TEACHING_READY
                 and self.__interface.read_robot_status() != EQUIP_STATUS_TEACHING_BUSY):
            cur_battery = self.__interface.vehicle.get_battery()
            battery_level = cur_battery['battery_level'] * 100
            charging = cur_battery['charging']
            if self.__access_token.Controller is None:
                # update by nyz 2024.2.22 state manager
                if not charging:
                    if battery_level < charge_params['charge_only']:
                        # TODO 会导致系统无法控制的异常
                        # self.__interface.is_available = False
                        if self.__interface.read_robot_status() == EQUIP_STATUS_READY \
                                and self.__interface.cache.get_grip() == GripStatus.Empty:
                            print("auto charge charge_only set_robot_status BUSY")
                            self.__interface.set_robot_status(EQUIP_STATUS_BUSY)
                            try:
                                print("auto charge charge_only move")
                                self.__interface.set_charge_flag(True)
                                self.__interface.vehicle_set_position(charge_params['charge_point'], 0.0, 0.0)
                                print("auto charge charge_only move ok")
                            except ExecuteError as err:
                                if err.message_code in [VehicleErrorType.VehicleError_AuthorityError, VehicleErrorType.VehicleError_EmergencyStop]:
                                    print("auto_charge charge_only error Authority or EmergencyStop : {0}".format(err))
                                else:
                                    print("auto_charge charge_only error : {0}".format(err))
                                    self.__interface.vehicle_set_position(charge_params['park_point'], 0.0, 0.0)
                                self.__interface.set_charge_flag(False)
                                self.__interface.set_robot_status(EQUIP_STATUS_READY)
                    elif battery_level < charge_params["charge_need"]:
                        if self.__interface.read_robot_status() == EQUIP_STATUS_READY \
                                and self.__interface.cache.get_grip() == GripStatus.Empty \
                                and (datetime.datetime.now() - self.__interface.get_status_start_time()).total_seconds() > charge_params['wait_time']:
                            print("auto charge charge_need set_robot_status BUSY")
                            self.__interface.set_robot_status(EQUIP_STATUS_BUSY)
                            try:
                                print("auto charge charge_need move")
                                self.__interface.set_charge_flag(True)
                                self.__interface.vehicle_set_position(charge_params['charge_point'], 0.0, 0.0)
                                print("auto charge charge_need move ok")
                            except ExecuteError as err:
                                if err.message_code in [VehicleErrorType.VehicleError_AuthorityError, VehicleErrorType.VehicleError_EmergencyStop]:
                                    print("auto_charge charge_need error Authority or EmergencyStop : {0}".format(err))
                                else:
                                    print("auto_charge charge_need error : {0}".format(err))
                                    self.__interface.vehicle_set_position(charge_params['park_point'], 0.0, 0.0)
                            print("auto_charge charge_need set_robot_status READY ")
                            self.__interface.set_charge_flag(False)
                            self.__interface.set_robot_status(EQUIP_STATUS_READY)
                        elif self.__interface.read_robot_status() == EQUIP_STATUS_BUSY:
                            self.__interface.set_status_start_time_now()
                    else:
                        self.__interface.is_available = True
                else:
                    # AGV在离开充电桩的运动过程中，离开动作已经开始，但最初的一段时间AGV依然接通着电，依然会处于充电中状态。
                    if battery_level > charge_params['charged_full']:
                        self.__interface.vehicle_set_position(charge_params['park_point'], 0.0, 0.0)
                        self.__interface.is_available = True
                        if self.__interface.read_robot_status() == EQUIP_STATUS_BUSY:
                            print("auto_charge charged_full set_robot_status READY ")
                            self.__interface.set_charge_flag(False)
                            self.__interface.set_robot_status(EQUIP_STATUS_READY)
                    elif battery_level > charge_params['charged_ok']:
                        if self.__interface.read_robot_status() == EQUIP_STATUS_BUSY:
                            print("auto_charge charged_ok set_robot_status READY ")
                            self.__interface.set_charge_flag(False)
                            self.__interface.set_robot_status(EQUIP_STATUS_READY)
                        self.__interface.is_available = True
                # update by nyz 2024.2.22 state manager end

    def shutdown(self):
        self.__is_active = False
        self.join()


class Simulator(threading.Thread):
    """
        仿真模拟线程
    """
    def __init__(self, interface):
        super(Simulator, self).__init__()
        # 句柄及关键标志
        self.__interface = interface
        self.__is_active = False
        # 数据池
        self.__current_pose = None
        # 启动线程
        self.setDaemon(True)
        self.start()

    @property
    def is_active(self):
        return self.__is_active

    @property
    def current_pose(self):
        return self.__current_pose

    def run(self):
        """
            轮询循环
        """
        self.__is_active = True
        while self.__is_active:
            if self.__interface.is_initialized == INITIALIZED and self.__interface.base_mode:
                # 机械臂姿态获取
                try:
                    self.__current_pose = self.__interface.get_current_pose(PoseModelType.EULER)
                except BaseError as err:
                    print("Get current pose with error: %s" % err.message)
                    time.sleep(2)
                except Exception as err:
                    print("Get current pose with unexcepted error: %s" % repr(err))
                    time.sleep(2)
            time.sleep(0.1)

    def shutdown(self):
        self.__is_active = False
        self.join()
