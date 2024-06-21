# -*- coding: utf-8 -*-
import os
import time
import socket
import threading
import json
import queue
import datetime
import uuid
import copy

import binascii
import struct
from numbers import Number

from RobotModule.vehicle.defines import *
from resources import DATA_PATH
from .command_map import *
from .error_map import *
from .defines import *

from Utils.error import *
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('SEER')


class DIO(object):
    def __init__(self, id, status):
        self.id = id
        self.status = status

    def dumps(self):
        return json.dumps({"id": self.id, "status": self.status}, ensure_ascii=False)


class SEER(object):
    def __init__(self):
        self.__seer_status = SEERStatus()
        self.__seer_navi = SEERNavigation()
        self.__seer_control = SEERControl()
        self.__seer_config = SEERConfig()
        self.__motion_thread = None
        self.__control_flg = False
        self.__is_connected = False
        self.__start_time = time.time()
        # Add by sjhuang 20240617
        # Callback handle
        self.callback = None

    @property
    def is_connected(self):
        return self.__is_connected

    def initialize(self, address, model=None):
        ip = address["ip"]
        if not self.__is_connected:
            self.__seer_status.initialize(ip)
            self.__seer_navi.initialize(ip)
            self.__seer_control.initialize(ip)
            self.__seer_config.initialize(ip)
            self.__is_connected = True

    def finalize(self):
        if self.__is_connected:
            self.__seer_status.finalize()
            self.__seer_navi.finalize()
            self.__seer_control.finalize()
            self.__is_connected = False

    # 2023.01.19 nyz update
    def vehicle_goto_position(self, position, velocity, acceleration, wait=True, timeout=0):
        if position is None or position == 0 or position == "":
            return True

        cur_lock = self.get_cur_lock()
        if cur_lock["locked"] and cur_lock["type"] != CURRENT_LOCK_RDS_CORE:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, -1,
                               "No control, Please obtain control by RoboshopPro.")
        if cur_lock["locked"] and cur_lock["type"] == CURRENT_LOCK_RDS_CORE:
            # check position
            if position != self.get_vehicle_location():
                raise VehicleError(VehicleErrorType.VehicleError_INTERACT, -1,
                                   "vehicle position error, please check the AGV RDS.")
            else:
                return True

        if len(position.strip()) > 0 and position != 0:
            if position != self.get_vehicle_location():
                dest = str(position)
                task_id = str(uuid.uuid1())
                self.__seer_navi.robot_task_gotarget_fixed_route(dest, "SELF_POSITION", task_id)
                if wait:
                    self.wait_for_navigation(timeout)
                # return VehicleMoveReturnType.VehicleMove_SUCC_NEED_CLEAR
                return True
            else:
                # return VehicleMoveReturnType.VehicleMove_SUCC_NOT_CLEAR
                return True
        else:
            # return VehicleMoveReturnType.VehicleMove_SUCC_NOT_CLEAR
            return True

    # def MoveTo(self, dest, wait=True, timeout=0):
    #     task_id = str(uuid.uuid1())
    #     self.__seer_navi.robot_task_gotarget_fixed_route(dest, "SELF_POSITION", task_id)
    #     if wait:
    #         self.wait_for_navigation(timeout)

    # 2023.01.19 nyz update end

    def wait_for_navigation(self, timeout=0):
        start = time.monotonic()
        while True:
            response = self.__seer_status.robot_status_task(simple=True)
            if response["task_status"] == 4:
                break
            if response["task_status"] == 5 or response["task_status"] == 6:
                raise ExecuteError(XIMAGING_ERROR_SEER_API_NAVI_FAILED, "Navigation failed")

            time.sleep(0.5)
            response = self.__seer_status.robot_status_block()
            if response["blocked"]:
                if time.monotonic() - start > timeout > 0:
                    raise ExecuteError(XIMAGING_ERROR_SEER_API_NAVI_BLOCKED, "Navigation blocked and timeout")
            else:
                start = time.monotonic()
            time.sleep(0.5)

    # 2023.01.19 nyz update
    def vehicle_home(self):
        if self.get_reloc() != RELOC_STATUS_SUCCESS:
            error_message = "Vehicle is not relocated."
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_INIT, error_message)

    # 2023.01.19 nyz update end

    def reloc(self, x=None, y=None, angle=None, length=None, home=None):
        self.__seer_control.robot_control_reloc(x, y, angle, length, home)
        while True:
            status = self.get_reloc()
            if status == RELOC_STATUS_RELOCING:
                time.sleep(1)
            elif status == RELOC_STATUS_COMPLETED:
                time.sleep(0.5)
                self.confirm_loc()
            elif status == RELOC_STATUS_FAILED:
                raise ExecuteError(XIMAGING_ERROR_SEER_API_CTRL_RELOC_FAILED, "Reloc failed")
            else:
                raise ExecuteError(XIMAGING_ERROR_SEER_API_CTRL_RELOC_UNEXPECTED, "Unexpected Reloc status")

    def confirm_loc(self):
        return self.__seer_control.robot_control_confirmloc()

    def get_vehicle_location(self):
        response = self.__seer_status.robot_status_loc()
        return response["current_station"]

    def get_reloc(self):
        response = self.__seer_status.robot_status_reloc()
        return response["reloc_status"]

    # 2023.01.19 nyz update
    def get_vehicle_position_type(self):
        """
            下装运动定位类型
            :return: 2D地图型
        """
        return VehiclePositionType.Map2D

    def vehicle_stop(self):
        self.__seer_navi.robot_task_cancel()

    def vehicle_reset(self):
        pass

    # def GetEmergency(self):
    def read_emergency_stop(self):
        response = self.__seer_status.robot_status_emergency()
        return response["emergency"]

    # 2023.01.19 nyz update end

    def get_cur_lock(self):
        response = self.__seer_status.robot_status_current_lock()
        return response

    def get_stations(self):
        response = self.__seer_status.robot_status_station()
        return response["stations"]

    def get_battery(self):
        response = self.__seer_status.robot_status_battery()
        return response

    def get_status_map(self):
        response = self.__seer_status.robot_status_map()
        return response

    def get_map_data(self, map_name):
        response = self.__seer_config.robot_config_downloadmap(map_name)
        # update by nyz 2024.2.2 download map
        with open(os.path.join(DATA_PATH, 'map.txt'), 'w') as file:
            file.write(str(response).replace("False", "0").replace("True", "1"))
        # update by nyz 2024.2.2 download map end

    # 2024.1.11 nyz update
    def vehicle_direction_motion(self, vx, vy, vw):
        self.__start_time = time.time()
        while True:
            if self.__control_flg:
                if time.time() - self.__start_time < 1.0:
                    self.__seer_control.robot_control_motion(vx, vy, vw)
                    time.sleep(0.2)
                else:
                    break
            else:
                self.__seer_control.robot_control_stop()
                break

    def vehicle_direction_motion_start(self, vx=0, vy=0, vw=0):
        try:
            try:
                if self.__motion_thread.is_alive():
                    self.vehicle_direction_motion_stop()
            except Exception as err:
                pass

            self.__control_flg = True
            self.__motion_thread = threading.Thread(target=self.vehicle_direction_motion, args=(vx, vy, vw,))
            self.__motion_thread.setDaemon(True)
            self.__motion_thread.start()
            return True
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, -1, "AGV Motion Error: " % str(err))

    def vehicle_direction_motion_keep(self):
        self.__start_time = time.time()
        return True

    def vehicle_direction_motion_stop(self):
        self.__control_flg = False
        try:
            self.__seer_control.robot_control_stop()
            self.__motion_thread.join()
            return True
        except Exception as err:
            raise VehicleError(VehicleErrorType.VehicleError_INTERACT, -2, "AGV Stop Error: " % str(err))

    def robot_lock(self):
        return self.__seer_config.robot_config_lock()

    def is_support_direction_motion(self):
        """
            下装是否支持 持续的方向运动
            :return: True
        """
        return True
    # 2024.1.11 nyz update end

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240617
    def enable_robot_event(self):
        """
            使能事件回调

            :return
        """
        pass

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        pass
        # callback_event = {
        #     'type': event["event_type"],
        #     'code': event["error_code"],
        #     'content': event["content"]
        # }
        # if callback_event['type'] == omni.EVENT_COLLISION:
        #     callback_event['type'] = VehicleErrorType.VehicleError_COLLISION
        # if callback_event['type'] == omni.EVENT_DISCONNECTED:
        #     callback_event['type'] = VehicleErrorType.VehicleError_CONNECT
        # if callback_event['type'] == omni.EVENT_ESTOP:
        #     callback_event['type'] = VehicleErrorType.VehicleError_ESTOP
        # # 外部回调
        # if callable(self.callback):
        #     self.callback(callback_event)

    def robot_register_callback(self, callback):
        """
            注册事件回调
        """
        self.callback = callback
    # Add by sjhuang 20240617 end


class SEERStatus(object):
    def __init__(self):
        self.__ip = None
        self.__netprotocol = None
        self.__is_initialized = False

    def initialize(self, ip):
        if self.__netprotocol is None:
            self.__ip = ip
            self.__netprotocol = NetProtocol(self.__ip, 19204)
            self.__is_initialized = True

    def finalize(self):
        if self.__netprotocol is not None:
            self.__netprotocol.finalize()
            self.__is_initialized = False

    def robot_status_info(self):
        """
        查询机器人信息
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-info.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1000, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_info")

    def robot_status_run(self):
        """
        查询机器人运行信息
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-run.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1002, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_run")

    def robot_status_loc(self):
        """
        查询机器人位置
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-loc.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1004, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_loc")

    def robot_status_speed(self):
        """
        查询机器人速度
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-speed.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1005, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_speed")

    def robot_status_block(self):
        """
        查询机器人的被阻挡状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-block.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1006, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_block")

    def robot_status_battery(self, simple=None):
        """
        查询机器人电池状态
        :param:
            - simple: 是否只返回简单数据, true = 是，false = 否，缺省则为否
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-battery.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if simple is not None:
                if not isinstance(simple, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'simple' must be type of bool or None")
                msg["simple"] = simple
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1007, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_battery")

    def robot_status_motor(self, motor_names=None):
        """
        查询电机状态信息
        :param:
            - motor_names: 根据电机名称查询指定电机状态信息, 如果缺省该字段表示查询所有电机状态信息
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-motor.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if motor_names is not None:
                if not isinstance(motor_names, list):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'motor_names' must be type of list or None")
                msg["motor_names"] = motor_names
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1040, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_motor")

    def robot_status_laser(self, return_beams3D=False):
        """
        查询机器人激光点云数据
        :param:
            - return_beams3D: 是否返回多线激光数据，true = 返回，false = 不返回，缺省则为不返回
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-laser.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if return_beams3D is not None:
                if not isinstance(return_beams3D, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'return_beams3D' must be type of bool or None")
                msg["return_beams3D"] = return_beams3D
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1009, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_laser")

    def robot_status_path(self):
        """
        查询机器人自由导航路径数据
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-path.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1010, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_path")

    def robot_status_area(self):
        """
        查询机器人当前所在区域
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-area.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1011, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_area")

    def robot_status_emergency(self):
        """
        查询机器人急停按钮的状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-emergency.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1012, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_emergency")

    def robot_status_io(self):
        """
        查询机器人 I/O 数据
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-io.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1013, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_io")

    def robot_status_imu(self):
        """
        查询机器人 IMU 数据
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-imu.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1014, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_imu")

    def robot_status_rfid(self):
        """
        查询 RFID 数据
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-rfid.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1015, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_rfid")

    def robot_status_ultrasonic(self):
        """
        查询机器人的超声传感器数据
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-ultrasonic.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1016, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_ultrasonic")

    def robot_status_pgv(self):
        """
        查询二维码数据(PGV)数据
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-pgv.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1017, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_pgv")

    def robot_status_encoder(self):
        """
        查询编码器脉冲值
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-encoder.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1018, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_encoder")

    def robot_status_task(self, simple=None):
        """
        查询机器人当前的导航状态, 导航站点, 导航相关路径(已经经过的站点, 尚未经过的站点)等
        :param:
            - simple: 是否只返回简单数据, true = 是，false = 否，缺省则为否
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-task.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if simple is not None:
                if not isinstance(simple, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'simple' must be type of bool or None")
                msg["simple"] = simple
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1020, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_task")

    def robot_status_task_status_package(self, task_ids=None):
        """
        查询机器人任务状态
        :param:
            - task_ids: 数组中指定所需查询的任务 task_id
                        如果数组为空，则响应也为空；
                        如果缺省该字段，则返回机器人最近已完成的一个任务状态和所有未完成的任务状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-task-status-package.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if task_ids is not None:
                if not isinstance(task_ids, list):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'task_ids' must be type of list or None")
                msg["task_ids"] = task_ids
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1110, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_task_status_package")

    def robot_status_reloc(self):
        """
        查询机器人当前的定位状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-reloc.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1021, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_reloc")

    def robot_status_loadmap(self):
        """
        查询机器人当前地图载入状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-loadmap.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1022, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_loadmap")

    def robot_status_slam(self):
        """
        查询机器人当前的扫图状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-slam.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1025, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_slam")

    def robot_status_jack(self):
        """
        查询顶升机构状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-jack.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1027, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_jack")

    def robot_status_fork(self):
        """
        查询货叉(叉车)状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-fork.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1028, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_fork")

    def robot_status_roller(self):
        """
        查询辊筒(皮带)状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-roller.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1029, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_roller")

    def robot_status_dispatch(self):
        """
        查询机器人当前的调度状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-dispatch.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1030, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_dispatch")

    def robot_status_alarm(self):
        """
        查询机器人当前的报警状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-alarm.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1050, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_alarm")

    def robot_status_all1(self, keys=None, return_laser=None, return_beams3D=None):
        """
        查询批量数据1
        :param:
            - keys: 只返回数组中指定的 key-value，缺省则为返回所有数据
            - return_laser: 是否返回激光数据（即1009的数据），true = 返回，false = 不返回，缺省则为返回
            - return_beams3D: 是否返回多线激光数据（即1009中多线的数据），true = 返回，false = 不返回，缺省则为不返回
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-all1.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if keys is not None:
                if not isinstance(keys, list):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'keys' must be type of list or None")
                msg["keys"] = keys
            if return_laser is not None:
                if not isinstance(return_laser, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'return_laser' must be type of bool or None")
                msg["return_laser"] = return_laser
            if return_beams3D is not None:
                if not isinstance(return_beams3D, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'return_beams3D' must be type of bool or None")
                msg["return_beams3D"] = return_laser
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1100, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_all1")

    def robot_status_all2(self, return_laser=None):
        """
        查询批量数据2
        :param:
            - return_laser: 是否返回激光数据（即1009的数据），true = 返回，false = 不返回，缺省则为返回
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-all2.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if return_laser is not None:
                if not isinstance(return_laser, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'return_laser' must be type of bool or None")
                msg["return_laser"] = return_laser
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1101, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_all2")

    def robot_status_all3(self):
        """
        查询批量数据3
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-all3.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1102, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_all3")

    def robot_status_current_lock(self):
        """
        查询当前控制权所有者
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-current-lock.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1060, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_current_lock")

    def robot_status_map(self):
        """
        查询机器人载入的地图以及储存的地图
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-map.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1300, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_map")

    def robot_status_station(self):
        """
        查询机器人当前载入地图中的站点信息
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-station.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1301, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_station")

    def robot_status_mapmd5(self, map_names):
        """
        查询指定地图列表的MD5值
        :param:
            - map_names: 需要查询的地图列表，应该保证机器人中存在地图列表中所有的地图
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-mapmd5.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(map_names, list):
                raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'map_names' must be type of list")
            msg["map_names"] = map_names
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1302, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_mapmd5")

    def robot_status_params(self, plugin=None, param=None):
        """
        查询机器人参数信息
        :param:
            - plugin: 参数所属的插件名, 如果缺省, 表示查询所有插件的所有参数
            - param: 参数名, 如果 plugin 存在，但 param 缺省，代表查询该插件的所有参数。否则查询该插件的指定参数
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-params.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if plugin is not None:
                if not isinstance(plugin, str):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'plugin' must be type of str or None")
                msg["plugin"] = plugin
            if param is not None:
                if not isinstance(param, str):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'param' must be type of str or None")
                msg["param"] = param
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1400, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_params")

    def robot_status_downloadfile(self, type=None, file_path=None):
        """
        查询机器人参数信息
        :param:
            - type: 机器人文件的类型，“app”=机器人程序目录下的文件，“users”=机器人用户目录下的文件
            - file_path: 机器人文件的相对路径，针对于type指定的文件类型
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-downloadfile.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if type is not None:
                if not isinstance(type, str):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'type' must be type of str or None")
                msg["type"] = type
            if file_path is not None:
                if not isinstance(file_path, str):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'file_path' must be type of str or None")
                msg["file_path"] = file_path
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1800, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_downloadfile")

    def robot_status_removefile(self, type=None, file_path=None):
        """
        删除机器人文件
        :param:
            - type: 机器人文件的类型，“app”=机器人程序目录下的文件，“users”=机器人用户目录下的文件，“submaps”=机器人子地图目录下的子地图
            - file_path: 	机器人文件的相对路径，针对于type指定的文件类型
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-removefile.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if type is not None:
                if not isinstance(type, str):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'type' must be type of str or None")
                msg["type"] = type
            if file_path is not None:
                if not isinstance(file_path, str):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'file_path' must be type of str or None")
                msg["file_path"] = file_path
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1801, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_removefile")

    def robot_status_submaps_list(self, map_name):
        """
        查询机器人子地图
        :param:
            - map_name: 需要查询子地图的母地图名字
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-submaps-list.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(map_name, str):
                raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'map_name' must be type of str")
            msg["map_name"] = map_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1802, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_submaps_list")

    def robot_status_canframe(self):
        """
        查询驱动器参数
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-canframe.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1750, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_canframe")

    def robot_status_gnsscheck(self, id):
        """
        查询机器人 GNSS 连接状态
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-gnsscheck.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if id is not None:
                if not isinstance(id, str):
                    raise ParamError(XIMAGING_ERROR_SEER_STATUS_PARAM, "'id' must be type of str or None")
                msg["id"] = id
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1802, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_gnsscheck")

    def robot_status_gnss_list(self):
        """
        查询机器人 GNSS 设备列表
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-gnss-list.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1761, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_gnss_list")

    def robot_status_sound(self):
        """
        查询当前播放音频名称
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/status-api/robot-status-sound.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(1850, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_STATUS_INIT, "NetProcotol is not initialized when executing robot_status_sound")


class SEERControl(object):
    def __init__(self):
        self.__ip = None
        self.__netprotocol = None
        self.__is_initialized = False

    def initialize(self, ip):
        if self.__netprotocol is None:
            self.__ip = ip
            self.__netprotocol = NetProtocol(self.__ip, 19205)
            self.__is_initialized = True

    def finalize(self):
        if self.__netprotocol is not None:
            self.__netprotocol.finalize()
            self.__is_initialized = False

    def robot_control_stop(self):
        """
        停止开环运动
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/control-api/robot-control-stop.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(2000, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_INIT, "NetProcotol is not initialized when executing robot_control_stop")

    def robot_control_reloc(self, x=None, y=None, angle=None, length=None, home=None):
        """
        重定位
        :param:
            - x: 世界坐标系中的 x 坐标, 单位 m
            - y: 世界坐标系中的 y 坐标, 单位 m
            - angle: 世界坐标系中的角度, 单位 rad
            - length: 重定位区域半径，单位 m
            - home: 在 RobotHome 重定位(若为 true, 前三个参数无效, 并从 Roboshop 参数配置中的 RobotHome1-5 重定位, 若 RobotHome1-5 未配置, 则不做任何操作。若缺省则认为是 false)
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/control-api/robot-control-reloc.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if x is not None:
                if not isinstance(x, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x' must be type of number or None")
                msg["x"] = x
            if y is not None:
                if not isinstance(y, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y' must be type of number or None")
                msg["y"] = y
            if angle is not None:
                if not isinstance(angle, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'angle' must be type of number or None")
                msg["angle"] = angle
            if length is not None:
                if not isinstance(length, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'length' must be type of number or None")
                msg["length"] = length
            if home is not None:
                if not isinstance(home, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'home' must be type of bool or None")
                msg["home"] = home
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(2002, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_INIT, "NetProcotol is not initialized when executing robot_control_reloc")

    def robot_control_confirmloc(self):
        """
        确认定位正确
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/control-api/robot-control-comfirmloc.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(2003, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_INIT, "NetProcotol is not initialized when executing robot_control_confirmloc")

    def robot_control_cancelreloc(self):
        """
        取消重定位
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/control-api/robot-control-cancelreloc.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(2004, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_INIT, "NetProcotol is not initialized when executing robot_control_cancelreloc")

    def robot_control_motion(self, vx=None, vy=None, w=None, steer=None, real_steer=None, duration=None):
        """
        开环运动
        :param:
            - vx: 机器人在机器人坐标系中的 x 轴方向速度, 若缺省则认为是 0, 单位 m/s
            - vy: 机器人在机器人坐标系中的 y 轴方向速度, 若缺省则认为是 0, 单位 m/s
            - w: 机器人在机器人坐标系中的角速度(即顺时针转为负, 逆时针转为正), 若缺省则认为是 0, 单位 rad/s
            - steer: -2= 一键回零，1=15° 递增，-1=15° 递减（机器人坐标系），仅当单舵轮机器人时该值有效，该字段存在时，不响应 vy 和 w，此时 vx 含义变为舵轮线速度
            - real_steer: 目标舵角值（机器人坐标系）, 单位 rad, 仅当单舵轮机器人时该值有效，该字段存在时，不响应 vy 和 w，此时 vx 含义变为舵轮线速度，优先级大于 steer
            - duration: 机器人使用开环速度运动的持续时间, 单位 ms, 0= 一直保持当前开环速度运动, 该参数缺省时，使用参数配置中 ControlMotionDuration 的数值
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/control-api/robot-control-motion.html
        """
        logger.info("robot_control_motion  __netprotocol ：{0}".format(self.__netprotocol))
        if self.__netprotocol is not None:
            msg = dict()
            if vx is not None:
                if not isinstance(vx, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'vx' must be type of number or None")
                msg["vx"] = vx
            if vy is not None:
                if not isinstance(vy, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'vy' must be type of number or None")
                msg["vy"] = vy
            if w is not None:
                if not isinstance(w, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'w' must be type of number or None")
                msg["w"] = w
            if steer is not None:
                if not isinstance(steer, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'steer' must be type of number or None")
                msg["steer"] = steer
            if real_steer is not None:
                if not isinstance(real_steer, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'real_steer' must be type of number or None")
                msg["real_steer"] = real_steer
            if duration is not None:
                if not isinstance(duration, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'duration' must be type of number or None")
                msg["duration"] = duration
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(2010, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_INIT, "NetProcotol is not initialized when executing robot_control_motion")

    def robot_control_loadmap(self, map_name):
        """
        切换载入的地图
        :param:
            - map_name: 	要切换的地图名(不能包含中文等非法字符, 只能使用 0-9, a-z, A-Z, -, _)
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/control-api/robot-control-loadmap.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(map_name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'map_name' must be type of str or None")
            msg["map_name"] = map_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(2022, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_INIT, "NetProcotol is not initialized when executing robot_control_loadmap")

    def robot_control_clearmotorencoder(self, name):
        """
        电机编码器标零
        :param:
            - name: 要标零的电机名
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/control-api/robot-control-clearmotorencoder.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'name' must be type of str or None")
            msg["name"] = name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(2024, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_CTRL_INIT, "NetProcotol is not initialized when executing robot_control_clearmotorencoder")


class SEERNavigation(object):
    def __init__(self):
        self.__ip = None
        self.__netprotocol = None
        self.__is_initialized = False

    def initialize(self, ip):
        if self.__netprotocol is None:
            self.__ip = ip
            self.__netprotocol = NetProtocol(self.__ip, 19206)
            self.__is_initialized = True

    def finalize(self):
        if self.__netprotocol is not None:
            self.__netprotocol.finalize()
            self.__is_initialized = False

    def robot_task_pause(self):
        """
        暂停当前导航
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-pause.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3001, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_pause")

    def robot_task_resume(self):
        """
        继续当前导航
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-resume.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3002, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_resume")

    def robot_task_cancel(self):
        """
        取消当前导航
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-cancel.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3003, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_cancel")

    def robot_task_gotarget_fixed_route(self, id, source_id, task_id, angle=None, method=None,
                                        max_speed=None, max_wspeed=None, max_acc=None, max_wacc=None,
                                        duration=None, orientation=None, spin=None, delay=None, rot_dir=None, skill_name=None):
        """
        纯固定路径导航
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - angle: 目标站点(世界坐标系)的角度值, 单位 rad
            - method: 运动方式，只能为 "forward"(正走) 或 "backward"(倒走)，如果缺省则使用路径上配置的方式
            - max_speed: 最大速度, 单位 m/s
            - max_wspeed: 最大角速度, 单位 rad/s
            - max_acc: 最大加速度, 单位 m/s^2
            - max_wacc: 最大角加速度, 单位 rad/s^2
            - duration: 导航结束后，机器人等待时间，单位 ms
            - orientation: 全向车保持的角度（暂不使用，//TODO）
            - spin: 是否随动
            - delay: 延迟结束导航状态的时间，单位 ms，缺省为 0
            - rot_dir: -1: 顺时针转, 0: 朝近的方向旋转, 1: 逆时针转
            - skill_name: "Action"表达在当前点作动作，或者“GotoSpecifiedPose”表示路径导航
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if angle is not None:
                if not isinstance(angle, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'angle' must be type of number or None")
                msg["angle"] = angle
            if method is not None:
                if not isinstance(method, str):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'method' must be type of str or None")
                msg["method"] = method
            if max_speed is not None:
                if not isinstance(max_speed, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'max_speed' must be type of number or None")
                msg["max_speed"] = max_speed
            if max_wspeed is not None:
                if not isinstance(max_wspeed, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'max_wspeed' must be type of number or None")
                msg["max_wspeed"] = max_wspeed
            if max_acc is not None:
                if not isinstance(max_acc, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'max_acc' must be type of number or None")
                msg["max_acc"] = max_acc
            if max_wacc is not None:
                if not isinstance(max_wacc, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'max_wacc' must be type of number or None")
                msg["max_wacc"] = max_wacc
            if duration is not None:
                if not isinstance(duration, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'duration' must be type of number or None")
                msg["duration"] = duration
            if orientation is not None:
                if not isinstance(orientation, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'orientation' must be type of number or None")
                msg["orientation"] = orientation
            if spin is not None:
                if not isinstance(spin, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'spin' must be type of bool or None")
                msg["spin"] = spin
            if delay is not None:
                if not isinstance(delay, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'delay' must be type of number or None")
                msg["delay"] = delay
            if rot_dir is not None:
                if not isinstance(rot_dir, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'rot_dir' must be type of number or None")
                msg["rot_dir"] = rot_dir
            if skill_name is not None:
                if not isinstance(skill_name, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'skill_name' must be type of str or None")
                msg["skill_name"] = skill_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_fixed_route")

    def robot_task_gotarget_fixed_route_with_pgv(self, id, source_id, task_id,
                                                 use_pgv=None, pgv_adjust_dist=None, pgv_adjust_cx=None,
                                                 pgv_ajdust_cy=None, pgv_x_adjust=None, use_down_pgv=None):
        """
        固定路径导航PGV二次定位调整
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - use_pgv: 是否采用上视pgv识别二维码进行位置的二次调整
            - pgv_adjust_dist: 二次调整的范围的最大半径，（用于第3，4种调整方式）
            - pgv_adjust_cx: 二次调整范围中心x在二维码坐标系(这个坐标系与当前机器人坐标系平行）下的位置，（用于第4种调整方式）
            - pgv_ajdust_cy: 二次调整范围中心y在二维码坐标系(这个坐标系与当前机器人坐标系平行）下的位置，（用于第4种调整方式）
            - pgv_x_adjust: 在 PGV 调整模式下，只对小车x方向的误差进行调整，（用于第2种调整方式）
            - use_down_pgv: 是否采用下视pgv识别二维码进行位置的二次调整
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if use_pgv is not None:
                if not isinstance(use_pgv, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'use_pgv' must be type of bool or None")
                msg["use_pgv"] = use_pgv
            if pgv_adjust_dist is not None:
                if not isinstance(pgv_adjust_dist, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'pgv_adjust_dist' must be type of number or None")
                msg["pgv_adjust_dist"] = pgv_adjust_dist
            if pgv_adjust_cx is not None:
                if not isinstance(pgv_adjust_cx, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'pgv_adjust_cx' must be type of number or None")
                msg["pgv_adjust_cx"] = pgv_adjust_cx
            if pgv_ajdust_cy is not None:
                if not isinstance(pgv_ajdust_cy, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'pgv_ajdust_cy' must be type of number or None")
                msg["pgv_ajdust_cy"] = pgv_ajdust_cy
            if pgv_x_adjust is not None:
                if not isinstance(pgv_x_adjust, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'pgv_x_adjust' must be type of number or None")
                msg["pgv_x_adjust"] = pgv_x_adjust
            if use_down_pgv is not None:
                if not isinstance(use_down_pgv, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'use_down_pgv' must be type of bool or None")
                msg["use_down_pgv"] = use_down_pgv
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_fixed_route_with_pgv")

    def robot_task_gotarget_operation_with_jack(self, id, source_id, task_id, operation=None, jack_height=None):
        """
        固定路径导航带有 operation(顶升设备)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - operation: 控制顶升设备的动作，支持的动作, JackLoad（顶升抬起加载货物）, JackUnload(顶升下降), JackHeight(顶升顶高), Wait(不做动作)
            - jack_height: 顶升的高度，如果JackLoad和JackUnload时，采用此数值作为顶升目标高度
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if operation is not None:
                if not isinstance(operation, str):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'operation' must be type of str or None")
                msg["operation"] = operation
            if jack_height is not None:
                if not isinstance(jack_height, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'jack_height' must be type of number or None")
                msg["jack_height"] = jack_height
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_jack")

    def robot_task_gotarget_operation_with_fork(self, id, source_id, task_id, operation=None, start_height=None, fork_mid_height=None, end_height=None, fork_dist=None):
        """
        固定路径导航带有 operation(货叉设备)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - operation: 控制货叉设备的动作，支持的动作, ForkLoad（货叉抬起加载货物）, ForkUnload(货叉下降), ForkHeight(货叉顶高), ForkForward(货叉前移）, Wait(不做动作)
            - start_height: 货叉起步前的举升高度
            - fork_mid_height: 顶升的高度，如果JackLoad和JackUnload时，采用此数值作为顶升目标高度
            - end_height: 顶升的高度，如果JackLoad和JackUnload时，采用此数值作为顶升目标高度
            - fork_dist: 顶升的高度，如果JackLoad和JackUnload时，采用此数值作为顶升目标高度
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if operation is not None:
                if not isinstance(operation, str):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'operation' must be type of str or None")
                msg["operation"] = operation
            if start_height is not None:
                if not isinstance(start_height, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'start_height' must be type of number or None")
                msg["start_height"] = start_height
            if fork_mid_height is not None:
                if not isinstance(start_height, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'fork_mid_height' must be type of number or None")
                msg["fork_mid_height"] = fork_mid_height
            if end_height is not None:
                if not isinstance(end_height, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'end_height' must be type of number or None")
                msg["end_height"] = end_height
            if fork_dist is not None:
                if not isinstance(fork_dist, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'fork_dist' must be type of number or None")
                msg["fork_dist"] = fork_dist
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_fork")

    def robot_task_gotarget_operation_with_roller(self, id, source_id, task_id, operation=None, direction=None):
        """
        固定路径导航带有 operation(顶升设备)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - operation: 控制滚筒设备的动作，支持的动作, RollerLoad（滚筒加载货物）, RollerRoll (滚筒转动),
            RollerPreLoad (滚筒预加载货物), RollerStop (滚筒停止）, RollerPass, RollerInverse, RollerInverseReset
            - direction: left（左）, right（右）, front（前）, back（后）
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if operation is not None:
                if not isinstance(operation, str):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'operation' must be type of str or None")
                msg["operation"] = operation
            if direction is not None:
                if not isinstance(direction, str):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'direction' must be type of str or None")
                msg["direction"] = direction
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_roller")

    def robot_task_gotarget_operation_with_hook(self, id, source_id, task_id, operation=None):
        """
        固定路径导航带有 operation(牵引设备)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - operation: 控制牵引设备的动作，支持的动作, HookLoad（牵引货物）, HookUnload (卸载货物), Wait（不做动作）
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if operation is not None:
                if not isinstance(operation, str):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'operation' must be type of str or None")
                msg["operation"] = operation
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_hook")

    def robot_task_gotarget_operation_with_sounds(self, id, source_id, task_id, name=None, loop=None, stop=None):
        """
        固定路径导航带有 operation(音频设备)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - name: 音频名称
            - loop: 0:只播放一次, 1:表示循环播放
            - stop: 0：表示不处理, 1：表示关闭
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            sounds_args = dict()
            if name is not None:
                if not isinstance(name, str):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'name' must be type of str or None")
                sounds_args["name"] = name
            if loop is not None:
                if not isinstance(loop, int):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'loop' must be type of int or None")
                sounds_args["loop"] = loop
            if stop is not None:
                if not isinstance(stop, int):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'stop' must be type of int or None")
                sounds_args["stop"] = stop
            msg["operation"] = "sound"
            msg["sounds_args"] = sounds_args
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_sounds")

    def robot_task_gotarget_operation_with_waitdi(self, id, source_id, task_id, DI, timeout=None):
        """
        固定路径导航带有 operation(等待DI触发)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - DI: DI的json object包含id和status
            - timeout: 任务完成的超时时间 s
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            args = dict()
            if not isinstance(DI, list):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'DI' must be type of DIO list or None")
            for di in DI:
                if not isinstance(di, DIO):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'DI' must be type of DIO list or None")
                args["DI"] = di.dumps()
            if timeout is not None:
                if not isinstance(timeout, float):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'timeout' must be type of float or None")
                args["timeout"] = timeout
            msg["args"] = args
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_waitdi")

    def robot_task_gotarget_operation_with_setdo(self, id, source_id, task_id, DO):
        """
        固定路径导航带有 operation(控制DO开关)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - DO: DO的json object包含id和status
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            args = dict()
            if not isinstance(DO, list):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'DI' must be type of DIO list or None")
            for do in DO:
                if not isinstance(do, DIO):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'DI' must be type of DIO list or None")
                args["DO"] = do.dumps()
            msg["args"] = args
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_setdo")

    def robot_task_gotarget_operation_with_script(self, id, source_id, task_id, script_name, script_args=None, script_stage=None):
        """
        固定路径导航带有 operation(运行脚本)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - script_name: 脚本文件名称(实际为脚本相对路径)
            - script_args: 脚本的输入参数，为JSON字符串
            - script_stage: 0: 导航前执行脚本, 1: 导航过程中执行脚本, 2: 导航完成后执行的脚本
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if not isinstance(script_name, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'script_name' must be type of str or None")
            msg["script_name"] = script_name
            if script_args is not None:
                if not isinstance(script_args, dict):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'script_args' must be type of dict or None")
                msg["script_args"] = script_args
            if script_stage is not None:
                if not isinstance(script_stage, int):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'script_stage' must be type of int or None")
                msg["script_stage"] = script_stage
            msg["operation"] = "Script"
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_script")

    def robot_task_gotarget_operation_with_pgv(self, id, source_id, task_id, use_pgv, use_down_pgv):
        """
        固定路径导航带有 operation(在二维码上调整)
        :param:
            - id: 目标站点名称, 当机器人在原地执行operation时，其固定值为 "SELF_POSITION"
            - source_id: 起始站点名称,当起始位置不在一个站点上，而是机器人当前位置时，其值固定为"SELF_POSITION"
            - task_id: 任务编号
            - use_pgv: 是否进行上视pgv调整
            - use_down_pgv: 是否进行下视pgv调整
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-gotarget.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            if not isinstance(source_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'source_id' must be type of str or None")
            msg["source_id"] = source_id
            if not isinstance(task_id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_id' must be type of str or None")
            msg["task_id"] = task_id
            if not isinstance(use_pgv, bool):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'use_pgv' must be type of bool or None")
            msg["use_pgv"] = use_pgv
            if not isinstance(use_down_pgv, bool):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'use_down_pgv' must be type of bool or None")
            msg["use_down_pgv"] = use_down_pgv
            msg["operation"] = "GoPGV"
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3051, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_gotarget_operation_with_pgv")

    def robot_task_target_path(self, id):
        """
        获取路径导航的路径
        :param:
            - id: 目标站点的 id
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-target-path.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'id' must be type of str or None")
            msg["id"] = id
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3053, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_target_path")

    def robot_task_translate(self, dist, vx=None, vy=None, mode=None):
        """
        平动，以固定速度直线运动固定距离
        :param:
            - dist: 直线运动距离, 绝对值, 单位: m
            - vx: 机器人坐标系下 X 方向运动的速度, 正为向前, 负为向后, 单位: m/s
            - vy: 机器人坐标系下 Y 方向运动的速度, 正为向左, 负为向右, 单位: m/s
            - mode: 0 = 里程模式(根据里程进行运动), 1 = 定位模式, 若缺省则默认为里程模式
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-translate.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(dist, Number):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'dist' must be type of Number or None")
            msg["dist"] = dist
            if vx is not None:
                if not isinstance(vx, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'vx' must be type of Number or None")
                msg["vx"] = vx
            if vy is not None:
                if not isinstance(vy, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'vy' must be type of Number or None")
                msg["vy"] = vy
            if mode is not None:
                if not isinstance(mode, int):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'mode' must be type of int or None")
                msg["mode"] = mode
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3055, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_translate")

    def robot_task_turn(self, angle, vw, mode=None):
        """
        平动，以固定速度直线运动固定距离
        :param:
            - angle: 转动的角度(机器人坐标系), 绝对值, 单位 rad, 可以大于 2π
            - vw: 转动的角速度(机器人坐标系), 正为逆时针转, 负为顺时针转 单位 rad/s
            - mode: 0 = 里程模式(根据里程进行运动), 1 = 定位模式, 若缺省则默认为里程模式
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-turn.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(angle, Number):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'angle' must be type of Number or None")
            msg["angle"] = angle
            if not isinstance(vw, Number):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'vw' must be type of Number or None")
            msg["vw"] = vw
            if mode is not None:
                if not isinstance(mode, int):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'mode' must be type of int or None")
                msg["mode"] = mode
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3056, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_turn")

    def robot_task_spin(self, increase_spin_angle=None, robot_spin_angle=None, global_spin_angle=None, spin_direction=None):
        """
        对托盘进行旋转
        :param:
            - increase_spin_angle: 在当前托盘角度基础上增加一个角度, 角度为正数则逆时针旋转, 为负数顺时针旋转
            - robot_spin_angle: 将托盘的角度转到机器人坐标系下的一个角度。spin_direction为0, 则就近转过去; spin_direction为1, 则逆时针转过去; spin_direction为-1, 则顺时针转过去
            - global_spin_angle: 将托盘的角度转到世界坐标系下的一个角度。spin_direction为0, 则就近转过去; spin_direction为1, 则逆时针转过去; spin_direction为-1, 则顺时针转过去
            - spin_direction: 0 = 就近, 1 = 逆时针, -1=顺时针
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-spin.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if increase_spin_angle is not None:
                if not isinstance(increase_spin_angle, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'increase_spin_angle' must be type of Number or None")
                msg["increase_spin_angle"] = increase_spin_angle
            if robot_spin_angle is not None:
                if not isinstance(robot_spin_angle, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'robot_spin_angle' must be type of Number or None")
                msg["robot_spin_angle"] = robot_spin_angle
            if global_spin_angle is not None:
                if not isinstance(global_spin_angle, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'global_spin_angle' must be type of Number or None")
                msg["global_spin_angle"] = global_spin_angle
            if spin_direction is not None:
                if not isinstance(spin_direction, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'spin_direction' must be type of Number or None")
                msg["spin_direction"] = spin_direction
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3057, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_spin")

    def robot_task_circular(self, rot_radius=None, rot_degree=None, rot_speed=None, mode=None):
        """
        对托盘进行旋转
        :param:
            - rot_radius: 旋转半径, 单位m; 圆心在机器人坐标系左边为正, 右边为负
            - rot_degree: 旋转角度, 单位度
            - rot_speed: 旋转速度, 单位为 rad/s, 如果是负数, 则说明是顺时针走
            - mode: 0 = 里程模式(根据里程进行运动), 1 = 定位模式, 若缺省则默认为里程模式
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-circular.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if rot_radius is not None:
                if not isinstance(rot_radius, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'rot_radius' must be type of Number or None")
                msg["rot_radius"] = rot_radius
            if rot_degree is not None:
                if not isinstance(rot_degree, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'rot_degree' must be type of Number or None")
                msg["rot_degree"] = rot_degree
            if rot_speed is not None:
                if not isinstance(rot_speed, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'rot_speed' must be type of Number or None")
                msg["rot_speed"] = rot_speed
            if mode is not None:
                if not isinstance(mode, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'mode' must be type of Number or None")
                msg["mode"] = mode
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3058, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_circular")

    def robot_task_cleartargetlist(self):
        """
        清除指定导航路径
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-task-cleartargetlist.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3067, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_task_cleartargetlist")

    def robot_tasklist_status(self, with_robot_status=None, task_list_name=None):
        """
        对托盘进行旋转
        :param:
            - with_robot_status: 如果为 true ，返回机器人状态数据，目前状态数据里，只有电量信息
            - task_list_name: 需要查询的任务链名称，该任务链为最近一次执行过（执行中）的任务链。如果能查询到这个任务链，则返回详情，如果没有，则 taskListStatus 返回404
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-tasklist-status.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if with_robot_status is not None:
                if not isinstance(with_robot_status, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'with_robot_status' must be type of bool or None")
                msg["with_robot_status"] = with_robot_status
            if task_list_name is not None:
                if not isinstance(task_list_name, Number):
                    raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'task_list_name' must be type of Number or None")
                msg["task_list_name"] = task_list_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3101, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_tasklist_status")

    def robot_tasklist_name(self, name):
        """
        对托盘进行旋转
        :param:
            - name: 预存的任务链的名称(使用 Roboshop 上传)
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/task-api/robot-tasklist-name.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(name, str):
                raise ParamError(XIMAGING_ERROR_SEER_NAVI_PARAM, "'name' must be type of str or None")
            msg["name"] = name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(3106, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_tasklist_name")


class SEERConfig(object):
    def __init__(self):
        self.__ip = None
        self.__netprotocol = None
        self.__is_initialized = False

    def initialize(self, ip):
        if self.__netprotocol is None:
            self.__ip = ip
            self.__netprotocol = NetProtocol(self.__ip, 19207)
            self.__is_initialized = True

    def finalize(self):
        if self.__netprotocol is not None:
            self.__netprotocol.finalize()
            self.__is_initialized = False

    def robot_config_require(self):
        """
        回收控制权
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-require.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4001, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_require")

    def robot_config_release(self):
        """
        释放控制权
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-release.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4002, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_release")

    def robot_config_lock(self):
        """
        抢占控制权
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-lock.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4005, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_lock")

    def robot_config_unlock(self):
        """
        释放控制权
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-unlock.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4006, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_unlock")

    def robot_config_src_require(self):
        """
        SRC 控制模式
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-src-require.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4003, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_src_require")

    def robot_config_src_release(self):
        """
        SRC 监听模式
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-src-release.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4004, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_src_release")

    def robot_config_uploadmap(self):
        """
        上传地图到机器人
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-uploadmap.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4010, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_uploadmap")

    def robot_config_downloadmap(self, map_name):
        """
        从机器人下载地图
        :param:
            - map_name: 地图名(不能包含中文等非法字符, 只能使用 0-9, a-z, A-Z, -, _)
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-downloadmap.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(map_name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'map_name' must be type of str or None")
            msg["map_name"] = map_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            logger.info("robot_config_downloadmap")
            response = self.__netprotocol.interact(4011, msg)
            logger.info("robot_config_downloadmap ok")
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_downloadmap")

    def robot_config_removemap(self, map_name):
        """
        删除机器人上的地图
        :param:
            - map_name: 地图名(不能包含中文等非法字符, 只能使用 0-9, a-z, A-Z, -, _)
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-removemap.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(map_name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'map_name' must be type of str or None")
            msg["map_name"] = map_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4012, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_removemap")

    def robot_config_ultrasonic(self, id, valid):
        """
        配置超声
        :param:
            - id: 超声的 ID
            - valid: 是否启动, false = 禁用, true = 启用
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-ultrasonic.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, Number):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'id' must be type of number or None")
            msg["id"] = id
            if not isinstance(valid, bool):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'valid' must be type of bool or None")
            msg["valid"] = valid
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4130, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_ultrasonic")

    def robot_config_DI(self, id, valid):
        """
        配置 DI
        :param:
            - id: 超声的 ID
            - valid: 是否启动, false = 禁用, true = 启用
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-DI.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(id, Number):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'id' must be type of number or None")
            msg["id"] = id
            if not isinstance(valid, bool):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'valid' must be type of bool or None")
            msg["valid"] = valid
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4140, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_DI")

    def robot_config_motor_calib(self, motor_name):
        """
        配置 DI
        :param:
            - motor_name: 电机名称（机器人模型中）
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-motor-calib.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(motor_name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'motor_name' must be type of str or None")
            msg["motor_name"] = motor_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4150, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_motor_calib")

    def robot_config_motor_clear_fault(self, motor_name):
        """
        电机清错
        :param:
            - motor_name: 电机名称（机器人模型中）
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-motor-clear-fault.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(motor_name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'motor_name' must be type of str or None")
            msg["motor_name"] = motor_name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4150, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_motor_clear_fault")

    def robot_config_model(self):
        """
        上传模型文件到机器人
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-model.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4200, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_model")

    def robot_config_addobstacle(self, name, x1, y1, x2, y2, x3, y3, x4, y4):
        """
        插入动态障碍物(机器人坐标系)
        :param:
            - name: 障碍物名称, 需要唯一
            - x1: 矩形第一个顶点的 x 坐标(机器人坐标系), 单位 m
            - y1: 矩形第一个顶点的 y 坐标(机器人坐标系), 单位 m
            - x2: 矩形第二个顶点的 x 坐标(机器人坐标系), 单位 m
            - y2: 矩形第二个顶点的 y 坐标(机器人坐标系), 单位 m
            - x3: 矩形第三个顶点的 x 坐标(机器人坐标系), 单位 m
            - y3: 矩形第三个顶点的 y 坐标(机器人坐标系), 单位 m
            - x4: 矩形第四个顶点的 x 坐标(机器人坐标系), 单位 m
            - y4: 矩形第四个顶点的 y 坐标(机器人坐标系), 单位 m
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-addobstacle.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'name' must be type of str or None")
            msg["name"] = name
            if not isinstance(x1, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x1' must be type of float or None")
            msg["x1"] = x1
            if not isinstance(y1, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y1' must be type of float or None")
            msg["y1"] = y1
            if not isinstance(x2, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x2' must be type of float or None")
            msg["x2"] = x2
            if not isinstance(y2, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y2' must be type of float or None")
            msg["y2"] = y2
            if not isinstance(x3, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x3' must be type of float or None")
            msg["x3"] = x3
            if not isinstance(y3, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y3' must be type of float or None")
            msg["y3"] = y3
            if not isinstance(x4, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x4' must be type of float or None")
            msg["x4"] = x4
            if not isinstance(y4, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y4' must be type of float or None")
            msg["y4"] = y4
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4350, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_addobstacle")

    def robot_config_addgobstacle(self, name, x1, y1, x2, y2, x3, y3, x4, y4):
        """
        插入动态障碍物(世界坐标系)
        :param:
            - name: 障碍物名称, 需要唯一
            - x1: 矩形第一个顶点的 x 坐标(世界坐标系), 单位 m
            - y1: 矩形第一个顶点的 y 坐标(世界坐标系), 单位 m
            - x2: 矩形第二个顶点的 x 坐标(世界坐标系), 单位 m
            - y2: 矩形第二个顶点的 y 坐标(世界坐标系), 单位 m
            - x3: 矩形第三个顶点的 x 坐标(世界坐标系), 单位 m
            - y3: 矩形第三个顶点的 y 坐标(世界坐标系), 单位 m
            - x4: 矩形第四个顶点的 x 坐标(世界坐标系), 单位 m
            - y4: 矩形第四个顶点的 y 坐标(世界坐标系), 单位 m
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-addgobstacle.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'name' must be type of str or None")
            msg["name"] = name
            if not isinstance(x1, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x1' must be type of float or None")
            msg["x1"] = x1
            if not isinstance(y1, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y1' must be type of float or None")
            msg["y1"] = y1
            if not isinstance(x2, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x2' must be type of float or None")
            msg["x2"] = x2
            if not isinstance(y2, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y2' must be type of float or None")
            msg["y2"] = y2
            if not isinstance(x3, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x3' must be type of float or None")
            msg["x3"] = x3
            if not isinstance(y3, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y3' must be type of float or None")
            msg["y3"] = y3
            if not isinstance(x4, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'x4' must be type of float or None")
            msg["x4"] = x4
            if not isinstance(y4, float):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'y4' must be type of float or None")
            msg["y4"] = y4
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4351, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_addgobstacle")

    def robot_config_removeobstacle(self, name):
        """
        移除动态障碍物
        :param:
            - name: 插入过的障碍物名称, 如果缺省, 则移除所有插入过的动态障碍物
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-removeobstacle.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(name, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'name' must be type of str or None")
            msg["name"] = name
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4352, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_removeobstacle")

    def robot_config_clear_goodsshape(self):
        """
        清除货架描述文件
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-clear-goodsshape.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4356, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_clear_goodsshape")

    def robot_config_set_shelfshape(self, object_path):
        """
        设置货架描述文件
        :param:
            - object_path: 货架描述文件相对路径(不能包含中文等非法字符, 只能使用 0-9, a-z, A-Z, -, _)
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-set-shelfshape.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(object_path, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'object_path' must be type of str or None")
            msg["object_path"] = object_path
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4356, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_set_shelfshape")

    def robot_config_seterror(self, message):
        """
        设置第三方 Error
        :param:
            - message: Error 的描述，仅限英文
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-seterror.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(message, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'message' must be type of str or None")
            msg["message"] = message
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4800, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_seterror")

    def robot_config_clearerror(self):
        """
        清除第三方 Error
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-clearerror.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4801, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_clearerror")

    def robot_config_setwarning(self, message):
        """
        设置第三方 Warning
        :param:
            - message: Warning 的描述，仅限英文
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-setwarning.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if not isinstance(message, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'message' must be type of str or None")
            msg["message"] = message
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4802, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_setwarning")

    def robot_config_clearwarning(self):
        """
        清除第三方 Warning
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-clearwarning.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4803, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_clearwarning")

    def robot_config_clearallerrors(self):
        """
        清除机器人当前所有报错
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-clearallerrors.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4009, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_clearallerrors")

    def robot_config_push(self, interval=None, included_fields=None, excluded_fields=None, persistent=None):
        """
        配置机器人推送端口
        :param:
            - interval: 消息推送时间间隔（ms）
            - included_fields: 设置消息中包含的字段
            - excluded_fields: 设置消息中排除的字段
            - persistent: 设置该配置是否持久化保存（重启有效）
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-push.html
        """
        if self.__netprotocol is not None:
            msg = dict()
            if interval is not None:
                if not isinstance(interval, int):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'interval' must be type of int or None")
                msg["interval"] = interval
            if included_fields is not None:
                if not isinstance(included_fields, list):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'included_fields' must be type of list or None")
                msg["included_fields"] = included_fields
            if excluded_fields is not None:
                if not isinstance(excluded_fields, list):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'excluded_fields' must be type of list or None")
                msg["excluded_fields"] = excluded_fields
            if persistent is not None:
                if not isinstance(persistent, bool):
                    raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'persistent' must be type of bool or None")
                msg["persistent"] = persistent
            msg = json.dumps(msg, ensure_ascii=False) if msg else ""
            response = self.__netprotocol.interact(4091, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_push")

    def robot_config_setparams(self, params):
        """
        临时修改机器人参数
        :param:
            - params: 机器人参数
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-setparams.html
        """
        if self.__netprotocol is not None:
            if not isinstance(params, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'params' must be type of str or None")
            msg = params
            response = self.__netprotocol.interact(4100, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_setparams")

    def robot_config_saveparams(self, params):
        """
        临时修改机器人参数
        :param:
            - params: 机器人参数
        :return: https://books.seer-group.com/public/netprotocol/3.3/zh/dev-integration/netprotocol/tcp-ip/config-api/robot-config-saveparams.html
        """
        if self.__netprotocol is not None:
            if not isinstance(params, str):
                raise ParamError(XIMAGING_ERROR_SEER_CTRL_PARAM, "'params' must be type of str or None")
            msg = params
            response = self.__netprotocol.interact(4101, msg)
            if response.ret_code != SEER_NO_ERROR:
                raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_EXEC, response.err_msg)
            else:
                return response.msg
        else:
            raise ExecuteError(XIMAGING_ERROR_SEER_NAVI_INIT, "NetProcotol is not initialized when executing robot_config_saveparams")


# TODO

####################################################################################################################
# Modbus RTU工具
# FORMAT
def HEXS2HEXB(value):
    value = value.replace(" ", "")
    return bytes.fromhex(value)


def HEXB2HEXS(value):
    return value.hex().upper()


def HEXS2FLOAT(value, byte_num=4, little=True, reverse=False):
    value = value.replace(" ", "").rjust(byte_num * 2, '0')
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i * 2 - 2:i * 2]
        value = raw_value

    if little:
        value = struct.unpack('>f', bytes.fromhex(value))[0]
    else:
        value = struct.unpack('<f', bytes.fromhex(value))[0]
    return value


def HEXS2INT(value, byte_num=1, unsigned=True, reverse=False):
    value = value.replace(" ", "").rjust(byte_num * 2, '0')
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i * 2 - 2:i * 2]
        value = raw_value

    if unsigned:
        value = int(value, 16)
    else:
        bit = 8 * byte_num
        value = int(value, 16)
        if value > 2 ** (bit - 1) - 1:
            value = 2 ** bit - value
            value = 0 - value
    return value


def INT2HEXS(value, byte_num=1, unsigned=True, reverse=False):
    if unsigned:
        value = hex(value)
        value = value.replace("0x", "")
    else:
        bits = 8 * byte_num
        if (value > 2 ** (bits - 1) - 1):
            raise Exception("Input data is too big, can not transform to %s bytes hex number" % str(byte_num))
        if (value < -2 ** (bits - 1)):
            raise Exception("Input data is too small, can not transform to %s bytes hex number" % str(byte_num))

        if (value < 0):
            value = 2 ** bits + value
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            value = hex(int(binary_value, 2))
            value = value.replace("0x", "")
        else:
            binary_value = bin(value)
            binary_value = binary_value[2:len(binary_value)]
            for i in range(0, bits - len(binary_value)):
                binary_value = '0' + binary_value
            value = hex(int(binary_value, 2))
            value = value[2:len(value)]

    value = value.replace(" ", "").rjust(byte_num * 2, '0').upper()
    if reverse:
        raw_value = ""
        for i in range(byte_num, 0, -1):
            raw_value += value[i * 2 - 2:i * 2]
        value = raw_value
    return value


def HEXS2STR(value):
    str_bin = binascii.unhexlify(value)
    return str_bin.decode('utf-8')


def STR2HEXS(value):
    hexs = binascii.b2a_hex(str(value).encode("utf-8")).decode("utf-8")
    return hexs.upper()


class ITask(object):
    def __init__(self, index, cmd, msg):
        self.index = index
        self.cmd = cmd
        self.msg = msg


class IResponse(object):
    def __init__(self, index, cmd, msg, create_on, ret_code, err_msg):
        self.index = index
        self.cmd = cmd
        self.msg = msg
        self.create_on = create_on
        self.ret_code = ret_code
        self.err_msg = err_msg

    def __str__(self):
        return "(index: %s, cmd: %s, msg: %s, create_on: %s, ret_code: %s, err_msg: %s)" \
               % (self.index, self.cmd, self.msg, self.create_on, self.ret_code, self.err_msg)


class NetProtocol(threading.Thread):
    QUEUE_SIZE = 128

    HEAD = 0x5A
    VERSION = 0x01
    INDEX = 0x00
    FRAME_LEN = 0x10

    def __init__(self, ip, port, timeout=5.0):
        super().__init__()
        self.setDaemon(True)
        self.__IPADDR = ip
        self.__PORT = port
        self.__TIMEOUT = timeout

        self.__socket = None
        self.__isAlive = False

        self.__buffer = ""

        self.__req_queue = queue.Queue(self.QUEUE_SIZE)
        self.__res_pool = dict()
        # self.__res_queue = queue.Queue(self.QUEUE_SIZE)

        try:
            self.__socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.__socket.settimeout(self.__TIMEOUT)
            self.__socket.connect((self.__IPADDR, self.__PORT))
            self.start()
        except Exception as err:
            raise CommError(XIMAGING_ERROR_SEER_INIT, "Can not initialize NetProtocol with error: %s" % repr(err))

    def run(self):
        self.__isAlive = True
        self.__buffer = b''
        while self.__isAlive:
            task = None
            try:
                task = self.__req_queue.get(timeout=1)
            except Exception as err:
                if repr(err) != "Empty()":
                    print("Queue error: " + repr(err))
            finally:
                if task is not None:
                    start = time.monotonic()
                    while self.__isAlive:
                        if time.monotonic() - start > self.__TIMEOUT:
                            create_on = datetime.datetime.now().isoformat(timespec="milliseconds") + "Z"
                            response = IResponse(task.index, CMDMAP[task.cmd]["res"], "", create_on,
                                                 SEER_SEND_TIMED_OUT, "Send request error")
                            # self.__res_queue.put(response)
                            self.__res_pool[task.index] = response
                            break

                        try:
                            self.__socket.send(bytes.fromhex(self.__to_frame(task.index, task.cmd, task.msg)))
                            response_frame = bytes.fromhex(self.__to_response(task.index))
                            while self.__isAlive:
                                try:
                                    msg = self.__socket.recv(2048)
                                    if msg == b'':
                                        raise Exception("Receive empty msg.")
                                    else:
                                        self.__buffer += msg
                                        if self.__buffer != "":
                                            key = self.__buffer.find(response_frame)
                                            if key != -1:
                                                self.__buffer = self.__buffer[key:]
                                                key_frame = self.__buffer[:self.FRAME_LEN]
                                                length = HEXS2INT(HEXB2HEXS(key_frame[4:8]))
                                                cmd = HEXS2INT(HEXB2HEXS(key_frame[8:10]))
                                                if cmd != CMDMAP[task.cmd]["res"]:
                                                    create_on = datetime.datetime.now().isoformat(timespec="milliseconds") + "Z"
                                                    response = IResponse(task.index, CMDMAP[task.cmd]["res"], "", create_on, SEER_CMD_ERROR, "Return Command is not matching")
                                                    # self.__res_queue.put(response)
                                                    self.__res_pool[task.index] = response
                                                    break
                                                if len(self.__buffer) < self.FRAME_LEN + length:
                                                    continue
                                                else:
                                                    try:
                                                        json_frame = json.loads(self.__buffer[self.FRAME_LEN:self.FRAME_LEN + length].decode("utf-8"), strict=False)
                                                    except Exception as err:
                                                        create_on = datetime.datetime.now().isoformat(timespec="milliseconds") + "Z"
                                                        response = IResponse(task.index, CMDMAP[task.cmd]["res"], "", create_on, SEER_JSON_ERROR, "Load JSON error: %s" % repr(err))
                                                        # self.__res_queue.put(response)
                                                        self.__res_pool[task.index] = response
                                                        break
                                                    try:
                                                        creat_on = json_frame["create_on"]
                                                    except Exception as err:
                                                        creat_on = ""
                                                    ret_code = 0
                                                    if "ret_code" in json_frame.keys():
                                                        ret_code = json_frame["ret_code"]
                                                    err_msg = ""
                                                    if "err_msg" in json_frame.keys():
                                                        err_msg = json_frame["err_msg"]
                                                    response = IResponse(task.index, CMDMAP[task.cmd]["res"], json_frame, creat_on, ret_code, err_msg)
                                                    # self.__res_queue.put(response)
                                                    self.__res_pool[task.index] = response
                                                    break
                                except Exception as err:
                                    print("Recv error: " + repr(err))
                                    if str(err) != 'timed out':
                                        self.reconnect()
                                    else:
                                        pass
                            break
                        except Exception as err:
                            print("Send error: " + repr(err))
                            self.reconnect()
                else:
                    time.sleep(0.05)

    def interact(self, cmd, message):
        if self.__isAlive:
            if self.__socket is not None:
                index = self.__get_index()
                task = ITask(index, cmd, message)
                while self.__req_queue.full():
                    time.sleep(0.01)
                self.__req_queue.put(task)
                # while self.__res_queue.empty():
                #     time.sleep(0.01)
                # response = self.__res_queue.get()
                while self.__isAlive:
                    if index in self.__res_pool.keys():
                        response = copy.deepcopy(self.__res_pool[index])
                        self.__res_pool.pop(index)
                        # print(response, "\n")
                        return response
                    else:
                        time.sleep(0.01)
            else:
                raise CommError(XIMAGING_ERROR_SEER_INACTIVE, "Socket is unavailable.")
        else:
            raise CommError(XIMAGING_ERROR_SEER_INACTIVE, "NetProtocol is not alive.")

    def reconnect(self):
        if self.__socket is not None:
            try:
                self.__socket.shutdown(2)
                self.__socket.close()
            except Exception as e:
                logger.info("Close socket, ready for reconnecting, error report: %s" % str(e))
            finally:
                self.__socket = None
                self.__buffer = ""

        while self.__isAlive:
            try:
                if self.__socket is None:
                    self.__socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.__socket.settimeout(self.__TIMEOUT)
                    self.__socket.connect((self.__IPADDR, self.__PORT))
                    self.__buffer = ""
            except Exception as e:
                logger.info("reconnect socket, error report: %s" % str(e))
                self.__socket = None
                time.sleep(3)

            if self.__socket is not None:
                logger.info("the socket successfuly connected")
                break

    def finalize(self):
        self.__isAlive = False
        if self.__socket is not None:
            try:
                self.__socket.shutdown(2)
                self.__socket.close()
                self.__socket = None
                self.__buffer = ""
            except Exception as err:
                logger.info("Close socket, error report: %s." % repr(err))

    def __to_frame(self, index, cmd, message):
        try:
            length = len(message)
            key_frame = INT2HEXS(self.HEAD, byte_num=1) + INT2HEXS(self.VERSION, byte_num=1) + INT2HEXS(index, byte_num=2) + \
                        INT2HEXS(length, byte_num=4) + INT2HEXS(cmd, byte_num=2) + INT2HEXS(0, byte_num=6) + STR2HEXS(message)
            frame = key_frame
            return frame
        except Exception as err:
            raise CommError(XIMAGING_ERROR_SEER_FRAME, "Can not generate to frame with error: %s" % repr(err))

    def __to_response(self, index):
        try:
            response = INT2HEXS(self.HEAD, byte_num=1) + INT2HEXS(self.VERSION, byte_num=1) + INT2HEXS(index, byte_num=2)
            return response
        except Exception as err:
            raise CommError(XIMAGING_ERROR_SEER_FRAME, "Can not generate to response frame with error: %s" % repr(err))

    def __get_index(self):
        self.INDEX += 1
        if self.INDEX > 65535:
            self.INDEX = 0
        return self.INDEX


if __name__ == "__main__":
    seer = SEER()
    seer.initialize("192.168.193.5")
    # seer.MoveTo("LM2")
    # seer.MoveTo("LM1")
    # print(seer.GetReloc())
    # print(seer.get_vehicle_location())
    # print(seer.get_vehicle_location())
    # print(seer.Reloc(x=2.811, y=0.709, angle=-3.1416))
    seer.finalize()

    # seer_status = SEERStatus("192.168.193.5")
    # seer_status.initialize()
    # time.sleep(1)
    # start_ = time.monotonic()
    # print(seer_status.robot_status_battery(simple=True))
    # print(seer_status.robot_status_battery(simple=False))
    # print(time.monotonic() - start_)
    # seer_status.finalize()
    # time.sleep(1)

    # net_protocol = SEER()
    # net_protocol.connect("192.168.192.5")
    # time.sleep(2)
    # net_protocol.MoveTo("LM1")
    # # print(net_protocol.GetBatteryLevel())
    # time.sleep(1)
    # net_protocol.finalize()
    # time.sleep(3)
