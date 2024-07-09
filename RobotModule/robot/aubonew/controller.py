# -*- coding: utf-8 -*-
# Thirdparty
import datetime
import numpy
import math
import os
import signal
import threading
import time
import platform
from enum import Enum
from math import pi, radians
import multiprocessing
from multiprocessing import Queue

# Location
from ..defines import *

# Utils
from Utils.unit import OrientationMethod
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('aubo')

from .libs import libpyauboi5


# 2023.11.14 nyz add
class RobotInfo:
    i3 = dict()
    i3["axis_number"] = '6'
    i3["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i3["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i3["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i3["work_radius"] = '0.625'
    c3 = dict()
    c3["axis_number"] = '6'
    c3["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c3["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    c3["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    c3["work_radius"] = '0.625'
    i5 = dict()
    i5["axis_number"] = '6'
    i5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i5["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i5["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i5["work_radius"] = '0.8865'
    c5 = dict()
    c5["axis_number"] = '6'
    c5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c5["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    c5["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    c5["work_radius"] = '0.8865'
    i7 = dict()
    i7["axis_number"] = '6'
    i7["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i7["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i7["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i7["work_radius"] = '0.7865'
    i10 = dict()
    i10["axis_number"] = '6'
    i10["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i10["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i10["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i10["work_radius"] = '1.35'
    i12 = dict()
    i12["axis_number"] = '6'
    i12["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i12["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i12["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i12["work_radius"] = '1.25'
    i16 = dict()
    i16["axis_number"] = '6'
    i16["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i16["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i16["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i16["work_radius"] = '0.9675'
    i20 = dict()
    i20["axis_number"] = '6'
    i20["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i20["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i20["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i20["work_radius"] = '1.65'


# /********************************************************************************************************************/
# /*****************************************      Aubo New Robot Controller      **************************************/
# /********************************************************************************************************************/
class Auboi5RobotNew:
    # 客户端个数
    __client_count = 0

    def __init__(self, config):
        Auboi5RobotNew.__client_count += 1
        # Config
        self.config = config
        # State related
        self.rshd = -1
        self.connected = False
        self.last_error = RobotError()
        self.last_event = RobotEvent()
        self.is_estop = False
        # Callback handle
        self.callback = None
        # Event Enabled flag
        self.event_enabled = False
        # Coordinate related
        self.coordinate = {}
        # 2023.04.11 nyz add
        self.motion_queue = Queue()
        self.motion_process = multiprocessing.Process(target=self.teach_motion, args=(self.motion_queue,))
        self.motion_process.daemon = True
        self.motion_target = None
        self.move_state = False
        # 2023.04.11 nyz add end

    def __del__(self):
        Auboi5RobotNew.__client_count -= 1
        self.uninitialize()

    def __str__(self):
        return "RSHD={0}, connected={1}".format(self.rshd, self.connected)

    @staticmethod
    def raise_error(error_type, error_code, error_msg):
        """
            抛出异常事件
        """
        raise RobotError(error_type, error_code, error_msg)

    @staticmethod
    def get_event_type_no_error():
        return RobotEventType.NoError

    @staticmethod
    def initialize():
        """
            初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        result = libpyauboi5.initialize()
        if result == RobotErrorType.RobotError_SUCC:
            return RobotErrorType.RobotError_SUCC
        else:
            return RobotErrorType.RobotError_RSHD_INIT_FAILED

    @staticmethod
    def uninitialize():
        """
            反初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        libpyauboi5.uninitialize()
        return RobotErrorType.RobotError_SUCC

    def create_context(self):
        """
            创建机械臂控制上下文句柄

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.rshd = libpyauboi5.create_context()
        return self.rshd

    def get_context(self):
        """
            获取机械臂当前控制上下文

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return self.rshd

    def connect(self):
        """
            链接机械臂

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        ip = '127.0.0.1'
        if "ip" in self.config.keys():
            ip = self.config["ip"]
        port = 8899
        if "port" in self.config.keys():
            port = self.config["port"]
        logger.info("connect ip={0}, port={1}".format(ip, port))
        if self.rshd >= 0:
            if not self.connected:
                if libpyauboi5.login(self.rshd, ip, port) == 0:
                    self.connected = True
                    time.sleep(0.1)
                    return RobotErrorType.RobotError_SUCC
                else:
                    logger.error("login failed!")
                    return RobotErrorType.RobotError_LOGIN_FAILED
            else:
                logger.info("already connected.")
                return RobotErrorType.RobotError_SUCC
        else:
            logger.error("RSHD uninitialized!!!")
            return RobotErrorType.RobotError_RSHD_UNINIT

    # 2023.11.14 nyz add
    def get_robot_info(self, model):
        return RobotInfo.__dict__[model]

    def disconnect(self):
        """
            断开机械臂链接

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if self.rshd >= 0 and self.connected:
            libpyauboi5.logout(self.rshd)
            self.connected = False
            time.sleep(0.5)
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        collision = 6
        if "collision" in self.config.keys():
            collision = self.config["collision"]
        tool_dynamics = RobotDefaultParameters.tool_dynamics
        if "payload" in self.config.keys():
            tool_dynamics["payload"] = self.config["payload"]
        if "COM" in self.config.keys():
            tool_dynamics["position"] = self.config["COM"]

        # update by nyz 2024.2.1
        if self.rshd == -1:
            libpyauboi5.initialize()
            self.rshd = libpyauboi5.create_context()

        if not self.connected:
            ret = self.connect()
            if ret != RobotErrorType.RobotError_SUCC:
                raise Exception("Robot connect error. Please check the "
                                "RobotControlBox and network, then try again later.")
        # update by nyz 2024.2.1 end

        self.check_event()
        # 设置工具端电源为24V
        self.set_tool_power_type(RobotToolPowerType.OUT_24V)
        # 设置工具端IO_0和IO_1为输出
        self.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_0, RobotToolDigitalIoDir.IO_OUT)
        self.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_1, RobotToolDigitalIoDir.IO_OUT)
        # 初始化全局配置文件
        self.init_profile()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.robot_startup(self.rshd, collision, tool_dynamics)
            time.sleep(0.5)
            return result
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def init_profile(self):
        """
            初始化机械臂控制全局属性

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.init_global_move_profile(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.robot_shutdown(self.rshd)
            time.sleep(0.5)
            return result
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def check_event(self):
        """
            检查机械臂是否发生异常事件
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise self.last_error
        if self.rshd == -1 or not self.connected:
            self.raise_error(RobotErrorType.RobotError_NoLink, 0, "no socket link")

    def reset_event(self):
        """
            重置机械臂异常
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            self.last_error = RobotError()

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    def enable_robot_event(self):
        """
            使能事件回调

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            self.set_robot_event_callback(self.robot_event_callback)
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        print("error={0}".format(event))
        # 2023.04.11 nyz add end
        if event['type'] == RobotEventType.RobotEvent_softEmergency \
                or (event['type'] == 2403 and event['content'] == "Robot teachpendant emergency stop") \
                or (event['type'] == 2401 and event['content'] == "Robot extern emergency stop"):
            self.is_estop = True
        if event['type'] == RobotEventType.RobotEvent_exitSoftEmergency:
            self.is_estop = False

        # update by nyz 2024.2.1
        if (event['type'] == 2600 and "power off" in event['content']) or event['code'] == 10007 or \
                event['code'] == 10003 or ("no socket link" in event['content']):
            print("disconnect")
            self.disconnect()
        # update by nyz 2024.2.1 end

        if event['type'] not in RobotEventType.NoError:
            self.last_error = RobotError(event['type'], event['code'], event['content'])
        else:
            self.last_event = RobotEvent(event['type'], event['code'], event['content'])

        # 外部回调
        if callable(self.callback):
            self.callback(event)

    def robot_register_callback(self, callback):
        """
            注册事件回调
        """
        self.callback = callback

    def set_robot_event_callback(self, callback):
        """
            设置机械臂事件回调函数
        """
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_robot_event_callback(self.rshd, callback)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_LOGIN_FAILED

    # ///////////////////////////////////////////////////////////
    # IO function declarations
    # ///////////////////////////////////////////////////////////
    def get_board_io_config(self, io_type=RobotIOType.User_DO):
        """
            获取面板IO配置

            :prams io_type: IO类型

            :return
            成功返回: IO配置
            [{"id": ID
             "name": "IO名字"
             "addr": IO地址
             "type": IO类型
             "value": IO当前值},]
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_board_io_config(self.rshd, io_type)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def set_io_status(self, io_name, io_value):
        if io_value != 0 and io_value != 1:
            raise Exception("The io_value is wrong.")

        type, io, no = io_name.split("_")
        index = int(no)
        name = self.get_do_name(type, index)
        if io != "O":
            raise Exception("The io_name is wrong.")

        if "EndTool" in type:
            self.set_tool_io_status(name, io_value)
            time.sleep(1)
            value = self.get_tool_io_status(name)
        elif "ControlBox" in type:
            self.set_board_io_status(RobotIOType.User_DO, name, io_value)
            time.sleep(1)
            value = self.get_board_io_status(RobotIOType.User_DO, name)
        elif "Extend" in type:
            raise Exception("Extend IO type is not supported by aubo.")
        else:
            raise Exception("The IO type is wrong.")
        if int(value) != io_value:
            raise Exception("set_io_status is error.")

    # 2024.07.08 check class by nyz add
    def read_io_status(self, io_name):
        type, io, no = io_name.split("_")
        index = int(no)
        name = self.get_do_name(type, index)

        if self.rshd >= 0 and self.connected:
            if "EndTool" in type:
                return self.get_tool_io_status(name)
            elif "ControlBox" in type:
                return self.get_board_io_status(RobotIOType.User_DO, name)
            elif "Extend" in type:
                raise Exception("Extend IO type is not supported by aubo.")
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_LOGIN_FAILED
    # 2023.07.08 check class by nyz add end

    def get_board_io_status(self, io_type, io_name):
        """
            获取IO状态

            :prams io_type: 类型
            :prams io_name: 名称

            :return
            成功返回: IO状态 double数值(数字IO，返回0或1,模拟IO返回浮点数）
            失败返回: None
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_board_io_status(self.rshd, io_type, io_name)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def set_board_io_status(self, io_type, io_name, io_value):
        """
            设置IO状态

            :prams io_type: 类型
            :prams io_name: 名称
            :prams io_value: 状态数值(数字IO，返回0或1,模拟IO返回浮点数）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """

        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_board_io_status(self.rshd, io_type, io_name, io_value)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_LOGIN_FAILED

    def set_tool_power_type(self, power_type=RobotToolPowerType.OUT_0V):
        """
            设置工具端电源类型

            :prams power_type:  电源类型
                                RobotToolPowerType.OUT_0V
                                RobotToolPowerType.OUT_12V
                                RobotToolPowerType.OUT_24V

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_tool_power_type(self.rshd, power_type)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_LOGIN_FAILED

    def get_tool_power_type(self):
        """
            获取工具端电源类型

            :prams power_type: 电源类型

            :return
            成功返回: 电源类型，包括如下：
                RobotToolPowerType.OUT_0V
                RobotToolPowerType.OUT_12V
                RobotToolPowerType.OUT_24V

            失败返回: None
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_tool_power_type(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def set_tool_io_type(self, io_addr=RobotToolIoAddr.TOOL_DIGITAL_IO_0,
                         io_type=RobotToolDigitalIoDir.IO_OUT):
        """
            设置工具端数字IO类型

            :prams io_addr: 工具端IO地址
            :prams io_type: 工具端IO类型

            :return
            成功返回: IO类型，包括如下：
                RobotToolDigitalIoDir.IO_IN
                RobotToolDigitalIoDir.IO_OUT

            失败返回: None
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_tool_io_type(self.rshd, io_addr, io_type)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_LOGIN_FAILED

    def get_tool_power_voltage(self):
        """
            获取工具端电压数值

            :return
            成功返回: 返回电压数值，单位（伏特）
            失败返回: None
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_tool_power_voltage(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def get_tool_io_status(self, io_name):
        """
            获取工具端IO状态

            :prams io_name: IO名称

            :return 返回工具端IO状态
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_tool_io_status(self.rshd, io_name)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def set_tool_io_status(self, io_name, io_status):
        """
            设置工具端IO状态

            :prams io_name: 工具端IO名称
            :prams io_status: 工具端IO状态，取值范围（0或1）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_tool_do_status(self.rshd, io_name, io_status)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_LOGIN_FAILED

    # ///////////////////////////////////////////////////////////
    # Motion function declarations
    # ///////////////////////////////////////////////////////////
    def set_joint_acc(self, maxacc):
        """
            设置关节运动加速度

            :prams maxacc: 关节运动最大加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_joint_maxacc(self.rshd, (maxacc, maxacc, maxacc, maxacc, maxacc, maxacc))
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :prams maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_joint_maxvelc(self.rshd, (maxvel, maxvel, maxvel, maxvel, maxvel, maxvel))
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :prams maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_end_max_line_acc(self.rshd, maxacc)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :prams maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.set_end_max_line_velc(self.rshd, maxvel)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def move_joint(self, joints, pos, ori, block=True, index=None):
        """
            机械臂轴动

            :params joints: 关节目标
            :params pos: 位置目标[x, y, z]
            :params ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :params block: 运动是否阻塞
            :params index: 关节序号

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_joint(self.rshd, tuple(joints), block)
            if result != RobotErrorType.RobotError_SUCC:
                self.raise_error(RobotErrorType.RobotError_Move, result, "move error")
            else:
                return RobotErrorType.RobotError_SUCC
            if block:
                while True:
                    time.sleep(0.1)
                    if self.get_robot_state() != RobotStatus.Running:
                        break
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def move_line(self, joints, pos, ori, block=True):
        """
            机械臂保持当前姿态直线运动

            :prams joints: 关节目标
            :prams pos: 位置目标[x, y, z]
            :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :prams block: 运动是否阻塞

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_line(self.rshd, tuple(joints))
            if result != RobotErrorType.RobotError_SUCC:
                self.raise_error(RobotErrorType.RobotError_Move, result, "move error")
            else:
                return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def move_rotate(self, user_coord, rotate_axis, rotate_angle):
        """
            保持当前位置变换姿态做旋转运动

            :prams user_coord:用户坐标系
                user_coord = {'coord_type': 2,  # BaseCoordinate-0, EndCoordinate-1, WorldCoordinate-2
                    'calibrate_method': 0,
                    'calibrate_points':
                        {"point1": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                         "point2": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                         "point3": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)},
                    'tool_desc':
                        {"pos": (0.0, 0.0, 0.0),
                         "ori": (1.0, 0.0, 0.0, 0.0)}
                }
            :prams rotate_axis: 转轴(x,y,z) 例如：(1,0,0)表示沿Y轴转动
            :prams rotate_angle: 旋转角度 单位（rad）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.move_rotate(self.rshd, user_coord, rotate_axis, rotate_angle)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def forward_kin(self, joints):
        """
            正解

            :prams joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        if self.rshd >= 0:
            return libpyauboi5.forward_kin(self.rshd, tuple(joints))
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def inverse_kin(self, joints, pos, ori):
        """
            逆解

            :prams joints: 关节目标
            :prams pos: 位置目标[x, y, z]
            :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        if self.rshd >= 0:
            return libpyauboi5.inverse_kin(self.rshd, tuple(joints), tuple(pos), tuple(ori))
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def move_stop(self):
        """
            停止机械臂运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.move_stop(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    # 2023.04.11 nyz add
    def move_faststop(self):
        """
            快速停止机械臂运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.move_stop(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    # 2023.04.11 nyz add end

    def move_pause(self):
        """
            暂停机械臂运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.move_pause(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def move_continue(self):
        """
            暂停后回复机械臂运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.move_continue(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    # 2023.04.11 nyz add
    def stop_motion(self):
        """
             停止示教运动

             :return
             成功返回: RobotErrorType.RobotError_SUCC
             失败返回: 其他
         """
        self.move_pause()
        self.move_stop()
        if self.motion_process is not None:
            self.motion_process.terminate()
        self.move_state = False
        return True

    def teach_motion_start(self, move_type, joints, pos, ori, index=None):
        """
            设置示教运动开始

            :params move_type: 示教运动类型  "MoveL"  or "MoveJ"
            :params joints: 关节目标
            :params pos: 位置目标[x, y, z]
            :params ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :params index: 关节序号

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.motion_target = {'joint': joints, 'pos': pos, 'ori': ori}
        self.motion_process = multiprocessing.Process(target=self.teach_motion, args=(self.motion_queue,))
        self.motion_process.daemon = True
        self.motion_queue.empty()
        self.motion_process.start()
        self.move_state = True
        self.motion_queue.put(move_type)

    def teach_motion(self, queue):
        """
            示教运动执行进程方法

            :prams queue: 执行队列
        """
        while True:
            msg = queue.get()
            if self.motion_target is not None:
                if msg == "MoveL":
                    self.move_line(self.motion_target['joint'], self.motion_target['pos'], self.motion_target['ori'])
                elif msg == "MoveJ":
                    self.move_joint(self.motion_target['joint'], self.motion_target['pos'], self.motion_target['ori'])
                elif msg == "MoveRotate":
                    print(self.motion_target)
                    # self.move_joint(self.motion_robot_joints, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0])

    def motion_process_is_alive(self):
        return self.move_state

    # 2023.04.11 nyz add end

    # ///////////////////////////////////////////////////////////
    # State function declarations
    # ///////////////////////////////////////////////////////////
    def get_current_waypoint(self):
        """
            获取机械臂当前位姿信息

            :return 当前位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_current_waypoint(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def get_robot_state(self):
        """
            获取机械臂当前状态

            :return 机械臂当前状态
                    机械臂当前停止:RobotStatus.Stopped
                    机械臂当前运行:RobotStatus.Running
                    机械臂当前暂停:RobotStatus.Paused
                    机械臂当前暂停:RobotStatus.Error
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_robot_state(self.rshd)
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return None

    def get_max_value(self, direction, work_radius, vel):
        """
            计算机械臂XYZ平移最大值时的关节角度

            :param direction: 方向
            :param work_radius: 工作半径
            :param vel: 速度

            :return 最大值时关节角度
        """
        if direction in ("z+", "z-", "x+", "x-", "y+", "y-"):
            # 获取当前位置
            current_wp = self.get_current_waypoint()
            rotation_matrix = OrientationMethod.quaternion_matrix(current_wp['ori'])
            rotation_matrix[0][3] = current_wp["pos"][0]
            rotation_matrix[1][3] = current_wp["pos"][1]
            rotation_matrix[2][3] = current_wp["pos"][2]

            if not self.coordinate:
                x = current_wp['pos'][0]
                y = current_wp['pos'][1]
                z = current_wp['pos'][2]
                offset_x = 0.0
                offset_y = 0.0
                offset_z = 0.0
                changeflg = -1  # 计算方向转换flg 起始是-1
                changeV = 0.1  # 步进值 起始是0.1米
                changeCnt = 0  # 计算方向转换累计次数 每次转换步进值除以10  最大3次转换 1分米/1厘米/1毫米
                addflg = 1
                # 分类
                if direction == "x+":
                    addflg = 1
                    x = 0.05 + round(math.sqrt(pow(work_radius, 2) - pow(y, 2) - pow(z, 2)), 5)
                    offset_x = -0.005
                elif direction == "x-":
                    addflg = -1
                    x = -1 * (0.05 + round(math.sqrt(pow(work_radius, 2) - pow(y, 2) - pow(z, 2)), 5))
                    offset_x = 0.005
                elif direction == "y+":
                    addflg = 1
                    y = 0.05 + round(math.sqrt(pow(work_radius, 2) - pow(x, 2) - pow(z, 2)), 5)
                    offset_y = -0.005
                elif direction == "y-":
                    addflg = -1
                    y = -1 * (0.05 + round(math.sqrt(pow(work_radius, 2) - pow(x, 2) - pow(z, 2)), 5))
                    offset_y = 0.005
                elif direction == "z+":
                    addflg = 1
                    z = 0.05 + round(math.sqrt(pow(work_radius, 2) - pow(x, 2) - pow(y, 2)), 5)
                    offset_z = -0.005
                elif direction == "z-":
                    addflg = -1
                    z = -1 * (0.05 + round(math.sqrt(pow(work_radius, 2) - pow(x, 2) - pow(y, 2)), 5))
                    offset_z = 0.005
                # 迭代次数必须是奇数 精度要1mm 迭代3次/ 0.01mm 迭代5次
                while changeCnt < 3:
                    if direction == "x+" or direction == "x-":
                        x += changeflg * addflg * changeV
                    elif direction == "y+" or direction == "y-":
                        y += changeflg * addflg * changeV
                    elif direction == "z+" or direction == "z-":
                        z += changeflg * addflg * changeV
                    ik = self.inverse_kin(current_wp['joint'], (x, y, z), current_wp['ori'])
                    if (changeflg < 0 and ik is not None) or (changeflg > 0 and ik is None):
                        changeCnt += 1
                        changeflg *= -1
                        changeV *= 0.1
                ik_result = self.inverse_kin(current_wp['joint'],
                                             [x + offset_x, y + offset_y, z + offset_z],
                                             current_wp['ori'])
                return {'joint': ik_result["joint"],
                        'pos': [x + offset_x, y + offset_y, z + offset_z],
                        'ori': current_wp['ori']}
            else:
                # TODO 需要优化设置坐标系后的最大值取值功能
                rate_offset = 1.0
                if vel > 30:
                    rate_offset = 0.3
                elif 10 <= vel <= 30:
                    rate_offset = vel / 100
                elif 1 < vel < 10:
                    rate_offset = 0.05
                else:
                    rate_offset = 0.02

                if self.coordinate['coord_type'] == RobotCoordType.Base_Coordinate:
                    coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
                    coordinate_matrix[0][3] = self.coordinate["pos"][0]
                    coordinate_matrix[1][3] = self.coordinate["pos"][1]
                    coordinate_matrix[2][3] = self.coordinate["pos"][2]
                    rotation_matrix = numpy.dot(coordinate_matrix, rotation_matrix)
                    if direction == "x+":
                        rotation_matrix[0][3] = rotation_matrix[0][3] + rate_offset
                    elif direction == "x-":
                        rotation_matrix[0][3] = rotation_matrix[0][3] - rate_offset
                    elif direction == "y+":
                        rotation_matrix[1][3] = rotation_matrix[1][3] + rate_offset
                    elif direction == "y-":
                        rotation_matrix[1][3] = rotation_matrix[1][3] - rate_offset
                    elif direction == "z+":
                        rotation_matrix[2][3] = rotation_matrix[2][3] + rate_offset
                    elif direction == "z-":
                        rotation_matrix[2][3] = rotation_matrix[2][3] - rate_offset
                else:
                    coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
                    coordinate_matrix[0][3] = self.coordinate["pos"][0]
                    coordinate_matrix[1][3] = self.coordinate["pos"][1]
                    coordinate_matrix[2][3] = self.coordinate["pos"][2]
                    rotation_matrix = numpy.dot(rotation_matrix, coordinate_matrix)
                    offset_matrix = OrientationMethod.quaternion_matrix([1.0, 0.0, 0.0, 0.0])
                    if direction == "x+":
                        offset_matrix[0][3] = offset_matrix[0][3] + rate_offset
                    elif direction == "x-":
                        offset_matrix[0][3] = offset_matrix[0][3] - rate_offset
                    elif direction == "y+":
                        offset_matrix[1][3] = offset_matrix[1][3] + rate_offset
                    elif direction == "y-":
                        offset_matrix[1][3] = offset_matrix[1][3] - rate_offset
                    elif direction == "z+":
                        offset_matrix[2][3] = offset_matrix[2][3] + rate_offset
                    elif direction == "z-":
                        offset_matrix[2][3] = offset_matrix[2][3] - rate_offset
                    rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            ik_result = self.inverse_kin(current_wp['joint'], pos, quaternion)
            if ik_result is not None:
                return {'joint': ik_result["joint"], 'pos': pos, 'ori': quaternion}
            else:
                return {'joint': current_wp["joint"],
                        'pos': [current_wp['pos'][0], current_wp['pos'][1], current_wp['pos'][2]],
                        'ori': current_wp['ori']}
        else:
            # Get value
            rotation = numpy.identity(4)
            if direction == "rx+":
                rotation = OrientationMethod.euler_matrix(179.5, 0.0, 0.0)
            elif direction == "rx-":
                rotation = OrientationMethod.euler_matrix(-179.5, 0.0, 0.0)
            elif direction == "ry+":
                rotation = OrientationMethod.euler_matrix(0.0, 179.5, 0.0)
            elif direction == "ry-":
                rotation = OrientationMethod.euler_matrix(0.0, -179.5, 0.0)
            elif direction == "rz+":
                rotation = OrientationMethod.euler_matrix(0.0, 0.0, 179.5)
            elif direction == "rz-":
                rotation = OrientationMethod.euler_matrix(0.0, 0.0, -179.5)

            current_wp = self.get_current_waypoint()
            current_matrix = OrientationMethod.quaternion_matrix(current_wp['ori'])
            current_matrix[0][3] = current_wp["pos"][0]
            current_matrix[1][3] = current_wp["pos"][1]
            current_matrix[2][3] = current_wp["pos"][2]

            if not self.coordinate or self.coordinate['coord_type'] == RobotCoordType.Base_Coordinate:
                if self.coordinate:
                    coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
                    coordinate_matrix[0][3] = self.coordinate["pos"][0]
                    coordinate_matrix[1][3] = self.coordinate["pos"][1]
                    coordinate_matrix[2][3] = self.coordinate["pos"][2]
                    current_matrix = numpy.dot(coordinate_matrix, current_matrix)
                target_matrix = numpy.dot(rotation, current_matrix)
            else:
                coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
                coordinate_matrix[0][3] = self.coordinate["pos"][0]
                coordinate_matrix[1][3] = self.coordinate["pos"][1]
                coordinate_matrix[2][3] = self.coordinate["pos"][2]
                target_matrix = numpy.dot(current_matrix, coordinate_matrix)
                target_matrix = numpy.dot(target_matrix, rotation)
            print(target_matrix)
            pos = [target_matrix[0][3], target_matrix[1][3], target_matrix[2][3]]
            matrix = [target_matrix[0][:3], target_matrix[1][:3], target_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            print(current_wp['joint'], pos, quaternion)
            ik_result = self.inverse_kin(current_wp['joint'], pos, quaternion)
            print(ik_result)
            if ik_result is not None:
                return {'joint': ik_result["joint"], 'pos': pos, 'ori': quaternion}
            else:
                return {'joint': current_wp["joint"],
                        'pos': [current_wp['pos'][0], current_wp['pos'][1], current_wp['pos'][2]],
                        'ori': current_wp['ori']}

    def get_stepping_value(self, steps):
        """
            计算机械臂步进值

            :param steps: 步进距离

            :return 步进后的目标位置
        """
        # 获取当前位置
        current_waypoint = self.get_current_waypoint()
        if not self.coordinate or self.coordinate['coord_type'] == RobotCoordType.Base_Coordinate:
            rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
            rotation_matrix[0][3] = current_waypoint["pos"][0]
            rotation_matrix[1][3] = current_waypoint["pos"][1]
            rotation_matrix[2][3] = current_waypoint["pos"][2]
            if self.coordinate:
                # 坐标系偏移
                coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
                coordinate_matrix[0][3] = self.coordinate["pos"][0]
                coordinate_matrix[1][3] = self.coordinate["pos"][1]
                coordinate_matrix[2][3] = self.coordinate["pos"][2]
                rotation_matrix = numpy.dot(coordinate_matrix, rotation_matrix)
            # 步进偏移
            rotation_matrix[0][3] = rotation_matrix[0][3] + steps["pos"][0]
            rotation_matrix[1][3] = rotation_matrix[1][3] + steps["pos"][1]
            rotation_matrix[2][3] = rotation_matrix[2][3] + steps["pos"][2]
            step_matrix = OrientationMethod.quaternion_matrix(steps['ori'])
            rotation_matrix = numpy.dot(rotation_matrix, step_matrix)
            # 转换
            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        else:
            rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
            rotation_matrix[0][3] = current_waypoint["pos"][0]
            rotation_matrix[1][3] = current_waypoint["pos"][1]
            rotation_matrix[2][3] = current_waypoint["pos"][2]
            # 坐标系偏移
            coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
            coordinate_matrix[0][3] = self.coordinate["pos"][0]
            coordinate_matrix[1][3] = self.coordinate["pos"][1]
            coordinate_matrix[2][3] = self.coordinate["pos"][2]
            rotation_matrix = numpy.dot(rotation_matrix, coordinate_matrix)
            # 步进偏移
            offset_matrix = OrientationMethod.quaternion_matrix(steps["ori"])
            offset_matrix[0][3] = offset_matrix[0][3] + steps["pos"][0]
            offset_matrix[1][3] = offset_matrix[1][3] + steps["pos"][1]
            offset_matrix[2][3] = offset_matrix[2][3] + steps["pos"][2]
            rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
            # 转换
            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        ik_result = self.inverse_kin(current_waypoint['joint'], pos, quaternion)
        if ik_result is not None:
            return {'joint': ik_result["joint"], 'pos': pos, 'ori': quaternion}
        else:
            return {'joint': current_waypoint["joint"],
                    'pos': [current_waypoint['pos'][0], current_waypoint['pos'][1], current_waypoint['pos'][2]],
                    'ori': current_waypoint['ori']}

    # ///////////////////////////////////////////////////////////
    # Coordinate function declarations
    # ///////////////////////////////////////////////////////////
    def set_coordinate(self, coordinate):
        """
            设置坐标系
            coordinate = {'name': 'Coordinate name',
                          'coord_type': 'base' or 'tool' or 'user',
                          'pos': [0.0, 0.0, 0.0], # X, Y, Z
                          'ori': [1.0, 0.0, 0.0, 0.0], # Quaternion (W, X, Y, Z)}

            :return
        """
        self.coordinate = coordinate

    def get_coordinate(self):
        """
            获取当前坐标系
            coordinate = {'name': 'Coordinate name',
                          'coord_type': 'base' or 'tool' or 'user',
                          'pos': [0.0, 0.0, 0.0], # X, Y, Z
                          'ori': [1.0, 0.0, 0.0, 0.0], # Quaternion (W, X, Y, Z)}

            :return 当前坐标系
        """
        return self.coordinate

# # 2023.06.13 nyz add
#     def toRxRyZero(self):
#         now_position = libpyauboi5.get_current_waypoint(self.rshd)
#         joints = now_position['joint']
#         pos = now_position['pos']
#         ori = now_position['ori']
#         rotation_matrix = OrientationMethod.quaternion_matrix([ori[1], ori[2], ori[3], ori[0]])
#         euler = OrientationMethod.euler_from_matrix(rotation_matrix)
#         if euler[0] < 45.0 and euler[0] > -45.0:
#             euler[0] = 0.0
#         elif euler[0] > 135.0 and euler[0] <= 180.0:
#             euler[0] = 180.0
#         elif euler[0] < -135.0 and euler[0] >= -180.0:
#             euler[0] = -180.0
#         else:
#             raise Exception("The current angle deviation is too large.")
#         if euler[1] < 45.0 and euler[1] > -45.0:
#             euler[1] = 0.0
#         elif euler[1] > 135.0 and euler[1] <= 180.0:
#             euler[1] = 180.0
#         elif euler[1] < -135.0 and euler[1] >= -180.0:
#             euler[1] = -180.0
#         else:
#             raise Exception("The current angle deviation is too large.")
#         rotation_matrix = OrientationMethod.euler_matrix(euler[0], euler[1], euler[2])
#         qt = OrientationMethod.quaternion_from_matrix(rotation_matrix)
#         ori = [qt[3], qt[0], qt[1], qt[2]]
#         ik_result = libpyauboi5.inverse_kin(self.rshd, joints, pos, ori)
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxvelc(self.rshd, (0.1, 0.1, 0.1, 0.1, 0.1, 0.1))
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxacc(self.rshd, (0.5, 0.5, 0.5, 0.5, 0.5, 0.5))
#         libpyauboi5.move_joint(self.rshd, tuple(ik_result['joint']), True)
#         return True
#
#     def adjustPoseLevel(self, source_rx, source_ry, target_rx, target_ry, jvel, jacc):
#         dx = target_rx - source_rx
#         dy = target_ry - source_ry
#         position = libpyauboi5.get_current_waypoint(self.rshd)
#         # 返回的路点信息格式
#         value = {'joint': None, 'pose': None, 'location': None}
#         joints = position['joint']
#         pos = position['pos']
#         ori = position['ori']
#         # 6关节 弧度转角度
#         value["joint"] = [math.degrees(joint) for joint in joints]
#         # 4原数转欧拉角 (以矩阵为中介)
#         rotation_matrix = OrientationMethod.quaternion_matrix(ori)
#         euler = OrientationMethod.euler_from_matrix(rotation_matrix)
#         logger.info("now euler ={0}".format(euler))
#         euler[0] = euler[0] - dx      # 电子水平仪安装方向和傲博的末端x坐标方向相反
#         euler[1] = euler[1] + dy
#         if euler[0] > 180.0:
#             euler[0] = euler[0] - 360.0
#         elif euler[0] < -180.0:
#             euler[0] = euler[0] + 360.0
#         logger.info("to euler ={0}".format(euler))
#         rotation_matrix = OrientationMethod.euler_matrix(euler[0], euler[1], euler[2])
#         qt = OrientationMethod.quaternion_from_matrix(rotation_matrix)
#         ori = [qt[3], qt[0], qt[1], qt[2]]
#         ik_result = libpyauboi5.inverse_kin(self.rshd, joints, pos, ori)
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxvelc(self.rshd, (0.1, 0.1, 0.1, 0.1, 0.1, 0.1))
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxacc(self.rshd, (0.5, 0.5, 0.5, 0.5, 0.5, 0.5))
#         libpyauboi5.move_joint(self.rshd, tuple(ik_result['joint']), True)
#         return True
# # 2023.06.13 nyz add end


# 2023.04.11 nyz add
class RotateProcess:
    def __init__(self, ip, port):
        self.rotateQueue = Queue()
        self.stopQueue = Queue()
        self.ip = ip
        self.port = port
        self.rotateProcess = None
        self.stopProcess = None
        self.move_state = False

    def ProcessStart(self):
        self.rotateProcess = multiprocessing.Process(target=self.teachRotate, args=(self.rotateQueue,))
        self.rotateProcess.daemon = True
        self.rotateProcess.start()
        self.stopProcess = multiprocessing.Process(target=self.stopRotate, args=(self.stopQueue,))
        self.stopProcess.daemon = True
        self.stopProcess.start()

    def stopRotate(self, stopQueue):
        # 初始化机械臂控制库
        libpyauboi5.initialize()
        # 创建机械臂控制上下文句柄
        rshd = libpyauboi5.create_context()
        # 链接机械臂服务器
        if libpyauboi5.login(rshd, self.ip, self.port) != 0:
            logger.error("stopRotate process connect error. ")
            return False
        while True:
            msg = stopQueue.get()
            if msg == "stop":
                libpyauboi5.move_pause(rshd)
                libpyauboi5.move_stop(rshd)

    def teachRotate(self, rotateQueue):
        # 初始化机械臂控制库
        libpyauboi5.initialize()
        # 创建机械臂控制上下文句柄
        rshd = libpyauboi5.create_context()
        # 链接机械臂服务器
        if libpyauboi5.login(rshd, self.ip, self.port) != 0:
            logger.error("stopRotate process connect error. ")
            return False

        user_coord = {
            'coord_type': 1,  # BaseCoordinate-0, EndCoordinate-1, WorldCoordinate-2
            'calibrate_method': 0,
            'calibrate_points': {
                "point1": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                "point2": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                "point3": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            },
            'tool_desc': {
                "pos": (0.0, 0.0, 0.0),
                "ori": (1.0, 0.0, 0.0, 0.0)
            }
        }
        libpyauboi5.set_end_max_angle_velc(rshd, 0.01)
        libpyauboi5.set_end_max_angle_acc(rshd, 0.1)

        while True:
            msg = rotateQueue.get()
            try:
                cmd = msg.split("_")
                if cmd[0] in ("rx", "ry", "rz"):
                    direction = (1, 0, 0) if cmd[0] == "rx" else ((0, 1, 0) if cmd[0] == "ry" else (0, 0, 1))
                    angle = float(cmd[1])
                    while True:
                        ret = libpyauboi5.move_rotate(rshd, user_coord, direction, angle)
                        if ret == 21010:
                            if angle > 0.1:
                                angle -= 0.1
                            elif angle < -0.1:
                                angle += 0.1
                            else:
                                break
                        else:
                            break
                elif cmd[0] == "velc":
                    v = 0.1 if (float(cmd[1]) * 0.1) > 0.1 else (float(cmd[1]) * 0.1)
                    libpyauboi5.set_end_max_angle_velc(rshd, v)
                    libpyauboi5.set_end_max_angle_acc(rshd, 0.1)
            except:
                pass

    def is_move(self):
        """
            是否运动中

            :return 运动状态
        """
        return self.move_state

    def set_rotate(self, direction, angle):
        """
            转动姿态

            :prams direction: 转动方向
            :prams angle: 转动角度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.move_state = True
        self.rotateQueue.put(direction + "_" + str(angle))

    def set_vel(self, velc):
        """
            设置示教速度

            :prams vel: 示教速度
        """
        self.rotateQueue.put("velc_" + str(velc))

    def stop(self):
        """
            结束示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.move_state = False
        self.stopQueue.put("stop")

    def get_max_angle(self, direction):
        """
            计算 机械臂当前最大变化角度

            :param direction: 方向
            :return 最大变化角度
        """
        angle = 0.0
        if direction == "rx+" or direction == "rx-":
            angle = 0.3
        elif direction == "ry+" or direction == "ry-":
            angle = 0.5
        elif direction == "rz+" or direction == "rz-":
            angle = 0.8
        if direction == "rx+" or direction == "ry+" or direction == "rz+":
            return angle
        elif direction == "rx-" or direction == "ry-" or direction == "rz-":
            return -angle
        else:
            return 0

# 2023.04.11 nyz add end
