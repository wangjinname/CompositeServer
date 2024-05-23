# -*- coding: utf-8 -*-
# Thirdparty
import os
import sys
import threading
import queue
from subprocess import PIPE, Popen

# Location
import time

from ..defines import *
from .hitbot_client import *

# Utils
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('hitbot')


# 2023.11.14 nyz add
class RobotInfo:
    zarm2442 = dict()
    zarm2442["axis_number"] = '4'
    zarm2442["axis_type"] = "['prismatic', 'revolute', 'revolute', 'revolute']"
    zarm2442["lower"] = '[-0.240, -90.0, -164.0, -180.0]'
    zarm2442["upper"] = '[0.0005, 90.0, 164.0, 180.0]'
    zarm2442["work_radius"] = '0.24'
    zarm2442["dh_table"] = {'link1': {'alpha': 0.0, 'a': 0.0, 'd': 0.0, 'theta': 0.0},
                            'link2': {'alpha': 0.0, 'a': 0.0, 'd': 0.0, 'theta': 0.0},
                            'link3': {'alpha': 0.0, 'a': 220.0, 'd': 0.0, 'theta': 0.0},
                            'link4': {'alpha': 0.0, 'a': 200.0, 'd': 0.0, 'theta': 0.0},
                            'joint1': {'lower': -240, 'upper': 0.0005, 'flip': 0, 'offset': 0.0, 'type': 'PRISMATIC'},
                            'joint2': {'lower': -90.0, 'upper': 90.0, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'},
                            'joint3': {'lower': -164.0, 'upper': 164.0, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'},
                            'joint4': {'lower': -180.0, 'upper': 180.0, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'}}


# /********************************************************************************************************************/
# /*********************************************      Hitbot Controller      ******************************************/
# /********************************************************************************************************************/
class Hitbot:
    def __init__(self, config):
        # Config
        self.config = config
        # State related
        self.last_error = RobotError()
        self.last_event = RobotEvent()
        self.connected = False
        self.is_estop = False
        # Callback handle
        self.callback = None
        # Coordinate related
        self.coordinate = {}
        self.rotate = self
        self.move_state = False

        # Event Thread
        self.event_thread = None
        self.event_flag = False

        # Server
        self.server_queue = queue.Queue()
        self.enqueue_thread = None
        self.dequeue_thread = None

        # Client handle
        self.client = Client()

    @staticmethod
    def server_queue_output(out, server_queue):
        for line in iter(out.readline, b''):
            server_queue.put(line)
        out.close()

    @staticmethod
    def server_queue_print(server_queue):
        try:
            line = server_queue.get(timeout=.1)
        except queue.Empty:
            pass
        else:
            print(line)

    @staticmethod
    def raise_error(error_type, error_code, error_msg):
        """
            抛出异常事件
        """
        raise RobotError(error_type, error_code, error_msg)

    @staticmethod
    def get_event_type_no_error():
        return RobotEventType.NoError

    # 2023.11.14 nyz add
    @staticmethod
    def get_robot_info(model):
        return RobotInfo.__dict__[model]

    def initialize(self):
        """
            初始化机械臂控制库

            :return:
                成功返回: RobotErrorType.RobotError_SUCC
                失败返回: 其他
        """
        # for i in range(5):
        #     os.system("sudo kill $(ps aux | grep -m 1 'python3.6 start_server.py' | awk '{ print $2 }')")
        # time.sleep(2)
        # # os.system("cd %s; python3.6 %s;"
        # #           % (os.path.join(os.path.abspath(os.path.dirname(__file__)), 'hitbot_server'), 'start_server.py'))
        # p = Popen("sudo python3.6 start_server.py", shell=True, stdout=PIPE, bufsize=1,
        #           cwd=os.path.join(os.path.abspath(os.path.dirname(__file__)), 'hitbot_server'))
        # self.enqueue_thread = threading.Thread(target=self.server_queue_output, args=(p.stdout, self.server_queue))
        # self.enqueue_thread.daemon = True
        # self.enqueue_thread.start()
        # self.dequeue_thread = threading.Thread(target=self.server_queue_print, args=(self.server_queue, ))
        # self.dequeue_thread.daemon = True
        # self.dequeue_thread.start()
        # time.sleep(1)
        self.client.initialize()
        time.sleep(0.5)
        try:
            index = self.client.send_task("initialize", {'config': self.config})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_task("uninitialize", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
            time.sleep(0.5)
            if self.client.alive:
                self.client.shutdown()
            return RobotErrorType.RobotError_SUCC
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def connect(self):
        """
            链接机械臂

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_task("connect", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
            self.connected = True
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def disconnect(self):
        """
            断开机械臂链接

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_task("disconnect", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
            self.connected = False
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_task("robot_startup", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_task("robot_shutdown", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def reset_event(self):
        """
            重置机械臂异常
        """
        try:
            index = self.client.send_task("reset_event", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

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
        if self.event_thread is not None:
            self.event_flag = False
            self.event_thread.join()
        self.event_thread = threading.Thread(target=self.robot_event_callback, args=(None,))
        self.event_thread.start()

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        self.event_flag = True
        while self.event_flag:
            try:
                index = self.client.send_query("robot_event_callback", {})
                while True:
                    res = self.client.get_res(index)
                    if res is not None:
                        if res.is_err:
                            err = self.client.get_error(index)
                            if err is not None:
                                self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                        callback_event = res.data["result1"]
                        if callback_event is not None:
                            if callable(self.callback):
                                self.callback(callback_event)
                    else:
                        time.sleep(0.01)
            finally:
                time.sleep(0.5)
        self.event_flag = False

    def robot_register_callback(self, callback):
        """
            注册事件回调
        """
        self.callback = callback

    # ///////////////////////////////////////////////////////////
    # IO function declarations
    # ///////////////////////////////////////////////////////////
    def set_io_status(self, io_name, io_value):
        try:
            index = self.client.send_query("set_io_status", {"io_name": io_name, "io_value": io_value})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    # ///////////////////////////////////////////////////////////
    # Motion function declarations
    # ///////////////////////////////////////////////////////////
    def set_joint_acc(self, maxacc):
        """
            设置关节运动加速度

            :params maxacc: 关节运动最大加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_query("set_joint_acc", {"maxacc": maxacc})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :params maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_query("set_joint_vel", {"maxvel": maxvel})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :params maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_query("set_line_acc", {"maxacc": maxacc})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :params maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_query("set_line_vel", {"maxvel": maxvel})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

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
        try:
            index = self.client.send_task("move_joint", {"joints": joints, "pos": pos, "ori": ori, "block": block})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def move_line(self, joints, pos, ori, block=True):
        """
            机械臂保持当前姿态直线运动

            :params joints: 关节目标
            :params pos: 位置目标[x, y, z]
            :params ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :params block: 运动是否阻塞

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_task("move_line", {"joints": joints, "pos": pos, "ori": ori, "block": block})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def forward_kin(self, joints):
        """
            正解

            :params joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        try:
            index = self.client.send_query("forward_kin", {"joints": joints})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    return res.data["result1"]
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def inverse_kin(self, joints, pos, ori):
        """
            逆解

            :params joints: 关节目标
            :params pos: 位置目标[x, y, z]
            :params ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        try:
            index = self.client.send_query("inverse_kin", {"joints": joints, "pos": pos, "ori": ori})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    return res.data["result1"]
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def move_stop(self):
        """
            停止机械臂运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            index = self.client.send_query("move_stop", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    break
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    # 2023.04.11 nyz add
    def stop_motion(self):
        """
             停止示教运动

             :return
             成功返回: RobotErrorType.RobotError_SUCC
             失败返回: 其他
         """
        self.move_stop()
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
        if move_type == "MoveL":
            self.move_state = True
            self.move_line(joints, pos, ori, block=False)
        elif move_type == "MoveJ":
            self.move_state = True
            self.move_joint(joints, pos, ori, block=False, index=index)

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
        try:
            index = self.client.send_query("get_current_waypoint", {})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    return res.data["result1"]
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def get_max_value(self, direction, work_radius, vel):
        """
            计算机械臂XYZ平移最大值时的关节角度

            :param direction: 方向
            :param work_radius: 工作半径
            :param vel: 速度

            :return 最大值时关节角度
        """
        try:
            index = self.client.send_query("get_max_value",
                                           {"direction": direction, "work_radius": work_radius, "vel": vel})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    return res.data["result1"]
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    def is_move(self):
        """
            是否运动中

            :return 运动状态
        """
        return self.move_state

    def get_stepping_value(self, steps):
        """
            计算机械臂步进值

            :param steps: 步进距离

            :return 步进后的目标位置
        """
        try:
            index = self.client.send_query("get_stepping_value", {"steps": steps})
            while True:
                res = self.client.get_res(index)
                if res is not None:
                    if res.is_err:
                        err = self.client.get_error(index)
                        if err is not None:
                            self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
                    return res.data["result1"]
                else:
                    time.sleep(0.01)
        except Exception as error:
            self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))

    # ///////////////////////////////////////////////////////////
    # Coordinate function declarations
    # ///////////////////////////////////////////////////////////
    # def set_coordinate(self, coordinate):
    #     """
    #         设置坐标系
    #         coordinate = {'name': 'Coordinate name',
    #                       'coord_type': 'base' or 'tool' or 'user',
    #                       'pos': [0.0, 0.0, 0.0], # X, Y, Z
    #                       'ori': [1.0, 0.0, 0.0, 0.0], # Quaternion (W, X, Y, Z)}
    #
    #         :return
    #     """
    #     try:
    #         index = self.client.send_query("set_coordinate", {"coordinate": coordinate})
    #         while True:
    #             res = self.client.get_res(index)
    #             if res is not None:
    #                 if res.is_err:
    #                     err = self.client.get_error(index)
    #                     if err is not None:
    #                         self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
    #                 return res.data["result1"]
    #             else:
    #                 time.sleep(0.01)
    #     except Exception as error:
    #         self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))
    #
    # def get_coordinate(self):
    #     """
    #         获取当前坐标系
    #         coordinate = {'name': 'Coordinate name',
    #                       'coord_type': 'base' or 'tool' or 'user',
    #                       'pos': [0.0, 0.0, 0.0], # X, Y, Z
    #                       'ori': [1.0, 0.0, 0.0, 0.0], # Quaternion (W, X, Y, Z)}
    #
    #         :return 当前坐标系
    #     """
    #     try:
    #         index = self.client.send_query("get_coordinate", {})
    #         while True:
    #             res = self.client.get_res(index)
    #             if res is not None:
    #                 if res.is_err:
    #                     err = self.client.get_error(index)
    #                     if err is not None:
    #                         self.raise_error(RobotErrorType.RobotError_ControlError, 0, err.error["message"])
    #                 return res.data["result1"]
    #             else:
    #                 time.sleep(0.01)
    #     except Exception as error:
    #         self.raise_error(RobotErrorType.RobotError_Base, 0, repr(error))
