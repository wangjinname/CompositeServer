# -*- coding: utf-8 -*-
# Thirdparty
import math
from enum import Enum

import numpy
import requests.exceptions
from threading import Thread
from multiprocessing import Queue

# Location
from .RAPIDClient import *
from .RWSClient import *
from ..defines import *

# Utils
from Utils.unit import OrientationMethod
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('abb')


# 2023.11.14 nyz add
class RobotInfo:
    gofa5 = dict()
    gofa5["axis_number"] = '6'
    gofa5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gofa5["lower"] = '[-179.9, -179.9, -254.9, -179.9, -179.9, -269.9]'
    gofa5["upper"] = '[179.9, 179.9, 84.9, 179.9, 179.9, 269.9]'
    gofa5["work_radius"] = '1.05'
    gofa10 = dict()
    gofa10["axis_number"] = '6'
    gofa10["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gofa10["lower"] = '[-179.9, -179.9, -254.9, -179.9, -179.9, -269.9]'
    gofa10["upper"] = '[179.9, 179.9, 84.9, 179.9, 179.9, 269.9]'
    gofa10["work_radius"] = '1.62'
    gofa12 = dict()
    gofa12["axis_number"] = '6'
    gofa12["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gofa12["lower"] = '[-179.9, -179.9, -254.9, -179.9, -179.9, -269.9]'
    gofa12["upper"] = '[179.9, 179.9, 84.9, 179.9, 179.9, 269.9]'
    gofa12["work_radius"] = '1.37'

# /********************************************************************************************************************/
# /************************************************      ABBRobot      ************************************************/
# /********************************************************************************************************************/
class ConnectionMode(object):
    RAPID = "Rapid"
    RWS = "RWS"


class ABBRobot:
    def __init__(self, config):
        # Config
        self.config = config
        # Connection Mode
        self.connection_mode = ConnectionMode.RWS
        # Client handle
        self.rapid_client = RAPIDClient()
        self.rws_client = RWSClient()
        # Initialization Flag
        self.is_initialized = False
        # Connected Flag
        self.connected = False
        # Emergency stop flag
        self.is_estop = False
        # Callback handle
        self.callback = None
        # Event Enabled flag
        self.event_enabled = False
        # Last Error
        self.last_error = RobotError()
        # Handle for TCP rotate
        self.rotate = self

    def __del__(self):
        self.uninitialize()

    @property
    def client(self):
        if self.connection_mode == ConnectionMode.RWS:
            return self.rws_client
        else:
            return self.rapid_client

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def get_event_type_no_error():
        return RobotEventType.NoError

    def raise_error(self, error_type, error_code, error_msg):
        """
            Raise a robot error.

            :param error_type: Error type
            :param error_code: Error Code
            :param error_msg: Error message

            :return:
        """
        self.last_error = RobotError(error_type, error_code, error_msg)
        self.robot_event_callback(error_code, error_msg)
        raise self.last_error

    def initialize(self):
        """
            初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.is_initialized = True
        return RobotErrorType.RobotError_SUCC

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.disconnect()
        self.is_initialized = False
        return RobotErrorType.RobotError_SUCC


    # 2023.11.14 nyz add
    def get_robot_info(self, model):
        return RobotInfo.__dict__[model]

    def connect(self):
        """
            链接机械臂

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        robot_ip = '127.0.0.1'
        if "ip" in self.config.keys():
            robot_ip = self.config["ip"]
        robot_port = None
        robot_mode = ConnectionMode.RWS
        self.client.initialize(robot_ip)
        self.connected = True
        return RobotErrorType.RobotError_SUCC

    def disconnect(self):
        """
            断开机械臂链接

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.client.shutdown()
        self.connected = False
        return RobotErrorType.RobotError_SUCC

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            self.client.startup()
            self.last_error = RobotError()
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        # TODO Shutdown RAPID Running
        self.disconnect()
        return RobotErrorType.RobotError_SUCC

    def check_event(self):
        """
            检查机械臂是否发生异常事件
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise self.last_error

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
        self.event_enabled = True
        return RobotErrorType.RobotError_SUCC

    def robot_event_callback(self, sts, msg):
        """
            回调事件，调用注册的回调函数
        """
        # Outside Callback
        if callable(self.callback):
            callback_event = {
                'type': "error",
                'code': sts,
                'content': msg
            }
            self.callback(callback_event)

    def get_event_content(self, event):
        """
            解析，获取事件内容

            :return 事件内容
        """
        return {}

    def robot_register_callback(self, callback):
        """
            注册事件回调
        """
        self.callback = callback

    # ///////////////////////////////////////////////////////////
    # IO function declarations
    # ///////////////////////////////////////////////////////////
    def set_tool_power_type(self, power_type=0):
        """
            设置末端工具供电类型（该机械臂无效）

            :prams power_type: 末端工具供电类型

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

    def set_tool_io_type(self, io_addr, io_type):
        """
            设置末端工具IO类型（该机械臂无效）

            :prams io_addr: 末端工具IO
            :prams io_type: 末端工具IO类型

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

    def set_board_io_status(self, io_type, io_name, io_value):
        """
            设置面板IO状态（该机械臂无效）

            :prams io_type: 面板IO类型
            :prams io_name: 面板IO名称
            :prams io_value: 面板IO状态值

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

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
        # Acceleration is fixed in RAPID program
        return RobotErrorType.RobotError_SUCC

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :prams maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            self.client.SetSpeed(maxvel[0], maxvel[0] / 2)
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :prams maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        # Acceleration is fixed in RAPID program
        return RobotErrorType.RobotError_SUCC

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :prams maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            self.client.SetSpeed(maxvel, maxvel / 2)
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

    def set_velocity(self, velc):
        """
            Set global velocity.

            :param velc: Velocity of TCP

            :return:
        """
        try:
            self.client.SetSpeed(velc, velc / 2)
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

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
        try:
            self.client.MoveJ([math.degrees(joints[0]), math.degrees(joints[1]),
                               math.degrees(joints[2]), math.degrees(joints[3]),
                               math.degrees(joints[4]), math.degrees(joints[5])], is_blocking=block)
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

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
        try:
            self.client.MoveL([pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                               ori[0], ori[1], ori[2], ori[3]], is_blocking=block)
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

    def forward_kin(self, joints):
        """
            正解

            :prams joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        self.check_event()
        try:
            pose = self.client.ForwardKinematics(math.degrees(joints[0]), math.degrees(joints[1]),
                                                 math.degrees(joints[2]), math.degrees(joints[3]),
                                                 math.degrees(joints[4]), math.degrees(joints[5]))
            position = pose[:3]
            quatornion = pose[3:]
            return {'joint': joints, 'pos': [p / 1000 for p in position], 'ori': quatornion}
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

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
        self.check_event()
        try:
            previews = self.client.GetCurrentJoints()[:6]
            configuration = self.client.GetCurrentPose()[7:11]
            target_joints = self.client.InverseKinematics(pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                                                          ori[0], ori[1], ori[2], ori[3],
                                                          previews=previews, configuration=configuration)
            return {'joint': [math.radians(joint) for joint in target_joints], 'pos': pos, 'ori': ori}
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

    def set_vel(self, vel):
        """
            设置示教速度

            :prams vel: 示教速度
        """
        pass

    def set_rotate(self, direction, angle):
        """
            转动姿态

            :prams direction: 转动方向
            :prams angle: 转动角度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            current_wp = self.get_current_waypoint()

            offset_angle = None
            if direction == "rx":
                offset_angle = [angle, 0.0, 0.0]
            elif direction == "ry":
                offset_angle = [0.0, angle, 0.0]
            elif direction == "rz":
                offset_angle = [0.0, 0.0, angle]

            matrix_origin = OrientationMethod.quaternion_matrix(current_wp['ori'])
            matrix_offset = OrientationMethod.euler_matrix(offset_angle[0], offset_angle[1], offset_angle[2])
            matrix = numpy.dot(numpy.array(matrix_origin), numpy.array(matrix_offset))
            new_ori = OrientationMethod.quaternion_from_matrix(matrix)
            self.move_joint(tuple(current_wp['joint']), tuple(current_wp['pos']), tuple(new_ori), block=False)
        except RobotError as err:
            raise err
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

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
        elif move_type == "MoveRotate":
            self.move_state = True
            self.move_joint(joints, pos, ori, block=False, index=index)

    def stop(self):
        """
            结束示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.stop_motion()

    def stopMotion(self):
        """
            停止示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        try:
            self.client.StopMotion()
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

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
        try:
            joints = self.client.GetCurrentJoints()
            pose = self.client.GetCurrentPose()[:7]
            position = pose[:3]
            quatornion = pose[3:]
            target_pose = {'joint': [math.radians(joint) for joint in joints[:6]],
                           'pos': [p / 1000 for p in position], 'ori': quatornion}
            return target_pose
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

    def get_robot_state(self):
        """
            Get Robot state for movement.

            :return:
        """
        self.check_event()
        try:
            if self.client.GetMotionState():
                return RobotStatus.Running
            else:
                return RobotStatus.Stopped
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_socketDisconnected, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, RobotEventType.RobotEvent_None, repr(err))

    def get_max_value(self, direction, work_radius, vel):
        """
            计算机械臂XYZ平移最大值时的关节角度

            :param direction: 方向
            :param work_radius: 工作半径
            :param vel: 速度

            :return 最大值时关节角度
        """
        # 获取当前位置
        current_wp = self.get_current_waypoint()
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
                x = x + (changeflg * addflg * changeV)
            elif direction == "y+" or direction == "y-":
                y = y + (changeflg * addflg * changeV)
            elif direction == "z+" or direction == "z-":
                z = z + (changeflg * addflg * changeV)
            ik = self.inverse_kin(current_wp['joint'], (x, y, z), current_wp['ori'])
            if (changeflg < 0 and ik is not None) or (changeflg > 0 and ik is None):
                changeCnt = changeCnt + 1
                changeflg = changeflg * -1
                changeV = changeV * 0.1
        ik_result = self.inverse_kin(current_wp['joint'], (x + offset_x, y + offset_y, z + offset_z), current_wp['ori'])
        return {'joint': ik_result["joint"], 'pos': (x + offset_x, y + offset_y, z + offset_z), 'ori': current_wp['ori']}

    def is_move(self):
        """
            是否运动中

            :return 运动状态
        """
        return self.get_robot_state() == RobotStatus.Running

