# -*- coding: utf-8 -*-
# Thirdparty
import math
from enum import Enum

import numpy as np

# Location
from .epsonClient import *

# Utils
from Utils.logger import LoggerManager
from Utils.unit import OrientationMethod
logger = LoggerManager().getLogger('epson')

# 2023.11.14 nyz add
class RobotInfo:
    c4a6 = dict()
    c4a6["axis_number"] = '6'
    c4a6["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c4a6["lower"] = '[-169.9, -159.9, -50.9, -199.9, -134.9, -359.9]'
    c4a6["upper"] = '[169.9, 64.9, 224.9, 199.9, 134.9, 359.9]'
    c4a6["work_radius"] = '0.665'

class EpsonRobot(object):
    def __init__(self, config):
        # Config
        self.config = config
        # State related
        self.connected = False
        self.last_error = RobotError()
        self.last_event = RobotEvent()
        self.is_estop = False
        # Callback handle
        self.callback = None
        # Event Enabled flag
        self.event_enabled = False
        # Robot handle
        self.robot = None
        self.resvThreading = None
        # Motion related
        self.joint_speed = 1.0      # rad/s
        self.linear_speed = 100.0      # mm/s
        # Rotate related
        self.rotate = self
        self.move_state = False

    def __del__(self):
        self.uninitialize()

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def raise_error(error_type, error_code, error_msg):
        """
            抛出异常事件
        """
        raise RobotError(error_type, error_code, error_msg)

    @staticmethod
    def get_event_type_no_error():
        return RobotEventType.NoError

    def initialize(self):
        """
            初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        logger.info("initialize")
        if self.resvThreading is not None:
            self.resvThreading.join(0)
            self.resvThreading = None
        self.connected = False
        return RobotErrorType.RobotError_SUCC

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        logger.info("epson uninitialize")
        self.robot.shutdown()
        self.robot = None
        self.resvThreading.join(0)
        self.connected = False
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
        # 登录
        ip = '127.0.0.1'
        if "ip" in self.config.keys():
            ip = self.config["ip"]
        port = 8899
        if "port" in self.config.keys():
            port = self.config["port"]
        logger.info("connect ip:{0}  port:{1}".format(ip, port))
        self.robot = EpsonClient(ip, port, self.robot_event_callback)
        self.robot.initialize()
        self.connected = True
        return RobotErrorType.RobotError_SUCC

    def disconnect(self):
        """
            断开机械臂链接

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.uninitialize()
        return RobotErrorType.RobotError_SUCC

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.disconnect()
        return RobotErrorType.RobotError_SUCC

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
            self.robot.reset_error()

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
        return RobotErrorType.RobotError_SUCC

    def robot_event_callback(self, sts, msg):
        """
            回调事件，调用注册的回调函数
        """
        # 外部回调
        if callable(self.callback):
            callback_event = {
                'type': "error",
                'code': sts,
                'content': msg
            }
            if sts == 'error':
                self.last_error.error_type = RobotErrorType.RobotError_Error
                self.last_error.error_code = -1
                self.last_error.error_msg = msg
            self.callback(callback_event)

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

            :params power_type: 末端工具供电类型

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

    def set_tool_io_type(self, io_addr, io_type):
        """
            设置末端工具IO类型（该机械臂无效）

            :params io_addr: 末端工具IO
            :params io_type: 末端工具IO类型

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

    def set_board_io_status(self, io_type, io_name, io_value):
        """
            设置面板IO状态

            :params io_type: 面板IO类型
            :params io_name: 面板IO名称
            :params io_value: 面板IO状态值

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

            :params maxacc: 关节运动最大加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        acc = int(maxacc)
        if acc < 1:
            acc = 1
        elif acc > 100:
            acc = 100
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        self.robot.execute(CMD_MOVE_J_ACC, parameter=str(acc))
        return RobotErrorType.RobotError_SUCC

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :params maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        velc = int(maxvel * 100)
        if velc < 1:
            velc = 1
        elif velc > 100:
            velc = 100
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        self.robot.execute(CMD_MOVE_J_SPEED, parameter=str(velc))
        return RobotErrorType.RobotError_SUCC

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :params maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        acc = int(maxacc)
        if acc < 1:
            acc = 1
        elif acc > 100:
            acc = 100
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        self.robot.execute(CMD_MOVE_L_ACC, parameter=str(acc))
        return RobotErrorType.RobotError_SUCC

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :params maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        velc = int(maxvel * 100)
        if velc < 1:
            velc = 1
        elif velc > 100:
            velc = 100
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        self.robot.execute(CMD_MOVE_L_SPEED, parameter=str(velc))
        return RobotErrorType.RobotError_SUCC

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
        if pos[0] == 0 and pos[1] == 0 and pos[2] == 0:
            return self.move_joint_agl(joints, block)

        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        parameter = str(pos[0] * 1000) + PARA_SPLIT_TXT + str(pos[1] * 1000) + PARA_SPLIT_TXT + str(pos[2] * 1000) + PARA_SPLIT_TXT + \
                    str(math.degrees(ori[0])) + PARA_SPLIT_TXT + str(math.degrees(ori[1])) + PARA_SPLIT_TXT + str(math.degrees(ori[2]))
        self.robot.execute(CMD_MOVE_J, parameter=parameter, issync=block, time_out=60000)
        return RobotErrorType.RobotError_SUCC

    def move_joint_agl(self, joints, block=True):
        """
            机械臂轴动

            :params joints: 关节目标
            :params block: 运动是否阻塞

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        parameter = str(math.degrees(joints[0])) + PARA_SPLIT_TXT + str(math.degrees(joints[1])) + PARA_SPLIT_TXT + str(math.degrees(joints[2])) + PARA_SPLIT_TXT + \
                    str(math.degrees(joints[3])) + PARA_SPLIT_TXT + str(math.degrees(joints[4])) + PARA_SPLIT_TXT + str(math.degrees(joints[5]))
        self.robot.execute(CMD_MOVE_JA, parameter=parameter, issync=block, time_out=60000)
        return RobotErrorType.RobotError_SUCC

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
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        parameter = str(pos[0] * 1000) + PARA_SPLIT_TXT + str(pos[1] * 1000) + PARA_SPLIT_TXT + str(pos[2] * 1000) + PARA_SPLIT_TXT + \
                    str(math.degrees(ori[0])) + PARA_SPLIT_TXT + str(math.degrees(ori[1])) + PARA_SPLIT_TXT + str(math.degrees(ori[2]))
        self.robot.execute(CMD_MOVE_L, parameter=parameter, issync=block, time_out=60000)
        return RobotErrorType.RobotError_SUCC

    def forward_kin(self, joints):
        """
            正解

            :params joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        parameter = str(math.degrees(joints[0])) + PARA_SPLIT_TXT + str(math.degrees(joints[1])) + PARA_SPLIT_TXT + str(math.degrees(joints[2])) + PARA_SPLIT_TXT + \
                    str(math.degrees(joints[3])) + PARA_SPLIT_TXT + str(math.degrees(joints[4])) + PARA_SPLIT_TXT + str(math.degrees(joints[5]))
        data = self.robot.execute(CMD_FORWARD_KIN, parameter=parameter)
        pos_ori = data.split(PARA_SPLIT_TXT)
        kin = {'joint': joints, 'pos': [float(pos_ori[0]) / 1000.0, float(pos_ori[1]) / 1000.0, float(pos_ori[2]) / 1000.0],
               'ori': [math.radians(float(pos_ori[3])), math.radians(float(pos_ori[4])), math.radians(float(pos_ori[5]))]}
        logger.info("正解结果：{0}".format(json.dumps(kin, ensure_ascii=False)))
        return kin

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
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
        parameter = str(pos[0] * 1000) + PARA_SPLIT_TXT + str(pos[1] * 1000) + PARA_SPLIT_TXT + str(pos[2] * 1000) + PARA_SPLIT_TXT + \
                    str(math.degrees(ori[0])) + PARA_SPLIT_TXT + str(math.degrees(ori[1])) + PARA_SPLIT_TXT + str(math.degrees(ori[2]))
        data = self.robot.execute(CMD_INVERSE_KIN, parameter=parameter)
        joints = data.split(PARA_SPLIT_TXT)
        ik = {"joint": [math.radians(float(joints[0])), math.radians(float(joints[1])), math.radians(float(joints[2])), math.radians(float(joints[3])), math.radians(float(joints[4])), math.radians(float(joints[5]))],
              "pos": pos, "ori": ori}
        logger.info("逆解结果：{0}".format(json.dumps(ik, ensure_ascii=False)))
        return ik

    def set_vel(self, vel):
        """
            设置示教速度

            :params vel: 示教速度
        """
        self.set_line_vel(vel)
        self.set_joint_vel(vel)
        return RobotErrorType.RobotError_SUCC

    def set_rotate(self, direction, angle):
        """
            转动姿态

            :params direction: 转动方向
            :params angle: 转动角度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.move_state = True
        current_wp = self.get_current_waypoint()

        offset_angle = None
        if direction == "rx":
            offset_angle = [angle, 0.0, 0.0]
        elif direction == "ry":
            offset_angle = [0.0, angle, 0.0]
        elif direction == "rz":
            offset_angle = [0.0, 0.0, angle]

        matrix_origin = OrientationMethod.euler_matrix(current_wp['ori'][0], current_wp['ori'][1], current_wp['ori'][2])
        matrix_offset = OrientationMethod.euler_matrix(offset_angle[0], offset_angle[1], offset_angle[2])
        matrix = np.dot(np.array(matrix_origin), np.array(matrix_offset))
        new_euler = OrientationMethod.euler_from_matrix(matrix)

        logger.info("setRotate ori:{0}".format(current_wp['ori']))
        self.move_joint(tuple(current_wp['joint']), tuple(current_wp['pos']), tuple(new_euler), block=False)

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
            self.move_joint(joints, pos, ori, block=False)

    def stopMotion(self):
        """
            停止示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.robot.sendData(CMD_STOP_MOTION)
        self.move_state = False
        logger.info("stopMotion epson motion_abort")

    def stop(self):
        """
            结束示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.robot.sendData(CMD_STOP_MOTION)
        self.move_state = False
        logger.info("stopMotion epson stop")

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
        data = self.robot.execute(CMD_GET_CURRENT_WP)
        wp = data.replace(" ", "").split(PARA_SPLIT_TXT)
        pos = [float(wp[0]) / 1000, float(wp[1]) / 1000, float(wp[2]) / 1000]
        rpy = [math.radians(float(wp[3])), math.radians(float(wp[4])), math.radians(float(wp[5]))]
        joint = [math.radians(float(wp[6])), math.radians(float(wp[7])), math.radians(float(wp[8])), math.radians(float(wp[9])), math.radians(float(wp[10])), math.radians(float(wp[11]))]
        return {'joint': joint, 'pos': pos, 'ori': rpy}

    def get_robot_state(self):
        """
            获取机械臂当前状态

            :return 机械臂当前状态
                    机械臂当前停止:RobotStatus.Stopped
                    机械臂当前运行:RobotStatus.Running
                    机械臂当前暂停:RobotStatus.Paused
                    机械臂当前暂停:RobotStatus.Error
        """
        state = self.robot.execute(CMD_GET_ROBOT_STATE)
        if state == "0":
            return RobotStatus.Stopped
        elif state == "1":
            return RobotStatus.Running
        else:
            self.raise_error(RobotErrorType.RobotError_Base, RobotErrorType.RobotError_Base,
                             "robot state error {0}".format(state))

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

        rate_offset = 1.0
        if vel > 30:
            rate_offset = 0.3
        elif 10 <= vel <= 30:
            rate_offset = vel / 100
        elif 1 < vel < 10:
            rate_offset = 0.05
        else:
            rate_offset = 0.02
        # 分类
        if direction == "x+":
            x = x + rate_offset
        elif direction == "x-":
            x = x - rate_offset
        elif direction == "y+":
            y = y + rate_offset
        elif direction == "y-":
            y = y - rate_offset
        elif direction == "z+":
            z = z + rate_offset
        elif direction == "z-":
            z = z - rate_offset
        ik_result = self.inverse_kin(current_wp['joint'], [x, y, z], current_wp['ori'])
        if ik_result is not None:
            return {'joint': current_wp["joint"], 'pos': [x, y, z], 'ori': current_wp['ori']}
        else:
            return {'joint': current_wp["joint"], 'pos': [current_wp['pos'][0], current_wp['pos'][1], current_wp['pos'][2]], 'ori': current_wp['ori']}

    def is_move(self):
        """
            是否运动中

            :return 运动状态
        """
        return self.move_state