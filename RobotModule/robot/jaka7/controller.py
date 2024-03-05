# -*- coding: utf-8 -*-
# Thirdparty
import math
import time
from enum import Enum
from .linux.libs import jkrc

# Location
from ..defines import *

import OmniLibs.driver.driver as omni

# Utils
from Utils.logger import LoggerManager
from Utils.unit import OrientationMethod

logger = LoggerManager().getLogger('jaka')


IO_CABINET = 0  # 控制柜面板IO
IO_TOOL = 1  # 工具IO
IO_EXTEND = 2  # 扩展IO


class RobotInfo:
    mini = dict()
    mini["axis_number"] = '7'
    mini["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    mini["lower"] = '[-359.9, -124.9, -129.9, -359.9, -119.9, -359.9, -179.0]'
    mini["upper"] = '[359.9, 124.9, 129.9, 359.9, 119.9, 359.9, 179.0]'
    mini["work_radius"] = '0.58'
    zu3 = dict()
    zu3["axis_number"] = '7'
    zu3["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    zu3["lower"] = '[-359.9, -84.9, -174.9, -84.9, -359.9, -359.9, -179.0]'
    zu3["upper"] = '[359.9, 264.9, 174.9, 264.9, 359.9, 359.9, 179.0]'
    zu3["work_radius"] = '0.626'
    zu5 = dict()
    zu5["axis_number"] = '7'
    zu5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    zu5["lower"] = '[-359.9, -84.9, -174.9, -84.9, -359.9, -359.9, -179.0]'
    zu5["upper"] = '[359.9, 264.9, 174.9, 264.9, 359.9, 359.9, 179.0]'
    zu5["work_radius"] = '0.954'


class JakaRobot7(object):
    # 客户端个数
    __client_count = 0

    def __init__(self, config):
        JakaRobot7.__client_count += 1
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
        # Motion related
        self.joint_speed = 0.1      # rad/s
        self.linear_speed = 100.0      # mm/s
        # Rotate related
        self.rotate = self
        self.move_state = False
        # OMNI
        self.omni = omni.Driver()

    def __del__(self):
        JakaRobot7.__client_count -= 1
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
        return RobotErrorType.RobotError_SUCC

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        JakaRobot7.logout()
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
        robot_ip = '127.0.0.1'
        if "ip" in self.config.keys():
            robot_ip = self.config["ip"]
        self.robot = jkrc.RC(robot_ip)
        logger.info("jaka_login")
        # 上电7轴
        # self.omni.initialize("OMNI_ROTATE", self.config["joint7"])
        # self.omni.load("ROTATE", omni.ONLINE, parameters={self.config["joint7"][0]['motor']: self.config["joint7"][0]['parameters']})

        logger.info("omni_login")
        ret = self.robot.login()
        if ret[0] != 0:
            logger.info("Jaka login error, code = {0}".format(ret[0]))
            self.raise_error(RobotErrorType.RobotError_LOGIN_FAILED, ret[0], "Jaka login error")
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
        collision = 5
        if "collision" in self.config.keys():
            collision = self.config["collision"]
        tool_dynamics = RobotDefaultParameters.tool_dynamics
        if "payload" in self.config.keys():
            tool_dynamics["payload"] = self.config["payload"]
        if "COM" in self.config.keys():
            tool_dynamics["position"] = self.config["COM"]

        try:
            JakaRobot7.power_off()
            time.sleep(1.0)
        except Exception as err:
            pass
        # 上电
        logger.info("jaka_power_on")
        ret = self.robot.power_on()
        if ret[0] != 0:
            logger.info("jaka_power_on error, code = {0}".format(ret[0]))
            self.raise_error(RobotErrorType.RobotError_Base, ret[0], "jaka_power_on error")
        # 上使能
        logger.info("jaka_enable_robot")
        ret = self.robot.enable_robot()
        if ret[0] != 0:
            logger.info("jaka_enable_robot error, code = {0}".format(ret[0]))
            self.raise_error(RobotErrorType.RobotError_Base, ret[0], "jaka_enable_robot error")
        # 设置机器人碰撞等级
        if collision > 5:
            collision = 5
        logger.info("设置机器人碰撞等级 collision: {0}".format(collision))
        ret = self.robot.set_collision_level(collision)
        if ret[0] != 0:
            logger.info("设置机器人碰撞等级 error, code = {0}".format(ret[0]))
            self.raise_error(RobotErrorType.RobotError_Base, ret[0], "设置机器人碰撞等级 error")
        # 设置机器人负载
        ret = self.robot.set_payload(tool_dynamics["payload"], tool_dynamics["position"])
        if ret[0] != 0:
            logger.info("设置机器人负载 error, code = {0}".format(ret[0]))
            self.raise_error(RobotErrorType.RobotError_Base, ret[0], "设置机器人负载 error")
        # 上电7轴
        print("jaka7 robot_startup omni: {0}".format(self.omni))
        self.omni.load("ROTATE", omni.ONLINE, parameters={self.config["joint7"][0]['motor']: self.config["joint7"][0]['parameters']})

        return RobotErrorType.RobotError_SUCC

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        JakaRobot7.power_off()
        return RobotErrorType.RobotError_SUCC

    def check_event(self):
        """
            检查机械臂是否发生异常事件
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise self.last_error
        if not self.connected:
            self.raise_error(RobotErrorType.RobotError_NoLink, 0, "no socket link")

    def reset_event(self):
        """
            重置机械臂异常
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            self.last_error = RobotError()
        # update by nyz 2024.1.10
        self.robot.clear_error()
        self.omni.finalize()
        # self.omni.load("ROTATE", omni.ONLINE, parameters={self.config["joint7"][0]['motor']: self.config["joint7"][0]['parameters']})
        # update end by nyz 2024.1.10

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
        if self.connected:
            logger.info("enable_robot_event")
            ret = self.robot.set_error_handler(self.robot_event_callback)
            # if ret[0] != 0:  文档不正确，ret是None
            #     logger.info("set_error_handler error : {0}".format(ret[1]))
            #     return JakaErrorType.JakaError_Error
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        logger.info("callback event = {0}".format(event))
        # 外部回调
        if callable(self.callback):
            txt = self.get_event_content(event)
            callback_event = {
                'type': "error",
                'code': event,
                'content': str(txt)
            }
            self.callback(callback_event)

    def get_event_content(self, code):
        """
            解析，获取事件内容

            :return 事件内容
        """
        return code

    def robot_register_callback(self, callback):
        """
            注册事件回调
        """
        logger.info("robot_register_callback")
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
            设置面板IO状态

            :prams io_type: 面板IO类型
            :prams io_name: 面板IO名称
            :prams io_value: 面板IO状态值

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return self.set_io_status(io_type, io_name, io_value)

    def set_io_status(self, io_type, io_name, io_value):
        """
            设置IO状态

            :prams io_type: 面板IO类型
            :prams io_name: 面板IO名称
            :prams io_value: 面板IO状态值

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if io_type not in (IO_CABINET, IO_TOOL, IO_EXTEND):
            logger.warn("JAKA set_io_status io_type error !!!")
            return RobotErrorType.RobotError_Base
        if not isinstance(io_name, int):
            logger.warn("JAKA set_io_status io_name error !!!")
            return RobotErrorType.RobotError_Base
        ret = self.robot.set_digital_output(io_type, io_name, io_value)
        if ret[0] == 0:
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("JAKA set_io_status error !!! error code:{0}".format(ret[0]))
            return RobotErrorType.RobotError_Base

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
        return RobotErrorType.RobotError_SUCC

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :prams maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.joint_speed = maxvel
        return RobotErrorType.RobotError_SUCC

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :prams maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :prams maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        logger.info("set_end_max_line_velc :{0}".format(maxvel))
        self.linear_speed = 1000.0 * maxvel
        if self.linear_speed > 500:
            self.linear_speed = 500
        return RobotErrorType.RobotError_SUCC

    def move_joint(self, joints, pos, ori, block=True):
        """
            机械臂轴动

            :prams joints: 关节目标
            :prams pos: 位置目标[x, y, z]
            :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :prams block: 运动是否阻塞

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        j7 = math.degrees(joints[6])
        joint7_speed = math.degrees(self.joint_speed) * 0.8
        self.omni.move_joints(self.omni.get_joint_ids(), j7, joint7_speed, joint7_speed * 0.5, False)
        j6 = joints[0:6]
        move_ret = self.robot.joint_move(j6, 0, False, self.joint_speed)
        if not move_ret[0] == 0:
            logger.info("move_joint error code = {0}".format(move_ret[0]))
            self.raise_error(RobotErrorType.RobotError_Move, move_ret[0], "move_joint error")

        if block:
            while True:
                time.sleep(0.1)
                robot_status = self.robot.get_robot_status()
                if robot_status[0] == 0 and robot_status[1][1] == 1:
                    self.omni.wait_for_joints(self.omni.get_joint_ids())
                    return RobotErrorType.RobotError_SUCC
                elif robot_status[1][0] != 0:
                    logger.info("move_joint error! get_robot_status error code: {0}".format(robot_status[1][0]))
                    self.raise_error(RobotErrorType.RobotError_Move, robot_status[1][0], "move_joint error")
        else:
            return RobotErrorType.RobotError_SUCC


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
        j6 = joints[0:6]
        j7 = math.degrees(joints[6])
        if math.degrees(self.joint_speed) > 25.0:
            joint7_speed = 25.0
        else:
            joint7_speed = math.degrees(self.joint_speed)
        self.omni.move_joints(self.omni.get_joint_ids(), j7, joint7_speed, joint7_speed * 0.5, True)
        result = self.robot.kine_forward(j6)
        pose = result[1]
        move_ret = self.robot.linear_move(pose, 0, False, self.linear_speed)

        if not move_ret[0] == 0:
            logger.info("move_line error code = {0}".format(move_ret[0]))
            self.raise_error(RobotErrorType.RobotError_Move, move_ret[0], "move_line error")

        if block:
            while True:
                time.sleep(0.1)
                robot_status = self.robot.get_robot_status()
                if robot_status[0] == 0 and robot_status[1][1] == 1:
                    return RobotErrorType.RobotError_SUCC
                elif robot_status[1][0] != 0:
                    logger.info("move_line error! get_robot_status error code: {0}".format(robot_status[1][0]))
                    self.raise_error(RobotErrorType.RobotError_Move, robot_status[1][0], "move_line error")
        else:
            return RobotErrorType.RobotError_SUCC


    def forward_kin(self, joints):
        """
            正解

            :prams joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        j6 = joints[0:6]
        ret = self.robot.kine_forward(j6)
        if ret[0] == 0:
            rpy = [ret[1][3], ret[1][4], ret[1][5]]
            rotation_matrix = OrientationMethod.euler_matrix(math.degrees(rpy[0]), math.degrees(rpy[1]), math.degrees(rpy[2]))
            ori = OrientationMethod.quaternion_from_matrix(rotation_matrix)
            fk = {
                'joint': joints,
                'pos': [ret[1][0]/1000, ret[1][1]/1000, ret[1][2]/1000],
                'ori': ori
            }
            return fk
        else:
            self.raise_error(RobotErrorType.RobotError_Move, ret[0], "forward_kin error")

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
        j6 = joints[0:6]
        rotation_matrix = OrientationMethod.quaternion_matrix(ori)
        euler = OrientationMethod.euler_from_matrix(rotation_matrix)
        position_new = (pos[0]*1000, pos[1]*1000, pos[2]*1000, math.radians(euler[0]), math.radians(euler[1]), math.radians(euler[2]))
        ret = self.robot.kine_inverse(j6, position_new)
        if ret[0] == 0:
            j7 = list(ret[1])
            j7.append(joints[6])
            ik = {"joint": j7, "pos": pos, "ori": ori}
            return ik
        else:
            return None

    def set_vel(self, vel):
        """
            设置示教速度

            :prams vel: 示教速度
        """
        self.joint_speed = 1.0 * vel
        self.linear_speed = 1000.0 * vel
        if self.linear_speed > 500:
            self.linear_speed = 500
        return RobotErrorType.RobotError_SUCC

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
        current_wp = self.get_current_waypoint()
        if direction == "rx":
            current_wp['ori'][0] += angle
        elif direction == "ry":
            current_wp['ori'][1] += angle
        elif direction == "rz":
            current_wp['ori'][2] += angle
        joint = self.inverse_kin(current_wp['joint'], current_wp['pos'], current_wp['ori'])
        self.move_joint(joint['joint'], current_wp['pos'], current_wp['ori'], block=False)

    def teach_motion_start(self, move_type, joints, pos, ori):
        """
            设置示教运动开始

            :prams move_type: 示教运动类型  "MoveL"  or "MoveJ"
            :prams joints: 关节目标
            :prams pos: 位置目标[x, y, z]
            :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if move_type == "MoveL":
            logger.info("teach_motion_start moveL joints:{0}  pos:{1}  ori:{2}".format(joints, pos, ori))
            self.move_state = True
            self.move_line(joints, pos, ori, block=False)
        elif move_type == "MoveJ":
            self.move_state = True
            self.move_joint(joints, pos, ori, block=False)

    def stop(self):
        """
            结束示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.omni.stop()
        self.robot.motion_abort()
        self.move_state = False

    def stop_motion(self):
        """
            停止示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """

        self.omni.stop()
        self.robot.motion_abort()
        self.move_state = False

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
        ret = self.robot.get_joint_position()
        joints = list(ret[1])
        kf_ret = self.robot.kine_forward(joints)
        rpy = [kf_ret[1][3], kf_ret[1][4], kf_ret[1][5]]
        rotation_matrix = OrientationMethod.euler_matrix(math.degrees(rpy[0]), math.degrees(rpy[1]), math.degrees(rpy[2]))
        ori = OrientationMethod.quaternion_from_matrix(rotation_matrix)
        j7 = self.omni.get_joints(self.omni.get_joint_ids())
        joints.append(math.radians(j7[0]))
        return {'joint': joints, 'pos': [kf_ret[1][0]/1000, kf_ret[1][1]/1000, kf_ret[1][2]/1000], 'ori': ori}

    def get_robot_state(self):
        """
            获取机械臂当前状态

            :return 机械臂当前状态
                    机械臂当前停止:RobotStatus.Stopped
                    机械臂当前运行:RobotStatus.Running
                    机械臂当前暂停:RobotStatus.Paused
                    机械臂当前暂停:RobotStatus.Error
        """
        ret = self.robot.get_program_state()
        if ret[0] == 0:
            if ret[1] == 0:
                return RobotStatus.Stopped
            elif ret[1] == 1:
                return RobotStatus.Running
            elif ret[1] == 2:
                return RobotStatus.Paused
            else:
                self.raise_error(RobotErrorType.RobotError_Move, ret[0], "get_robot_state error")
        else:
            self.raise_error(RobotErrorType.RobotError_Move, ret[0], "get_robot_state error")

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
            return {'joint': ik_result["joint"], 'pos': [x, y, z], 'ori': current_wp['ori']}
        else:
            return {'joint': current_wp["joint"], 'pos': [current_wp['pos'][0], current_wp['pos'][1], current_wp['pos'][2]], 'ori': current_wp['ori']}

    def is_move(self):
        """
            是否运动中

            :return 运动状态
        """
        return self.move_state
