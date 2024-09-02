# -*- coding: utf-8 -*-
# Thirdparty
import copy
import numpy
import math
import time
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
    c5 = dict()
    c5["axis_number"] = '6'
    c5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c5["lower"] = '[-359.9, -84.9, -174.9, -84.9, -359.9, -359.9]'
    c5["upper"] = '[359.9, 264.9, 174.9, 264.9, 359.9, 359.9]'
    c5["work_radius"] = '0.954'


class JakaRobot7(object):
    # 客户端个数
    __client_count = 0

    def __init__(self, config):
        JakaRobot7.__client_count += 1
        # Config
        self.config = config
        # State related
        self.connected = False
        self.last_error = None
        self.is_estop = False
        # Callback handle
        self.callback = None
        # Event Enabled flag
        self.event_enabled = False
        # Coordinate related
        self.coordinate = {}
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

    # 2023.11.14 nyz add
    def get_robot_info(self, model):
        return RobotInfo.__dict__[model]

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            初始化机械臂控制库

            :return:
        """
        pass

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return:
        """
        # JakaRobot7.logout()
        self.connected = False

    def connect(self):
        """
            链接机械臂

            :return:
        """
        # 登录
        robot_ip = '127.0.0.1'
        if "ip" in self.config.keys():
            robot_ip = self.config["ip"]
        self.robot = jkrc.RC(robot_ip)
        logger.info("jaka_login")
        ret = self.robot.login()
        if ret[0] != 0:
            logger.info("Jaka login error, code = {0}".format(ret[0]))
            raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                             "Jaka login error, code = {0}".format(ret[0]))
        self.connected = True

    def disconnect(self):
        """
            断开机械臂链接

            :return:
        """
        self.uninitialize()

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return:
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
            self.robot.power_off()
            time.sleep(1.0)
        except Exception:
            pass
        # 上电
        logger.info("jaka_power_on")
        ret = self.robot.power_on()
        if ret[0] != 0:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                             "jaka_power_on error, code = {0}".format(ret[0]))
        # 上使能
        logger.info("jaka_enable_robot")
        ret = self.robot.enable_robot()
        if ret[0] != 0:
            logger.info("jaka_enable_robot error, code = {0}".format(ret[0]))
            raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                             "jaka_enable_robot error, code = {0}".format(ret[0]))
        # 设置机器人碰撞等级
        if collision > 5:
            collision = 5
        logger.info("设置机器人碰撞等级 collision: {0}".format(collision))
        ret = self.robot.set_collision_level(collision)
        if ret[0] != 0:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                             "设置机器人碰撞等级 error, code = {0}".format(ret[0]))
        # 设置机器人负载
        ret = self.robot.set_payload(tool_dynamics["payload"], tool_dynamics["position"])
        if ret[0] != 0:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                             "设置机器人负载 error, code = {0}".format(ret[0]))
        # 上电7轴
        print("jaka7 robot_startup omni: {0}".format(self.omni))
        self.omni.load("ROTATE",
                       parameters={self.config["joint7"][0]['motor']: self.config["joint7"][0]['parameters']})

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return:
        """
        self.robot.power_off()

    # 2024.08.29 sjhuang add
    def robot_stop(self):
        """
            停止当前机械臂运动

            :return:
        """
        self.stop()

    def check_event(self):
        """
            检查机械臂是否发生异常事件
        """
        if self.last_error is not None:
            raise self.last_error
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "no socket link")

    def reset_event(self):
        """
            重置机械臂异常
        """
        if self.last_error is not None:
            self.last_error = None
        # update by nyz 2024.1.10
        self.robot.clear_error()
        # update end by nyz 2024.1.10

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    def enable_robot_event(self):
        """
            使能事件回调

            :return:
        """
        if self.connected:
            logger.info("enable_robot_event")
            # 文档不正确，ret是None
            self.robot.set_error_handler(self.robot_event_callback)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        logger.info("callback event = {0}".format(event))
        # 外部回调
        if callable(self.callback):
            callback_event = {
                'type': event,
                'content': str(event)
            }
            self.callback(callback_event)

    def robot_register_callback(self, callback):
        """
            注册事件回调

            :return:
        """
        logger.info("robot_register_callback")
        self.callback = callback

    # ///////////////////////////////////////////////////////////
    # IO function declarations
    # ///////////////////////////////////////////////////////////
    def set_tool_power_type(self, power_type=RobotToolPowerType.OUT_0V):
        """
            设置末端工具供电类型（该机械臂无效）

            :param power_type:  电源类型
                                RobotToolPowerType.OUT_0V
                                RobotToolPowerType.OUT_12V
                                RobotToolPowerType.OUT_24V

            :return:
        """
        raise RobotError(RobotErrorType.RobotError_Assert, "Set tool power type is not supported")

    def set_tool_io_type(self, io_addr, io_type):
        """
            设置末端工具IO类型（该机械臂无效）

            :param io_addr: 工具端IO地址
            :param io_type: 工具端IO类型

            :return
        """
        raise RobotError(RobotErrorType.RobotError_Assert, "Set tool io type is not supported")

    def set_board_io_status(self, io_type, io_name, io_value):
        """
            设置IO状态（该机械臂无效）

            :param io_type: 类型
            :param io_name: 名称
            :param io_value: 状态数值(数字IO，返回0或1,模拟IO返回浮点数）

            :return
        """
        raise RobotError(RobotErrorType.RobotError_Assert, "Set board io status is not supported")

    def set_io_status(self, io_name, io_value):
        """
            设置IO状态

            :params io_type: 面板IO类型
            :params io_name: 面板IO名称
            :params io_value: 面板IO状态值

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if io_value != 0 and io_value != 1:
            raise RobotError(RobotErrorType.RobotError_IllegalParams, "The io_value is wrong")

        io_type, io, no = io_name.split("_")
        index = int(no)
        if io != "O":
            raise RobotError(RobotErrorType.RobotError_IllegalParams, "The io_name is wrong")

        if "EndTool" in io_type:
            ret = self.robot.set_digital_output(IO_TOOL, index, io_value)
        elif "ControlBox" in io_type:
            ret = self.robot.set_digital_output(IO_CABINET, index, io_value)
        elif "Extend" in io_type:
            ret = self.robot.set_digital_output(IO_EXTEND, index, io_value)
        else:
            raise RobotError(RobotErrorType.RobotError_IllegalParams, "The IO type is wrong")

        time.sleep(1)
        if ret[0] != 0:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    # 2024.07.08 check class by nyz add
    def read_io_status(self, io_name):
        io_type, io, no = io_name.split("_")
        index = int(no)
        ret = None
        if io == "O":
            if "EndTool" in io_type:
                ret = self.robot.get_digital_output(IO_TOOL, index)
            elif "ControlBox" in io_type:
                ret = self.robot.get_digital_output(IO_CABINET, index)
            elif "Extend" in io_type:
                ret = self.robot.get_digital_output(IO_EXTEND, index)
        elif io == "I":
            if "EndTool" in io_type:
                ret = self.robot.get_digital_input(IO_TOOL, index)
            elif "ControlBox" in io_type:
                ret = self.robot.get_digital_input(IO_CABINET, index)
            elif "Extend" in io_type:
                ret = self.robot.get_digital_input(IO_EXTEND, index)
        else:
            raise RobotError(RobotErrorType.RobotError_IllegalParams, "The IO type is wrong")

        if ret is not None and ret[0] != 0:
            return ret[1]
        else:
            raise RobotError(RobotErrorType.RobotError_IllegalParams, "Read IO status error")

    # 2023.07.08 check class by nyz add end

    # ///////////////////////////////////////////////////////////
    # Motion function declarations
    # ///////////////////////////////////////////////////////////
    def set_joint_acc(self, maxacc):
        """
            设置关节运动加速度

            :param maxacc: 关节运动最大加速度

            :return:
        """
        pass

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :param maxvel: 关节运动最大速度

            :return:
        """
        self.joint_speed = maxvel

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :param maxacc: 末端直线运动加速度

            :return:
        """
        pass

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :param maxvel: 末端直线运动速度

            :return:
        """
        logger.info("set_end_max_line_velc :{0}".format(maxvel))
        self.linear_speed = 1000.0 * maxvel
        if self.linear_speed > 500:
            self.linear_speed = 500

    def move_joint(self, joints, pos, ori, block=True, index=None, stepping=False, advance=False):
        """
            机械臂轴动

            :param joints: 关节目标
            :param pos: 位置目标[x, y, z]
            :param ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :param block: 运动是否阻塞
            :param index: 关节序号
            :param stepping: 是否步进运动
            :param advance: 是否提前结束运动

            :return:
        """
        self.check_event()
        j7 = math.degrees(joints[6])
        joint7_speed = math.degrees(self.joint_speed) * 0.8
        self.omni.move_joints(self.omni.get_joint_ids(), j7, joint7_speed, joint7_speed * 0.5, False)
        j6 = joints[0:6]
        move_ret = self.robot.joint_move(j6, 0, False, self.joint_speed)
        if not move_ret[0] == 0:
            logger.info("move_joint error code = {0}".format(move_ret[0]))
            raise RobotError(RobotErrorType.RobotError_MoveError, "Move joint error code = {0}".format(move_ret[0]))

        if block:
            while True:
                time.sleep(0.1)
                robot_status = self.robot.get_robot_status()
                if robot_status[0] == 0 and robot_status[1][1] == 1:
                    self.omni.wait_for_joints(self.omni.get_joint_ids())
                    return
                elif robot_status[1][0] != 0:
                    logger.info("move_joint error! get_robot_status error code: {0}".format(robot_status[1][0]))
                    raise RobotError(RobotErrorType.RobotError_MoveError,
                                     "Move joint error! Get robot status error code: {0}".format(robot_status[1][0]))

    def move_line(self, joints, pos, ori, block=True, stepping=False, advance=False):
        """
            机械臂保持当前姿态直线运动

            :param joints: 关节目标
            :param pos: 位置目标[x, y, z]
            :param ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :param block: 运动是否阻塞
            :param stepping: 是否步进运动
            :param advance: 是否提前结束运动

            :return:
        """
        self.check_event()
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
            raise RobotError(RobotErrorType.RobotError_MoveError, "Move line error code = {0}".format(move_ret[0]))

        if block:
            while True:
                time.sleep(0.1)
                robot_status = self.robot.get_robot_status()
                if robot_status[0] == 0 and robot_status[1][1] == 1:
                    return
                elif robot_status[1][0] != 0:
                    logger.info("move_line error! get_robot_status error code: {0}".format(robot_status[1][0]))
                    raise RobotError(RobotErrorType.RobotError_MoveError,
                                     "Move line error! Get robot status error code: {0}".format(robot_status[1][0]))

    def forward_kin(self, joints):
        """
            正解

            :param joints: 关节目标

            :return:
                解算后的位姿信息，
                    六个关节角 {'joint': [],
                    位置 'pos': []
                    姿态 'ori': []}
        """
        j6 = joints[0:6]
        ret = self.robot.kine_forward(j6)
        if ret[0] == 0:
            rpy = [ret[1][3], ret[1][4], ret[1][5]]
            rotation_matrix = OrientationMethod.euler_matrix(math.degrees(rpy[0]),
                                                             math.degrees(rpy[1]),
                                                             math.degrees(rpy[2]))
            ori = OrientationMethod.quaternion_from_matrix(rotation_matrix)
            fk = {
                'joint': joints,
                'pos': [ret[1][0]/1000, ret[1][1]/1000, ret[1][2]/1000],
                'ori': ori
            }
            return fk
        else:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, "Forward_kin error with code: %s" % ret[0])

    def inverse_kin(self, joints, pos, ori, last_joints=None):
        """
            逆解

            :param joints: 关节目标
            :param pos: 位置目标[x, y, z]
            :param ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :param last_joints: 检查解算连续性

            :return:
                解算后的位姿信息，
                    六个关节角 {'joint': [],
                    位置 'pos': []
                    姿态 'ori': []}
        """
        j6 = joints[0:6]
        rotation_matrix = OrientationMethod.quaternion_matrix(ori)
        euler = OrientationMethod.euler_from_matrix(rotation_matrix)
        position_new = (pos[0]*1000, pos[1]*1000, pos[2]*1000,
                        math.radians(euler[0]), math.radians(euler[1]), math.radians(euler[2]))
        ret = self.robot.kine_inverse(j6, position_new)
        if ret[0] == 0:
            target = list(ret[1])
            if last_joints is not None:
                for i in range(len(joints)):
                    previews = joints[i] - last_joints[i]
                    offset = target[i] - joints[i]
                    if previews * offset < 0.0:
                        raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                         "Inverse_kin error")
            target.append(joints[6])
            ik = {"joint": target, "pos": pos, "ori": ori}
            return ik
        else:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, "Inverse_kin error with code: %s" % ret[0])

    def set_vel(self, vel):
        """
            设置示教速度

            :param vel: 示教速度

            :return:
        """
        self.joint_speed = 1.0 * vel
        self.linear_speed = 1000.0 * vel
        if self.linear_speed > 500:
            self.linear_speed = 500

    def set_rotate(self, direction, angle):
        """
            转动姿态

            :param direction: 转动方向
            :param angle: 转动角度

            :return:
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

    def teach_motion_start(self, move_type, joints, pos, ori, index=None):
        """
            设置示教运动开始

            :param move_type: 示教运动类型  "MoveL"  or "MoveJ"
            :param joints: 关节目标
            :param pos: 位置目标[x, y, z]
            :param ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :param index: 关节序号

            :return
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

    def stop(self):
        """
            结束示教运动

            :return:
        """
        self.omni.stop()
        self.robot.motion_abort()
        self.move_state = False
        logger.info("stopMotion jaka motion_stop")

    def stop_motion(self):
        """
             停止示教运动

             :return
        """
        self.omni.stop()
        self.robot.motion_abort()
        self.move_state = False
        logger.info("stopMotion jaka motion_abort")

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
        rotation_matrix = OrientationMethod.euler_matrix(math.degrees(rpy[0]),
                                                         math.degrees(rpy[1]),
                                                         math.degrees(rpy[2]))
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
                raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                 "Get robot state error with code: %s" % ret[1])
        else:
            raise RobotError(RobotErrorType.RobotError_ExecuteError,
                             "Get robot state error with code: %s" % ret[0])

    def get_max_value(self, direction, work_radius, vel):
        """
            计算机械臂XYZ平移最大值时的关节角度

            :param direction: 方向
            :param work_radius: 工作半径
            :param vel: 速度

            :return: 最大值时关节角度
        """
        # Get edge point
        current_wp = self.get_current_waypoint()
        if direction == X_FORWARD:
            return self.__calc_edge(current_wp, 0.03, 0, 0, -15)
        elif direction == X_REVERSE:
            return self.__calc_edge(current_wp, -0.03, 0, 0, -15)
        elif direction == Y_FORWARD:
            return self.__calc_edge(current_wp, 0, 0.03, 0, -15)
        elif direction == Y_REVERSE:
            return self.__calc_edge(current_wp, 0, -0.03, 0, -15)
        elif direction == Z_FORWARD:
            return self.__calc_edge(current_wp, 0, 0, 0.03, -15)
        elif direction == Z_REVERSE:
            return self.__calc_edge(current_wp, 0, 0, -0.03, -15)
        elif direction == RX_FORWARD:
            return self.__calc_ori_edge(current_wp, 5, 0, 0, -3)
        elif direction == RX_REVERSE:
            return self.__calc_ori_edge(current_wp, -5, 0, 0, -3)
        elif direction == RY_FORWARD:
            return self.__calc_ori_edge(current_wp, 0, 5, 0, -3)
        elif direction == RY_REVERSE:
            return self.__calc_ori_edge(current_wp, 0, -5, 0, -3)
        elif direction == RZ_FORWARD:
            return self.__calc_ori_edge(current_wp, 0, 0, 5, -3)
        elif direction == RZ_REVERSE:
            return self.__calc_ori_edge(current_wp, 0, 0, -5, -3)
        else:
            raise RobotError(RobotErrorType.RobotError_IllegalParams, "No supported direction: '%s'" % direction)

    def get_stepping_value(self, steps):
        """
            计算机械臂步进值

            :param steps: 步进距离

            :return: 步进后的目标位置
        """
        # 获取当前位置
        current_waypoint = self.get_current_waypoint()
        if self.coordinate is not None and self.coordinate['coord_type'] != RobotCoordType.Base_Coordinate:
            rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
            rotation_matrix[0][3] = current_waypoint["pos"][0]
            rotation_matrix[1][3] = current_waypoint["pos"][1]
            rotation_matrix[2][3] = current_waypoint["pos"][2]
            # # 坐标系偏移
            # coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
            # coordinate_matrix[0][3] = self.coordinate["pos"][0]
            # coordinate_matrix[1][3] = self.coordinate["pos"][1]
            # coordinate_matrix[2][3] = self.coordinate["pos"][2]
            # rotation_matrix = numpy.dot(rotation_matrix, coordinate_matrix)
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
        else:
            # 检查是否是位置步进
            position_module = math.sqrt(math.pow(steps["pos"][0], 2)
                                        + math.pow(steps["pos"][1], 2)
                                        + math.pow(steps["pos"][2], 2))
            if position_module > EPS:
                rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
                rotation_matrix[0][3] = current_waypoint["pos"][0]
                rotation_matrix[1][3] = current_waypoint["pos"][1]
                rotation_matrix[2][3] = current_waypoint["pos"][2]
                # if self.coordinate:
                #     # 坐标系偏移
                #     coordinate_matrix = OrientationMethod.quaternion_matrix(self.coordinate['ori'])
                #     coordinate_matrix[0][3] = self.coordinate["pos"][0]
                #     coordinate_matrix[1][3] = self.coordinate["pos"][1]
                #     coordinate_matrix[2][3] = self.coordinate["pos"][2]
                #     rotation_matrix = numpy.dot(coordinate_matrix, rotation_matrix)
                # 步进偏移
                rotation_matrix[0][3] = rotation_matrix[0][3] + steps["pos"][0]
                rotation_matrix[1][3] = rotation_matrix[1][3] + steps["pos"][1]
                rotation_matrix[2][3] = rotation_matrix[2][3] + steps["pos"][2]
            else:
                rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
                step_matrix = OrientationMethod.quaternion_matrix(steps['ori'])
                rotation_matrix = numpy.dot(step_matrix, rotation_matrix)
                rotation_matrix[0][3] = current_waypoint["pos"][0]
                rotation_matrix[1][3] = current_waypoint["pos"][1]
                rotation_matrix[2][3] = current_waypoint["pos"][2]
            # 转换
            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        return self.inverse_kin(current_waypoint['joint'], pos, quaternion)

    def is_move(self):
        """
            是否运动中

            :return: 运动状态
        """
        return self.move_state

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

            :return:
        """
        self.coordinate = coordinate

    def get_coordinate(self):
        """
            获取当前坐标系
            coordinate = {'name': 'Coordinate name',
                          'coord_type': 'base' or 'tool' or 'user',
                          'pos': [0.0, 0.0, 0.0], # X, Y, Z
                          'ori': [1.0, 0.0, 0.0, 0.0], # Quaternion (W, X, Y, Z)}

            :return: 当前坐标系
        """
        return self.coordinate

    # ///////////////////////////////////////////////////////////
    # Private function declarations
    # ///////////////////////////////////////////////////////////
    def __calc_edge(self, waypoint, x_offset, y_offset, z_offset, ratio):
        """
            Calc work range edge point base on joint angles

            :param waypoint: Current waypoint.
            :param x_offset: X position offset.
            :param y_offset: Y position offset.
            :param z_offset: Z position offset.
            :param ratio: Offset ratio

            :return 当前位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        # last_wp = copy.deepcopy(waypoint)
        new_wp = copy.deepcopy(waypoint)
        while True:
            try:
                if self.coordinate is not None and self.coordinate['coord_type'] != RobotCoordType.Base_Coordinate:
                    rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                    rotation_matrix[0][3] = new_wp["pos"][0]
                    rotation_matrix[1][3] = new_wp["pos"][1]
                    rotation_matrix[2][3] = new_wp["pos"][2]
                    # 步进偏移
                    offset_matrix = OrientationMethod.quaternion_matrix([1, 0, 0, 0])
                    offset_matrix[0][3] += x_offset
                    offset_matrix[1][3] += y_offset
                    offset_matrix[2][3] += z_offset
                    rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
                    # 转换
                    pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
                    matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
                    quaternion = OrientationMethod.quaternion_from_matrix(matrix)
                else:
                    rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                    rotation_matrix[0][3] = new_wp["pos"][0]
                    rotation_matrix[1][3] = new_wp["pos"][1]
                    rotation_matrix[2][3] = new_wp["pos"][2]
                    # 步进偏移
                    rotation_matrix[0][3] += x_offset
                    rotation_matrix[1][3] += y_offset
                    rotation_matrix[2][3] += z_offset
                    # 转换
                    pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
                    matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
                    quaternion = OrientationMethod.quaternion_from_matrix(matrix)
                wp = self.inverse_kin(new_wp['joint'], pos, quaternion)
                # last_wp = copy.deepcopy(new_wp)
                new_wp = copy.deepcopy(wp)
            except RobotError:
                while True:
                    try:
                        if self.coordinate is not None \
                                and self.coordinate['coord_type'] != RobotCoordType.Base_Coordinate:
                            rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                            rotation_matrix[0][3] = new_wp["pos"][0]
                            rotation_matrix[1][3] = new_wp["pos"][1]
                            rotation_matrix[2][3] = new_wp["pos"][2]
                            # 步进偏移
                            offset_matrix = OrientationMethod.quaternion_matrix([1, 0, 0, 0])
                            offset_matrix[0][3] += x_offset / ratio
                            offset_matrix[1][3] += y_offset / ratio
                            offset_matrix[2][3] += z_offset / ratio
                            rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
                            # 转换
                            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
                            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
                            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
                        else:
                            rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                            rotation_matrix[0][3] = new_wp["pos"][0]
                            rotation_matrix[1][3] = new_wp["pos"][1]
                            rotation_matrix[2][3] = new_wp["pos"][2]
                            # 步进偏移
                            rotation_matrix[0][3] += x_offset / ratio
                            rotation_matrix[1][3] += y_offset / ratio
                            rotation_matrix[2][3] += z_offset / ratio
                            # 转换
                            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
                            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
                            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
                        wp = self.inverse_kin(new_wp['joint'], pos, quaternion)
                        # last_wp = copy.deepcopy(new_wp)
                        new_wp = copy.deepcopy(wp)
                        break
                    except RobotError:
                        time.sleep(0.001)
                        continue
                break
            time.sleep(0.001)
        return new_wp

    def __calc_ori_edge(self, waypoint, rx_offset, ry_offset, rz_offset, ratio):
        """
            Calc work range edge point base on joint angles

            :param waypoint: Current waypoint.
            :param rx_offset: X Orientation offset.
            :param ry_offset: Y Orientation offset.
            :param rz_offset: Z Orientation offset.
            :param ratio: Offset ratio

            :return 当前位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        last_wp = copy.deepcopy(waypoint)
        new_wp = copy.deepcopy(waypoint)
        while True:
            try:
                if self.coordinate is not None and self.coordinate['coord_type'] != RobotCoordType.Base_Coordinate:
                    # Base Matrix
                    rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                    # Offset Matrix
                    offset_matrix = numpy.array(OrientationMethod.euler_matrix(rx_offset, ry_offset, rz_offset))
                    rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
                    # 转换
                    matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
                    quaternion = OrientationMethod.quaternion_from_matrix(matrix)
                else:
                    # Base Matrix
                    rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                    # Offset Matrix
                    offset_matrix = numpy.array(OrientationMethod.euler_matrix(rx_offset, ry_offset, rz_offset))
                    rotation_matrix = numpy.dot(offset_matrix, rotation_matrix)
                    # 转换
                    matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
                    quaternion = OrientationMethod.quaternion_from_matrix(matrix)
                wp = self.inverse_kin(new_wp['joint'], new_wp['pos'], quaternion, last_joints=last_wp['joint'])
                last_wp = copy.deepcopy(new_wp)
                new_wp = copy.deepcopy(wp)
            except RobotError:
                break
            time.sleep(0.001)
        return new_wp
