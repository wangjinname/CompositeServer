# -*- coding: utf-8 -*-
# Thirdparty
import numpy
import math
import time
from .linux.libs import jkrc

# Location
from ..defines import *

# Utils
from Utils.logger import LoggerManager
from Utils.unit import OrientationMethod

logger = LoggerManager().getLogger('jaka')


IO_CABINET = 0  # 控制柜面板IO
IO_TOOL = 1  # 工具IO
IO_EXTEND = 2  # 扩展IO


class RobotInfo:
    mini = dict()
    mini["axis_number"] = '6'
    mini["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    mini["lower"] = '[-359.9, -124.9, -129.9, -359.9, -119.9, -359.9]'
    mini["upper"] = '[359.9, 124.9, 129.9, 359.9, 119.9, 359.9]'
    mini["work_radius"] = '0.58'
    zu3 = dict()
    zu3["axis_number"] = '6'
    zu3["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    zu3["lower"] = '[-359.9, -84.9, -174.9, -84.9, -359.9, -359.9]'
    zu3["upper"] = '[359.9, 264.9, 174.9, 264.9, 359.9, 359.9]'
    zu3["work_radius"] = '0.626'
    zu5 = dict()
    zu5["axis_number"] = '6'
    zu5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    zu5["lower"] = '[-359.9, -84.9, -174.9, -84.9, -359.9, -359.9]'
    zu5["upper"] = '[359.9, 264.9, 174.9, 264.9, 359.9, 359.9]'
    zu5["work_radius"] = '0.954'
    c5 = dict()
    c5["axis_number"] = '6'
    c5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c5["lower"] = '[-359.9, -84.9, -174.9, -84.9, -359.9, -359.9]'
    c5["upper"] = '[359.9, 264.9, 174.9, 264.9, 359.9, 359.9]'
    c5["work_radius"] = '0.954'
    c7 = dict()
    c7["axis_number"] = '6'
    c7["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c7["lower"] = '[-359.9, -84.9, -174.9, -84.9, -359.9, -359.9]'
    c7["upper"] = '[359.9, 264.9, 174.9, 264.9, 359.9, 359.9]'
    c7["work_radius"] = '0.819'


class JakaRobot(object):
    # 客户端个数
    __client_count = 0

    def __init__(self, config):
        JakaRobot.__client_count += 1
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

    def __del__(self):
        JakaRobot.__client_count -= 1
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
        # JakaRobot.logout()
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
            self.robot.power_off()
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
        return RobotErrorType.RobotError_SUCC

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.robot.power_off()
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
        pass
        # return self.set_io_status(io_type, io_name, io_value)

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
            raise Exception("The io_value is wrong.")

        type, io, no = io_name.split("_")
        index = int(no)
        if io != "O":
            raise Exception("The io_name is wrong.")

        if "EndTool" in type:
            ret = self.robot.set_digital_output(IO_TOOL, index, io_value)
        elif "ControlBox" in type:
            ret = self.robot.set_digital_output(IO_CABINET, index, io_value)
        elif "Extend" in type:
            ret = self.robot.set_digital_output(IO_EXTEND, index, io_value)
        else:
            raise Exception("The IO type is wrong.")

        time.sleep(1)
        if ret[0] == 0:
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("JAKA set_io_status error !!! error code:{0}".format(ret[0]))
            return RobotErrorType.RobotError_Base

    # 2024.07.08 check class by nyz add
    def read_io_status(self, io_name):
        type, io, no = io_name.split("_")
        index = int(no)
        if io == "O":
            if "EndTool" in type:
                ret = self.robot.get_digital_output(IO_TOOL, index)
            elif "ControlBox" in type:
                ret = self.robot.get_digital_output(IO_CABINET, index)
            elif "Extend" in type:
                ret = self.robot.get_digital_output(IO_EXTEND, index)
        elif io == "I":
            if "EndTool" in type:
                ret = self.robot.get_digital_input(IO_TOOL, index)
            elif "ControlBox" in type:
                ret = self.robot.get_digital_input(IO_CABINET, index)
            elif "Extend" in type:
                ret = self.robot.get_digital_input(IO_EXTEND, index)
        else:
            raise Exception("The IO type is wrong.")
        if ret[0] == 0:
            return ret[1]
        else:
            raise Exception("Read IO status error.")

    # 2023.07.08 check class by nyz add end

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
        return RobotErrorType.RobotError_SUCC

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :params maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.joint_speed = maxvel
        return RobotErrorType.RobotError_SUCC

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :params maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        return RobotErrorType.RobotError_SUCC

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :params maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        logger.info("set_end_max_line_velc :{0}".format(maxvel))
        self.linear_speed = 1000.0 * maxvel
        if self.linear_speed > 500:
            self.linear_speed = 500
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
        move_ret = self.robot.joint_move(joints, 0, False, self.joint_speed)
        if not move_ret[0] == 0:
            logger.info("move_joint error code = {0}".format(move_ret[0]))
            self.raise_error(RobotErrorType.RobotError_Move, move_ret[0], "move_joint error")
        if block:
            while True:
                time.sleep(0.1)
                robot_status = self.robot.get_robot_status()
                if robot_status[0] == 0 and robot_status[1][1] == 1:
                    return RobotErrorType.RobotError_SUCC
                elif robot_status[1][0] != 0:
                    logger.info("move_joint error! get_robot_status error code: {0}".format(robot_status[1][0]))
                    self.raise_error(RobotErrorType.RobotError_Move, robot_status[1][0], "move_joint error")
        else:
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
        result = self.robot.kine_forward(joints)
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

            :params joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        ret = self.robot.kine_forward(joints)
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

            :params joints: 关节目标
            :params pos: 位置目标[x, y, z]
            :params ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        rotation_matrix = OrientationMethod.quaternion_matrix(ori)
        euler = OrientationMethod.euler_from_matrix(rotation_matrix)
        position_new = (pos[0]*1000, pos[1]*1000, pos[2]*1000, math.radians(euler[0]), math.radians(euler[1]), math.radians(euler[2]))
        ret = self.robot.kine_inverse(joints, position_new)
        if ret[0] == 0:
            ik = {"joint": ret[1], "pos": pos, "ori": ori}
            return ik
        else:
            return None

    def set_vel(self, vel):
        """
            设置示教速度

            :params vel: 示教速度
        """
        self.joint_speed = 1.0 * vel
        self.linear_speed = 1000.0 * vel
        if self.linear_speed > 500:
            self.linear_speed = 500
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

    def stop(self):
        """
            结束示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.robot.motion_abort()
        self.move_state = False
        logger.info("stopMotion jaka motion_stop")

    def stop_motion(self):
        """
            停止示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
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
        ret = self.robot.kine_forward(joints)
        rpy = [ret[1][3], ret[1][4], ret[1][5]]
        rotation_matrix = OrientationMethod.euler_matrix(math.degrees(rpy[0]), math.degrees(rpy[1]), math.degrees(rpy[2]))
        ori = OrientationMethod.quaternion_from_matrix(rotation_matrix)
        return {'joint': joints, 'pos': [ret[1][0]/1000, ret[1][1]/1000, ret[1][2]/1000], 'ori': ori}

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
            return None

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

    def is_move(self):
        """
            是否运动中

            :return 运动状态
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
