# -*- coding: utf-8 -*-
# Thirdparty
import numpy
import requests.exceptions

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
    gofa5["euler_degree_freedom"] = '3'
    gofa10 = dict()
    gofa10["axis_number"] = '6'
    gofa10["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gofa10["lower"] = '[-179.9, -179.9, -254.9, -179.9, -179.9, -269.9]'
    gofa10["upper"] = '[179.9, 179.9, 84.9, 179.9, 179.9, 269.9]'
    gofa10["work_radius"] = '1.62'
    gofa10["euler_degree_freedom"] = '3'
    gofa12 = dict()
    gofa12["axis_number"] = '6'
    gofa12["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gofa12["lower"] = '[-179.9, -179.9, -254.9, -179.9, -179.9, -269.9]'
    gofa12["upper"] = '[179.9, 179.9, 84.9, 179.9, 179.9, 269.9]'
    gofa12["work_radius"] = '1.37'
    gofa12["euler_degree_freedom"] = '3'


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
        # Handle for TCP rotate
        self.rotate = self
        # Acceleration
        self.acc = 0.0

    def __del__(self):
        self.uninitialize()

    @property
    def client(self):
        if self.connection_mode == ConnectionMode.RWS:
            return self.rws_client
        else:
            return self.rapid_client

    # 2023.11.14 nyz add
    def get_robot_info(self, model):
        return RobotInfo.__dict__[model]

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def raise_error(self, error_code, error_msg):
        """
            Raise a robot error.

            :param error_code: Error Code
            :param error_msg: Error message

            :return:
        """
        self.last_error = RobotError(error_code, error_msg)
        self.robot_event_callback(error_code, error_msg)
        raise self.last_error

    def initialize(self):
        """
            初始化机械臂控制库

            :return:
        """
        self.is_initialized = True

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return:
        """
        self.disconnect()
        self.is_initialized = False

    def connect(self):
        """
            链接机械臂

            :return:
        """
        robot_ip = '127.0.0.1'
        if "ip" in self.config.keys():
            robot_ip = self.config["ip"]
        # robot_port = None
        # robot_mode = ConnectionMode.RWS
        self.client.initialize(robot_ip)
        self.connected = True

    def disconnect(self):
        """
            断开机械臂链接

            :return:
        """
        self.client.shutdown()
        self.connected = False

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return:
        """
        try:
            self.client.startup()
            collision = 7
            if "collision" in self.config.keys():
                collision = self.config["collision"]
            tool_dynamics = RobotDefaultParameters.tool_dynamics
            if "payload" in self.config.keys():
                tool_dynamics["payload"] = self.config["payload"]
            if "COM" in self.config.keys():
                tool_dynamics["position"] = self.config["COM"]

            motionsupervision = self.client.get_motionsystem_motionsupervision("ROB_1")
            logger.info("motionsupervision: %s" % motionsupervision)
            if motionsupervision[0] == 'FALSE':
                self.client.mastership_request()
                self.client.set_motionsystem_motionsupervision_mode("ROB_1", "TRUE")
                self.client.set_motionsystem_motionsupervision_level("ROB_1", int(1 + ((300 - 1) / 10) * collision))
                self.client.mastership_release()
            else:
                if motionsupervision[1] == int(1 + (collision / (10 * (300 - 1)))):
                    self.client.mastership_request()
                    self.client.set_motionsystem_motionsupervision_level("ROB_1", int(1 + ((300 - 1) / 10) * collision))
                    self.client.mastership_release()
            logger.info("robot startup succeed")
            self.last_error = None
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return:
        """
        # TODO Shutdown RAPID Running
        self.disconnect()

    def robot_stop(self):
        """
            结束示教运动

            :return:
        """
        self.stop_motion()

    def check_event(self):
        """
            检查机械臂是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

    def reset_event(self):
        """
            重置机械臂异常

            :return:
        """
        if self.last_error is not None:
            self.last_error = None

            self.is_estop = False

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    def enable_robot_event(self):
        """
            使能事件回调

            :return:
        """
        self.event_enabled = True

    def robot_event_callback(self, sts, msg):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        if callable(self.callback):
            callback_event = {
                'type': sts,
                'content': msg
            }
            self.callback(callback_event)

    def robot_register_callback(self, callback):
        """
            注册事件回调

            :return:
        """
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

    # ///////////////////////////////////////////////////////////
    # Motion function declarations
    # ///////////////////////////////////////////////////////////
    def set_joint_acc(self, maxacc):
        """
            设置关节运动加速度

            :param maxacc: 关节运动最大加速度

            :return:
        """
        logger.info("set_joint_acc :{0}".format(maxacc))
        # Acceleration is fixed in RAPID program
        self.acc = maxacc

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :param maxvel: 关节运动最大速度

            :return:
        """
        try:
            logger.info("set_joint_vel :{0}".format(maxvel))
            self.client.SetSpeed(maxvel, self.acc)
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :param maxacc: 末端直线运动加速度

            :return:
        """
        logger.info("set_line_acc :{0}".format(maxacc))
        # Acceleration is fixed in RAPID program
        self.acc = maxacc

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :param maxvel: 末端直线运动速度

            :return:
        """
        try:
            logger.info("set_line_vel :{0}".format(maxvel))
            self.client.SetSpeed(maxvel, self.acc)
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
        try:
            self.client.Movement("MoveJ",
                                 [math.degrees(joints[0]), math.degrees(joints[1]),
                                  math.degrees(joints[2]), math.degrees(joints[3]),
                                  math.degrees(joints[4]), math.degrees(joints[5])],
                                 [pos[0] * 1000, pos[1] * 1000, pos[2] * 1000],
                                 [ori[0], ori[1], ori[2], ori[3]],
                                 is_blocking=block)
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
        try:
            self.client.Movement("MoveL",
                                 [math.degrees(joints[0]), math.degrees(joints[1]),
                                  math.degrees(joints[2]), math.degrees(joints[3]),
                                  math.degrees(joints[4]), math.degrees(joints[5])],
                                 [pos[0] * 1000, pos[1] * 1000, pos[2] * 1000],
                                 [ori[0], ori[1], ori[2], ori[3]],
                                 is_blocking=block)
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
        self.check_event()
        try:
            pose = self.client.ForwardKinematics(math.degrees(joints[0]), math.degrees(joints[1]),
                                                 math.degrees(joints[2]), math.degrees(joints[3]),
                                                 math.degrees(joints[4]), math.degrees(joints[5]))
            position = pose[:3]
            quatornion = pose[3:]
            return {'joint': joints, 'pos': [p / 1000 for p in position], 'ori': quatornion}
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
        self.check_event()
        try:
            previews = self.client.GetCurrentJoints()[:6]
            configuration = self.client.GetCurrentPose()[7:11]
            target_joints = self.client.InverseKinematics(pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                                                          ori[0], ori[1], ori[2], ori[3],
                                                          previews=previews, configuration=configuration)
            target = [math.radians(joint) for joint in target_joints]
            if last_joints is not None:
                for i in range(len(joints)):
                    previews = joints[i] - last_joints[i]
                    offset = target[i] - joints[i]
                    if previews * offset < 0.0:
                        raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                         "Inverse_kin error")
            return {'joint': target, 'pos': pos, 'ori': ori}
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
            self.move_line(joints, pos, ori, block=False)
        elif move_type == "MoveJ":
            self.move_joint(joints, pos, ori, block=False, index=index)
        elif move_type == "MoveRotate":
            self.move_joint(joints, pos, ori, block=False, index=index)

    def stop(self):
        """
            结束示教运动

            :return:
        """
        self.stop_motion()

    def stop_motion(self):
        """
             停止示教运动

             :return
        """
        self.check_event()
        try:
            self.client.StopMotion()
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
        try:
            if self.client.GetMotionState():
                return RobotStatus.Running
            else:
                return RobotStatus.Stopped
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_ConnectFailed, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_ExecuteError, repr(err))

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
        return self.get_robot_state() == RobotStatus.Running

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
