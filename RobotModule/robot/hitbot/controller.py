# -*- coding: utf-8 -*-
# Thirdparty
import os
import platform
import ctypes
import time
import threading
import math
import numpy

# Location
from ..defines import *

# Utils
from Utils.unit import OrientationMethod
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('hitbot')

LPCSTR = ctypes.c_char_p
BYTE = ctypes.c_ubyte
DWORD = ctypes.c_ulong
WORD = ctypes.c_ushort
SHORT = ctypes.c_short
BOOL = ctypes.c_bool
INT = ctypes.c_int
UINT = ctypes.c_uint
POINTER = ctypes.c_void_p
FLOAT = ctypes.c_float
LONG = ctypes.c_long
INT32_T = ctypes.c_int32
INT16_T = ctypes.c_int16
DOUBLE = ctypes.c_double

sysstr = platform.system()
if sysstr == "Windows":
    DHITBOT = ctypes.CDLL(os.path.abspath(os.path.join(os.path.dirname(__file__),
                                                       'windows', 'libs',
                                                       'small_scara_interface.dll')))
else:
    DHITBOT = ctypes.CDLL(os.path.abspath(os.path.join(os.path.dirname(__file__),
                                                       'linux', 'libs',
                                                       'libsmall_scara_interface.so')))


# 2023.11.14 nyz add
class RobotInfo:
    zarm2442 = dict()
    zarm2442["axis_number"] = '4'
    zarm2442["axis_type"] = "['prismatic', 'revolute', 'revolute', 'revolute']"
    zarm2442["lower"] = '[-0.240, -90.0, -164.0, -1080.0]'
    zarm2442["upper"] = '[0.0005, 90.0, 164.0, 1080.0]'
    zarm2442["work_radius"] = '0.24'
    zarm2442["dh_table"] = {'link1': {'alpha': 0.0, 'a': 0.0, 'd': 0.0, 'theta': 0.0},
                            'link2': {'alpha': 0.0, 'a': 0.0, 'd': 0.0, 'theta': 0.0},
                            'link3': {'alpha': 0.0, 'a': 220.0, 'd': 0.0, 'theta': 0.0},
                            'link4': {'alpha': 0.0, 'a': 200.0, 'd': 0.0, 'theta': 0.0},
                            'joint1': {'lower': -240, 'upper': 0.0005, 'flip': 0, 'offset': 0.0, 'type': 'PRISMATIC'},
                            'joint2': {'lower': -90.0, 'upper': 90.0, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'},
                            'joint3': {'lower': -164.0, 'upper': 164.0, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'},
                            'joint4': {'lower': -1080.0, 'upper': 1080.0, 'flip': 0, 'offset': 0.0, 'type': 'REVOLUTE'}}


# /********************************************************************************************************************/
# /*********************************************      Hitbot Controller      ******************************************/
# /********************************************************************************************************************/
class Hitbot:
    JOINT_IDS = [1, 2, 3, 4]
    TORQUE_MAX = 20000
    TORQUE_MIN = 1000

    def __init__(self, config):
        # Config
        self.config = config
        self.address = dict()
        if 'address' in self.config.keys():
            self.address = self.config['address']
            if isinstance(self.config['address'], str):
                self.address = eval(self.config['address'])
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

        # Hitbot relatived
        self.card_number = 0
        if "card_number" in self.address.keys():
            self.card_number = int(self.address["card_number"])

        # Event Thread
        self.event_thread = None
        self.event_flag = False

        # Cache
        self.line_velocity = 70
        self.line_acceleration = 70
        self.joint_velocity = 70
        self.joint_acceleration = 70

        # Kinematic
        self.robot_detail = self.config["robot_detail"]
        robot_info = self.get_robot_info(self.robot_detail)
        self.joint_size = 4
        if "axis_number" in robot_info.keys():
            self.joint_size = int(robot_info["axis_number"])
        self.dh_table = None
        if "dh_table" in robot_info.keys():
            self.dh_table = robot_info["dh_table"]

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
        self.net_port_initial()
        time.sleep(1)

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if sysstr == "windows":
            self.close_server()
        return RobotErrorType.RobotError_SUCC

    def connect(self):
        """
            链接机械臂

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        start = time.monotonic()
        while True:
            time.sleep(0.1)
            if self.is_connect():
                break
            if time.monotonic() - start > 5:
                raise Exception("Net port intialization failed")

        for joint_id in self.JOINT_IDS:
            if not self.check_joint(joint_id, False):
                raise Exception("Joint configure error")

        generation = 1
        if "generation" in self.address.keys():
            generation = self.address["generation"]
        z_travel = 210
        if "z_travel" in self.address.keys():
            z_travel = self.address["z_travel"]
        logger.info("Initialize robot with generation={0}, z_travel={1}".format(generation, z_travel))
        result = self.initial(generation, z_travel)
        if result != 1:
            raise Exception("Initialize Robot failed")
        self.connected = True

    def disconnect(self):
        """
            断开机械臂链接

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if self.connected:
            self.connected = False
        else:
            logger.warn("Uninitialized or not login!!!")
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
        # 解锁机器人
        self.unlock_position()
        # 使能碰撞保护
        # for joint_id in self.JOINT_IDS:
        #     self.set_robot_joint_torque_value(joint_id,
        #                                       min((self.TORQUE_MAX - self.TORQUE_MIN) / 10 * (10 - collision),
        #                                           self.TORQUE_MIN))
        self.set_cooperation_fun_state(True)

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        if self.connected:
            self.emergency_stop()
        else:
            logger.warn("Uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def check_event(self):
        """
            检查机械臂是否发生异常事件
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise self.last_error
        if not self.connected:
            self.raise_error(RobotErrorType.RobotError_NoLink, 0, "Uninitialized or not login")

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
        if self.connected:
            if self.event_thread is not None:
                self.event_flag = False
                self.event_thread.join()
            self.event_thread = threading.Thread(target=self.robot_event_callback, args=(None,))
            self.event_thread.start()
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("Uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        error_message = {0: '轴发生复位，需要重新初始化',
                         1: '关节正常',
                         2: '传入参数超范围',
                         3: '未初始化',
                         4: '轴状态获取失败',
                         5: '发生碰撞',
                         6: '处于拖动模式',
                         7: '关节缺轴/失效',
                         8: '编码器错误',
                         9: '电机堵转/过电流保护',
                         10: '过压保护',
                         11: '手臂收到 PC 发送的错误数据',
                         12: '手臂主控与驱动通讯异常',
                         21: 'MOS ntc 开路',
                         22: 'MOS ntc 短路',
                         23: '电机 ntc 开路',
                         24: '电机 ntc 短路',
                         25: 'MOS ntc 温度过高',
                         26: 'MOS ntc 温度过低',
                         27: '电机 ntc 温度过高',
                         28: '电机 ntc 温度过低'
                         }
        error_state = [0, 2, 3, 4, 5, 7, 8, 9, 10, 11, 12, 21, 22, 23, 24, 25, 26, 27, 28]
        self.event_flag = True
        while self.event_flag:
            callback_event = None
            for joint_id in self.JOINT_IDS:
                state = self.get_joint_state(joint_id)
                if state in error_state:
                    callback_event = {
                        'type': "error",
                        'code': state,
                        'content': "Joint num %s raise an error: %s" % (joint_id, error_message[state])
                    }
            time.sleep(0.5)
            if callback_event is not None:
                # 外部回调
                if callable(self.callback):
                    self.callback(callback_event)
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
        if io_value != 0 and io_value != 1:
            raise Exception("The io_value is wrong.")

        io_type, io, no = io_name.split("_")
        if "EndTool" in io_type or "ControlBox" in io_type:
            self.set_digital_out(int(no), io_value)
            time.sleep(1)
            value = self.get_digital_out(int(no))
        elif "Extend" in io_type:
            raise Exception("Extend IO type is not supported by aubo.")
        else:
            raise Exception("The IO type is wrong.")
        if int(value) != io_value:
            raise Exception("set_io_status is error.")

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
        if self.connected:
            self.joint_acceleration = maxacc
        else:
            logger.warn("Uninitialized or not login!!!")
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
        if self.connected:
            self.joint_velocity = maxvel
        else:
            logger.warn("Uninitialized or not login!!!")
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
        if self.connected:
            self.line_acceleration = maxacc
        else:
            logger.warn("Uninitialized or not login!!!")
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
        if self.connected:
            self.line_velocity = maxvel
        else:
            logger.warn("Uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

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
        self.check_event()
        if self.connected:
            self.new_set_acc(self.joint_acceleration, self.joint_acceleration,
                             self.joint_acceleration, self.joint_acceleration)
            hand_type = 1
            if joints[2] <= 0.0:
                hand_type = 0

            waypoint = self.forward_kin(joints)
            matrix = OrientationMethod.quaternion_matrix(waypoint["ori"])
            euler = OrientationMethod.euler_from_matrix(matrix)
            self.new_movej_xyz_lr(waypoint["pos"][0] * 1000, waypoint["pos"][1] * 1000, waypoint["pos"][2] * 1000,
                                  euler[2], self.joint_velocity, 0.4, hand_type)
            if block:
                while True:
                    if self.is_robot_goto_target(waypoint["pos"][0] * 1000, waypoint["pos"][1] * 1000,
                                                 waypoint["pos"][2] * 1000, euler[2]):
                        break
                    time.sleep(0.1)
        else:
            logger.warn("Uninitialized or not login!!!")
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
        if self.connected:
            self.new_set_acc(self.line_acceleration, self.line_acceleration,
                             self.line_acceleration, self.line_acceleration)
            matrix = OrientationMethod.quaternion_matrix(ori)
            euler = OrientationMethod.euler_from_matrix(matrix)
            self.movel_xyz(pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                           euler[2], self.line_velocity)
            if block:
                while True:
                    if self.is_robot_goto_target(pos[0] * 1000, pos[1] * 1000, pos[2] * 1000, euler[2]):
                        break
                    time.sleep(0.1)
        else:
            logger.warn("Uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    @staticmethod
    def dh_trans(alpha, a, d, theta):
        """
            Return DH matrix base DH params (alpha, a, d, theta)

            :param alpha: Link twist.
            :param a: Link length(x).
            :param d: Link offset(z).
            :param theta: Joint angle.

            :return: DH matrix
        """
        stheta = math.sin(theta)
        ctheta = math.cos(theta)
        salpha = math.sin(alpha)
        calpha = math.cos(alpha)
        # # standard DH model
        # matrix = numpy.array([[ctheta, -stheta * calpha, stheta * salpha, a * ctheta],
        #                       [stheta, ctheta * calpha, -ctheta * salpha, a * stheta],
        #                       [0.0, salpha, calpha, d],
        #                       [0.0, 0.0, 0.0, 1]])
        # modified DH model
        matrix = numpy.array([[ctheta, -stheta, 0.0, a],
                              [stheta * calpha, ctheta * calpha, -salpha, -salpha * d],
                              [stheta * salpha, ctheta * salpha, calpha, calpha * d],
                              [0.0, 0.0, 0.0, 1]])
        return matrix

    @staticmethod
    def adjust(r):
        ar = r
        if ar > math.pi:
            ar -= math.pi * 2
        if ar < -math.pi:
            ar += math.pi * 2
        return ar

    def forward_kin(self, joints):
        """
            正解

            :prams joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        _joints = [joints[0] * 1000, math.degrees(joints[1]), math.degrees(joints[2]), math.degrees(joints[3])]
        # Check limit
        for i in range(self.joint_size):
            if self.dh_table["joint%s" % (i + 1)]["lower"] > _joints[i] \
                    or _joints[i] > self.dh_table["joint%s" % (i + 1)]["upper"]:
                raise Exception("Joint %s out of range" % (i + 1))

        # Calc base rotation matrix
        rotation = numpy.identity(4)
        for i in range(self.joint_size):
            joint_cnt = i + 1
            offset = self.dh_table["joint%s" % joint_cnt]["offset"]
            flip = self.dh_table["joint%s" % joint_cnt]["flip"]
            jtype = str(self.dh_table["joint%s" % joint_cnt]["type"]).upper()
            delta = (_joints[i] + offset) * -1 if flip else _joints[i] + offset
            if jtype == 'PRISMATIC':
                theta = math.radians(self.dh_table["link%s" % joint_cnt]["theta"])
                alpha = math.radians(self.dh_table["link%s" % joint_cnt]["alpha"])
                d = self.dh_table["link%s" % joint_cnt]["d"] + delta
                a = self.dh_table["link%s" % joint_cnt]["a"]
            elif jtype == 'REVOLUTE' or jtype == 'CONTINUOUS':
                theta = math.radians(self.dh_table["link%s" % joint_cnt]["theta"] + delta)
                alpha = math.radians(self.dh_table["link%s" % joint_cnt]["alpha"])
                d = self.dh_table["link%s" % joint_cnt]["d"]
                a = self.dh_table["link%s" % joint_cnt]["a"]
            else:
                raise Exception("Illegal joint type %s" % jtype)
            matrix = self.dh_trans(alpha, a, d, theta)
            rotation = numpy.dot(rotation, matrix)

        # Transfrom to pose
        pos = [rotation[0, 3] / 1000, rotation[1, 3] / 1000, rotation[2, 3] / 1000]
        ori = OrientationMethod.quaternion_from_matrix(rotation)
        return {'joint': joints, 'pos': pos, 'ori': ori}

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
        if len(joints) != self.joint_size:
            self.raise_error(RobotErrorType.RobotError_ERROR_ARGS, 0, "Illegal joints size")
        previews = [joints[0] * 1000, math.degrees(joints[1]), math.degrees(joints[2]), math.degrees(joints[3])]
        # Solutions
        solutions = list()
        # Transfrom to offset rotation matrix
        rotation = numpy.array(OrientationMethod.quaternion_matrix(ori))
        rotation[0, 3] = pos[0] * 1000
        rotation[1, 3] = pos[1] * 1000
        rotation[2, 3] = pos[2] * 1000

        _nx = rotation[0][0]
        _ny = rotation[1][0]

        a2 = self.dh_table["link2"]["a"]
        a3 = self.dh_table["link3"]["a"]
        a4 = self.dh_table["link4"]["a"]

        d1 = self.dh_table["link1"]["d"]
        d2 = self.dh_table["link2"]["d"]
        d3 = self.dh_table["link3"]["d"]
        d4 = self.dh_table["link4"]["d"]

        # th2 = math.radians(self.dh_table["link2"]["theta"])
        th3 = math.radians(self.dh_table["link3"]["theta"])
        th4 = math.radians(self.dh_table["link4"]["theta"])

        _px = rotation[0][3]
        _py = rotation[1][3]
        pz = rotation[2][3]

        nx = _nx
        ny = _ny
        px = _px - a2
        py = _py

        c2 = (math.pow(px, 2) + math.pow(py, 2) - math.pow(a3, 2) - math.pow(a4, 2)) / (2 * a3 * a4)
        c2_r = 1.0 - math.pow(c2, 2)
        if c2_r < 0.0:
            if c2_r > 0.0000001:
                # temp = 0.0
                pass
            else:
                raise self.raise_error(RobotErrorType.RobotError_ERROR_ARGS, 0,
                                       "Pos(%s), Ori(%s) don't have any solutions" % (pos, ori))
        s2_values = [math.sqrt(1 - math.pow(c2, 2)), -math.sqrt(1 - math.pow(c2, 2))]
        for s2 in s2_values:
            m = math.atan2(py, px)
            n = math.atan2(a4 * s2, a3 + a4 * c2)
            joint2 = m - n
            joint3 = math.atan2(s2, c2) - th3
            joint1 = pz - d1 - d2 - d3 - d4
            joint4 = self.adjust(math.atan2(ny, nx) - joint2 - math.atan2(s2, c2) - th4)
            solutions.append([joint1, math.degrees(self.adjust(joint2)),
                              math.degrees(self.adjust(joint3)), math.degrees(joint4)])
            forward_cycle = joint4
            while True:
                forward_cycle += 2 * math.pi
                if forward_cycle > math.radians(self.dh_table["joint4"]["upper"]):
                    break
                solutions.append([joint1, math.degrees(self.adjust(joint2)),
                                  math.degrees(self.adjust(joint3)), math.degrees(forward_cycle)])
            reverse_cycle = joint4
            while True:
                reverse_cycle -= 2 * math.pi
                if reverse_cycle < math.radians(self.dh_table["joint4"]["lower"]):
                    break
                solutions.append([joint1, math.degrees(self.adjust(joint2)),
                                  math.degrees(self.adjust(joint3)), math.degrees(reverse_cycle)])
        # Select best solution
        best_solution = None
        distance = 0xFFFFFFFF
        for solution in solutions:
            # Range
            range_flag = True
            for i in range(self.joint_size):
                upper = self.dh_table["joint%s" % (i + 1)]["upper"]
                lower = self.dh_table["joint%s" % (i + 1)]["lower"]
                if solution[i] < lower or solution[i] > upper:
                    range_flag = False
                    break
            if not range_flag:
                continue

            # Calc distance
            if previews is not None:
                joint_dis = 0.0
                for i in range(self.joint_size):
                    joint_dis += abs(solution[i] - previews[i])
                if joint_dis < distance:
                    best_solution = solution
                    distance = joint_dis
            else:
                return solution
        # Check solution
        if best_solution is None:
            raise self.raise_error(RobotErrorType.RobotError_ERROR_ARGS, 0,
                                   "Pos(%s), Ori(%s) don't have any solutions" % (pos, ori))
        return {'joint': [best_solution[0] / 1000, math.radians(best_solution[1]),
                          math.radians(best_solution[2]), math.radians(best_solution[3])],
                'pos': pos, 'ori': ori}

    def move_stop(self):
        """
            停止机械臂运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        if self.connected:
            self.new_stop_move()
        else:
            logger.warn("Uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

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
            self.move_state = True
            self.move_line(joints, pos, ori, block=False)
        elif move_type == "MoveJ":
            self.move_state = True
            self.move_joint(joints, pos, ori, block=False)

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
        if self.connected:
            x, y, z, angle1, angle2, r, communicate_success, initial_finish, move_flag = self.get_scara_param()
            joints = [z / 1000, math.radians(angle1), math.radians(angle2), math.radians(r - angle1 - angle2)]
            rotation_matrix = OrientationMethod.euler_matrix(0.0, 0.0, r)
            ori = OrientationMethod.quaternion_from_matrix(rotation_matrix)
            return {'joint': joints, 'pos': [x / 1000, y / 1000, z / 1000], 'ori': ori}
        else:
            logger.warn("Uninitialized or not login!!!")
            return None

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

    def get_stepping_value(self, steps):
        """
            计算机械臂步进值

            :param steps: 步进距离

            :return 步进后的目标位置
        """
        # 获取当前位置
        current_waypoint = self.get_current_waypoint()
        if not self.coordinate:
            rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
            # 步进偏移
            rotation_matrix[0][3] = current_waypoint["pos"][0] + steps["pos"][0]
            rotation_matrix[1][3] = current_waypoint["pos"][1] + steps["pos"][1]
            rotation_matrix[2][3] = current_waypoint["pos"][2] + steps["pos"][2]
            step_matrix = OrientationMethod.quaternion_matrix(steps['ori'])
            rotation_matrix = numpy.dot(rotation_matrix, step_matrix)
            # 转换
            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        else:
            if self.coordinate['coord_type'] == RobotCoordType.Base_Coordinate:
                rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
                rotation_matrix[0][3] = current_waypoint["pos"][0]
                rotation_matrix[1][3] = current_waypoint["pos"][1]
                rotation_matrix[2][3] = current_waypoint["pos"][2]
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

    # ///////////////////////////////////////////////////////////
    # Hitbot base function declarations
    # ///////////////////////////////////////////////////////////
    @staticmethod
    def net_port_initial():
        """
            申请内存和初始化网络服务器

            调用其他 api 之前，需要先调用该函数，否则将导致程序崩溃，
            同一个 python 程序控制多台手臂时，每一个手臂对象都要调用改函数

            :return:
        """
        if sysstr == "Windows":
            net_port_initial = DHITBOT.net_port_initial
            net_port_initial.restype = INT
            return net_port_initial()
        else:
            net_port_initial = DHITBOT.net_port_initial
            net_port_initial.restype = INT
            return net_port_initial()

    @staticmethod
    def close_server():
        if sysstr == "Windows":
            robot_close_server = DHITBOT.robot_close_server
            return robot_close_server()
        else:
            raise Exception("'close_server' Unsupported in Linux system")

    def initial(self, generation, z_travel):
        """
            初始化机械臂的各项参数，机械臂进入工作状态

            机械臂在运动时调用该函数，会造成机械臂抖动
            返回 3 时，可以使用 joint_home 使关节强制回零

            :param generation: 400mm 臂展系列传入 1，320mm 臂展系列及其他臂展手臂传入 5
            :param z_travel: 上下关节有效行程（mm）

            :return:
                0：机械臂不在线
                1：初始化成功
                2：generation 参数错误
                3：机械臂当前位置不在限定范围，可以使用 joint_home使关节强制回零
                12：z_travel 传参错误
                101：传入参数 NOT A NUMBER
                105：存在某一个关节失效
                >= 10000，pid 自检异常
        """
        if sysstr == "Windows":
            robot_initial = DHITBOT.robot_initial
            robot_initial.argtypes = [INT, INT, FLOAT]
            robot_initial.restype = INT
            return robot_initial(self.card_number, generation, z_travel)
        else:
            initial = DHITBOT.initial
            initial.argtypes = [INT, INT, FLOAT]
            initial.restype = INT
            return initial(self.card_number, generation, z_travel)

    def get_scara_param(self):
        """
            更新 x，y，z 等成员变量

            机械臂不在线时，坐标参数无意义

            :return:
        """
        c_angle1 = ctypes.pointer(FLOAT(0))
        c_angle2 = ctypes.pointer(FLOAT(0))
        c_z = ctypes.pointer(FLOAT(0))
        c_r = ctypes.pointer(FLOAT(0))
        c_x = ctypes.pointer(FLOAT(0))
        c_y = ctypes.pointer(FLOAT(0))
        c_communicate_success = ctypes.pointer(BOOL(False))
        c_initial_finish = ctypes.pointer(BOOL(False))
        c_move_flag = ctypes.pointer(BOOL(False))

        if sysstr == "Windows":
            robot_get_scara_param = DHITBOT.robot_get_scara_param
            robot_get_scara_param.argtypes = [INT, POINTER, POINTER, POINTER, POINTER,
                                              POINTER, POINTER, POINTER, POINTER]
            robot_get_scara_param(self.card_number, c_x, c_y, c_z,
                                  c_angle1, c_angle2,
                                  c_r, c_communicate_success, c_initial_finish, c_move_flag)
        else:
            get_scara_param = DHITBOT.get_scara_param
            get_scara_param.argtypes = [INT, POINTER, POINTER, POINTER, POINTER,
                                        POINTER, POINTER, POINTER, POINTER]
            get_scara_param(self.card_number, c_x, c_y, c_z,
                            c_angle1, c_angle2,
                            c_r, c_communicate_success, c_initial_finish, c_move_flag)
        return c_x.contents.value, c_y.contents.value, c_z.contents.value, \
               c_angle1.contents.value, c_angle2.contents.value, \
               c_r.contents.value, c_communicate_success.contents.value, \
               c_initial_finish.contents.value, c_move_flag.contents.value

    def set_arm_length(self, l1, l2):
        """
            设置机械臂轴 1 和轴 2 长度(过时，不推荐使用)

            initial 函数中会按照设定机型自动设置该参数，如果臂长没有变化，无需重复调用

            :param l1: 轴 1 长度（mm）
            :param l2: 轴 2 长度（mm）

            :return:
        """
        if sysstr == "Windows":
            robot_set_arm_length = DHITBOT.robot_set_arm_length
            robot_set_arm_length.argtypes = [INT, FLOAT, FLOAT]
            robot_set_arm_length.restype = INT
            return robot_set_arm_length(self.card_number, l1, l2)
        else:
            raise Exception("'set_arm_length' Unsupported in Linux system")

    def unlock_position(self):
        """
            解锁机械臂，使机械臂可以接受运动指令

            一般初始化成功后立刻调用

            :return:
        """
        if sysstr == "Windows":
            robot_unlock_position = DHITBOT.robot_unlock_position
            robot_unlock_position.argtypes = [INT]
            robot_unlock_position.restype = INT
            return robot_unlock_position(self.card_number)
        else:
            unlock_position = DHITBOT.unlock_position
            unlock_position.argtypes = [INT]
            unlock_position.restype = INT
            return unlock_position(self.card_number)

    def is_connect(self):
        """
            查询机械臂是否在线

            :return:
        """
        if sysstr == "Windows":
            robot_is_connect = DHITBOT.robot_is_connect
            robot_is_connect.argtypes = [INT]
            robot_is_connect.restype = BOOL
            return robot_is_connect(self.card_number)
        else:
            is_connected = DHITBOT.is_connected
            is_connected.argtypes = [INT]
            is_connected.restype = BOOL
            return is_connected(self.card_number)

    def get_joint_state(self, joint_num):
        """
            获取机械臂关节状态

            :return:
                0：轴发生复位，需要重新初始化
                1：关节正常
                2：传入参数超范围
                3：未初始化
                4：轴状态获取失败
                5：发生碰撞;
                6：处于拖动模式
                7：关节缺轴/失效
                8：编码器错误
                9：电机堵转/过电流保护
                10：过压保护
                11：手臂收到 PC 发送的错误数据
                12：手臂主控与驱动通讯异常
                21： MOS ntc 开路
                22：MOS ntc 短路
                23：电机 ntc 开路
                24：电机 ntc 短路
                25：MOS ntc 温度过高
                26：MOS ntc 温度过低
                27：电机 ntc 温度过高
                28：电机 ntc 温度过低
        """
        if sysstr == "Windows":
            robot_get_joint_state = DHITBOT.robot_get_joint_state
            robot_get_joint_state.argtypes = [INT, INT]
            robot_get_joint_state.restype = INT
            return robot_get_joint_state(self.card_number, joint_num)
        else:
            get_joint_state = DHITBOT.get_joint_state
            get_joint_state.argtypes = [INT, INT]
            get_joint_state.restype = INT
            return get_joint_state(self.card_number, joint_num)

    def set_drag_teach(self, enable):
        """
            设定拖动示教功能是否开启

            仅协作机型支持开启此功能
            拖动示教功能开启后，1632,2140 系列轴 3 不支持拖动示教，需要通过调用运动函数控制轴 3；
            1832,2442 系列轴 3 支持示教，4160 系列暂不支持拖动示教功能

            :param enable: True 开启，False 关闭

            :return:
        """
        if sysstr == "Windows":
            robot_set_drag_teach = DHITBOT.robot_set_drag_teach
            robot_set_drag_teach.argtypes = [INT, BOOL]
            robot_set_drag_teach.restype = BOOL
            return robot_set_drag_teach(self.card_number, enable)
        else:
            set_drag_teach = DHITBOT.set_drag_teach
            set_drag_teach.argtypes = [INT, BOOL]
            set_drag_teach.restype = BOOL
            return set_drag_teach(self.card_number, enable)

    def get_drag_teach(self):
        """
            查询是否处于拖动示教状态

            :return:
        """
        if sysstr == "Windows":
            robot_get_drag_teach = DHITBOT.robot_get_drag_teach
            robot_get_drag_teach.argtypes = [INT]
            robot_get_drag_teach.restype = BOOL
            return robot_get_drag_teach(self.card_number)
        else:
            get_drag_teach = DHITBOT.get_drag_teach
            get_drag_teach.argtypes = [INT]
            get_drag_teach.restype = BOOL
            return get_drag_teach(self.card_number)

    def set_cooperation_fun_state(self, enable):
        """
            设定协作功能是否开启，开启后机械臂遇到障碍物会停止运动，并上报此状态

            仅协作机型支持开启此功能

            :param enable: True 开启，False 关闭

            :return:
        """
        if sysstr == "Windows":
            robot_set_cooperation_fun_state = DHITBOT.robot_set_cooperation_fun_state
            robot_set_cooperation_fun_state.argtypes = [INT, BOOL]
            robot_set_cooperation_fun_state.restype = BOOL
            return robot_set_cooperation_fun_state(self.card_number, enable)
        else:
            set_cooperation_fun_state = DHITBOT.set_cooperation_fun_state
            set_cooperation_fun_state.argtypes = [INT, BOOL]
            set_cooperation_fun_state.restype = BOOL
            return set_cooperation_fun_state(self.card_number, enable)

    def get_cooperation_fun_state(self):
        """
            查询机械臂是否开启协作功能

            :return:
        """
        if sysstr == "Windows":
            robot_get_cooperation_fun_state = DHITBOT.robot_get_cooperation_fun_state
            robot_get_cooperation_fun_state.argtypes = [INT]
            robot_get_cooperation_fun_state.restype = BOOL
            return robot_get_cooperation_fun_state(self.card_number)
        else:
            get_cooperation_fun_state = DHITBOT.get_cooperation_fun_state
            get_cooperation_fun_state.argtypes = [INT]
            get_cooperation_fun_state.restype = BOOL
            return get_cooperation_fun_state(self.card_number)

    def is_collision(self):
        """
            查询机械臂是否发生碰撞

            :return:
        """
        if sysstr == "Windows":
            robot_is_collision = DHITBOT.robot_is_collision
            robot_is_collision.argtypes = [INT]
            robot_is_collision.restype = BOOL
            return robot_is_collision(self.card_number)
        else:
            is_collision = DHITBOT.is_collision
            is_collision.argtypes = [INT]
            is_collision.restype = BOOL
            return is_collision(self.card_number)

    def stop_move(self):
        """
            立即结束当前正在执行的指令(过时，不推荐使用)

            :return:
        """
        if sysstr == "Windows":
            robot_stop_move = DHITBOT.robot_stop_move
            robot_stop_move.argtypes = [INT]
            return robot_stop_move(self.card_number)
        else:
            stop_move = DHITBOT.stop_move
            stop_move.argtypes = [INT]
            return stop_move(self.card_number)

    def joint_home(self, joint_num):
        """
            使轴回到零位

            :param joint_num: 轴号

            :return:
                0：未连接
                1：调用成功
                2：传入参数错误
                3：机械臂正在初始
        """
        if sysstr == "Windows":
            robot_joint_home = DHITBOT.robot_joint_home
            robot_joint_home.argtypes = [INT, INT]
            robot_joint_home.restype = INT
            return robot_joint_home(self.card_number, joint_num)
        else:
            joint_home = DHITBOT.joint_home
            joint_home.argtypes = [INT, INT]
            joint_home.restype = INT
            return joint_home(self.card_number, joint_num)

    def movel_xyz(self, goal_x, goal_y, goal_z, goal_r, speed):
        """
            以 movel 的运动方式到达目标点

            move_flag 等于 False 时，进行首次调用，返回 1 后，可以重复调用该函数设定新的目标点位
            距离当前目标点有一定距离时，再次设定新的目标，机械臂将以一定的速度通过当前目标点，而后去往新的目标点

            :param goal_x: 目标点 x 坐标（mm）
            :param goal_y: 目标点 y 坐标（mm）
            :param goal_z: 目标点 z 坐标（mm）
            :param goal_r: 目标点 r 坐标（deg）
            :param speed: xyz 点的线速度（mm/s）或轴 4 的旋转角速度（deg/s）

            :return:
                0：正在执行其他指令，本次指令无效
                1：本次指令生效，机械臂开始运动
                2：设置速度小于等于零
                3：未初始化
                4：过程点无法到达
                6：伺服未开启
                7：存在中间过程点无法以机械臂当前姿态（手系）达到
                11：手机端在控制
                99：急停中
                101：传入参数 NOT A NUMBER
                102：发生碰撞，本次指令无效
                103：轴发生复位，需要重新初始化，本次指令无效
        """
        if sysstr == "Windows":
            robot_movel_xyz = DHITBOT.robot_movel_xyz
            robot_movel_xyz.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_movel_xyz.restype = INT
            return robot_movel_xyz(self.card_number, goal_x, goal_y, goal_z, goal_r, speed)
        else:
            movel_xyz = DHITBOT.movel_xyz
            movel_xyz.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            movel_xyz.restype = INT
            return movel_xyz(self.card_number, goal_x, goal_y, goal_z, goal_r, speed)

    def movej_xyz(self, goal_x, goal_y, goal_z, goal_r, speed, roughly):
        """
            以 movej 的运动方式到达目标点(过时，推荐使用 new_movej_xyz_lr)

            move_flag 等于 False 时，进行首次调用，返回 1 后，可以重复调用该函数设定新的目标点位
            距离当前目标点有一定距离时，并且当前目标点 roughly大于 0，再次设定新的目标，
            机械臂将以一定的速度在当前目标点附近通过，而后去往新的目标点

            :param goal_x: 目标点 x 坐标（mm）
            :param goal_y: 目标点 y 坐标（mm）
            :param goal_z: 目标点 z 坐标（mm）
            :param goal_r: 目标点 r 坐标（deg）
            :param speed: xyz 点的线速度（mm/s）或轴 4 的旋转角速度（deg/s）
            :param roughly: 0 先运动到前目标点，并且在当前目标点的速度等于 0，而后在去往新的目标点，
                1 在有新目标点时，将在当前目标点附近以最大速度通过，此参数取值范围 0 到 1，越大通过速度越快，但是通过点距离当前目标点越远

            :return:
                0：正在执行其他指令，本次指令无效
                1：本次指令生效，机械臂开始运动
                2：设置速度小于等于零
                3：未初始化
                4：目标点无法到达
                6：伺服未开启
                11：手机端在控制
                101：传入参数 NOT A NUMBER
                102：发生碰撞，本次指令无效
                103：轴发生复位，需要重新初始化，本次指令无效
        """
        if sysstr == "Windows":
            robot_movej_xyz = DHITBOT.robot_movej_xyz
            robot_movej_xyz.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_movej_xyz.restype = INT
            return robot_movej_xyz(self.card_number, goal_x, goal_y, goal_z, goal_r, speed, roughly)
        else:
            movej_xyz = DHITBOT.movej_xyz
            movej_xyz.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            movej_xyz.restype = INT
            return movej_xyz(self.card_number, goal_x, goal_y, goal_z, goal_r, speed, roughly)

    def movej_angle(self, goal_angle1, goal_angle2, goal_z, goal_r, speed, roughly):
        """
            以 movej 的运动方式到达目标点(过时，推荐使用 new_movej_xyz_lr)

            move_flag 等于 False 时，进行首次调用，返回 1 后，可以重复调用该函数设定新的目标点位
            距离当前目标点有一定距离时，并且当前目标点 roughly大于 0，再次设定新的目标，
            机械臂将以一定的速度在当前目标点附近通过，而后去往新的目标点

            :param goal_angle1: 目标点轴 1 角度坐标（deg）
            :param goal_angle2: 目标点轴 2 角度坐标（deg）
            :param goal_z: 目标点 z 坐标（mm）
            :param goal_r: 目标点 r 坐标（deg）
            :param speed: xyz 点的线速度（mm/s）或轴 4 的旋转角速度（deg/s）
            :param roughly: 0 先运动到前目标点，并且在当前目标点的速度等于 0，而后在去往新的目标点，
                1 在有新目标点时，将在当前目标点附近以最大速度通过，此参数取值范围 0 到 1，越大通过速度越快，但是通过点距离当前目标点越远

            :return:
                0：正在执行其他指令，本次指令无效
                1：本次指令生效，机械臂开始运动
                2：设置速度小于等于零
                3：未初始化
                4：目标点无法到达
                6：伺服未开启
                11：手机端在控制
                101：传入参数 NOT A NUMBER
                102：发生碰撞，本次指令无效
                103：轴发生复位，需要重新初始化，本次指令无效
        """
        if sysstr == "Windows":
            robot_movej_angle = DHITBOT.robot_movej_angle
            robot_movej_angle.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_movej_angle.restype = INT
            return robot_movej_angle(self.card_number, goal_angle1, goal_angle2, goal_z, goal_r, speed, roughly)
        else:
            movej_angle = DHITBOT.movej_angle
            movej_angle.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            movej_angle.restype = INT
            return movej_angle(self.card_number, goal_angle1, goal_angle2, goal_z, goal_r, speed, roughly)

    def change_attitude(self, speed):
        """
            切换手系

            :param speed: 线速度（mm/s）

            :return:
        """
        if sysstr == "Windows":
            robot_change_attitude = DHITBOT.robot_change_attitude
            robot_change_attitude.argtypes = [INT, FLOAT]
            robot_change_attitude.restype = INT
            return robot_change_attitude(self.card_number, speed)
        else:
            change_attitude = DHITBOT.change_attitude
            change_attitude.argtypes = [INT, FLOAT]
            change_attitude.restype = INT
            return change_attitude(self.card_number, speed)

    def movel_xyz_by_offset(self, x_offset, y_offset, z_offset, r_offset, speed):
        """
            以 movel 的运动方式在指定方向上移动指定距离(过时，不推荐使用)

            move_flag 等于 False 时，进行首次调用，返回 1 后，可以重复调用该函数设定新的目标点位
            距离当前目标点有一定距离时，再次设定新的目标，机械臂将以一定的速度通过当前目标点，而后去往新的目标点

            :param x_offset: 目标点 x 坐标（mm）
            :param y_offset: 目标点 y 坐标（mm）
            :param z_offset: 目标点 z 坐标（mm）
            :param r_offset: 目标点 r 坐标（deg）
            :param speed: xyz 点的线速度（mm/s）或轴 4 的旋转角速度（deg/s）

            :return:
                0：正在执行其他指令，本次指令无效
                1：本次指令生效，机械臂开始运动
                2：设置速度小于等于零
                3：未初始化
                4：过程点无法到达
                6：伺服未开启
                7：存在中间过程点无法以机械臂当前姿态（手系）达到
                11：手机端在控制
                99：急停中
                101：传入参数 NOT A NUMBER
                102：发生碰撞，本次指令无效
                103：轴发生复位，需要重新初始化，本次指令无效
        """
        if sysstr == "Windows":
            robot_movel_xyz_by_offset = DHITBOT.robot_movel_xyz_by_offset
            robot_movel_xyz_by_offset.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_movel_xyz_by_offset.restype = INT
            return robot_movel_xyz_by_offset(self.card_number, x_offset, y_offset, z_offset, r_offset, speed)
        else:
            raise Exception("'movel_xyz_by_offset' Unsupported in Linux system")

    def wait_stop(self):
        """
            用于判断运动是否结束

            wait_stop 属于开环控制，函数返回以后不代表手臂一定处于静止状态，在关键点位需要搭配 is_robot_goto_target 使用，
            此时 is_robot_goto_target 需要做超时处理，一般超时时间 3s 即可
            阻塞函数，运动数据下发完成后返回

            :return:
                true：正常停止
                false：存在某些异常使 wait_stop 超时,此时应停止手臂作业流程
        """
        if sysstr == "Windows":
            robot_wait_stop = DHITBOT.robot_wait_stop
            robot_wait_stop.argtypes = [INT]
            robot_wait_stop.restype = BOOL
            return robot_wait_stop(self.card_number)
        else:
            wait_stop = DHITBOT.wait_stop
            wait_stop.argtypes = [INT]
            wait_stop.restype = BOOL
            return wait_stop(self.card_number)

    def pause_move(self):
        """
            暂停机械臂的运动

            函数返回后，经过一定延时（几百毫秒），机械臂停止运动

            :return:
                默认返回 1
        """
        if sysstr == "Windows":
            robot_pause_move = DHITBOT.robot_pause_move
            robot_pause_move.argtypes = [INT]
            robot_pause_move.restype = INT
            return robot_pause_move(self.card_number)
        else:
            pause_move = DHITBOT.pause_move
            pause_move.argtypes = [INT]
            pause_move.restype = INT
            return pause_move(self.card_number)

    def resume_move(self):
        """
            恢复机械臂的运动

            :return:
                默认返回 1
        """
        if sysstr == "Windows":
            robot_resume_move = DHITBOT.robot_resume_move
            robot_resume_move.argtypes = [INT]
            robot_resume_move.restype = INT
            return robot_resume_move(self.card_number)
        else:
            resume_move = DHITBOT.resume_move
            resume_move.argtypes = [INT]
            resume_move.restype = INT
            return resume_move(self.card_number)

    def is_stop(self):
        """
            非阻塞，查询手臂是否停止运动

            :return:
        """
        if sysstr == "Windows":
            robot_is_stop = DHITBOT.robot_is_stop
            robot_is_stop.argtypes = [INT]
            robot_is_stop.restype = INT
            return robot_is_stop(self.card_number)
        else:
            raise Exception("'is_stop' Unsupported in Linux system")

    def set_digital_out(self, io_number, io_value):
        """
            设定 io 输出点状态

            :param io_number: io 输出点编号
            :param io_value: 设定值

            :return:
                0：io_number 参数错误
                1：设置成功
                3：未初始化
        """
        if sysstr == "Windows":
            robot_set_digital_io_out = DHITBOT.robot_set_digital_io_out
            robot_set_digital_io_out.argtypes = [INT, INT, INT]
            robot_set_digital_io_out.restype = INT
            return robot_set_digital_io_out(self.card_number, io_number, io_value)
        else:
            set_digital_out = DHITBOT.set_digital_out
            set_digital_out.argtypes = [INT, INT, INT]
            set_digital_out.restype = INT
            return set_digital_out(self.card_number, io_number, io_value)

    def get_digital_out(self, io_number):
        """
            获取 io 输出点状态

            :param io_number: io 输出点编号

            :return:
                -1：io_number 参数错误
                0：io 口输出状态为断开
                1：io 口输出状态为导通
                3：未初始化
        """
        if sysstr == "Windows":
            robot_get_digital_io_out = DHITBOT.robot_get_digital_io_out
            robot_get_digital_io_out.argtypes = [INT, INT]
            robot_get_digital_io_out.restype = INT
            return robot_get_digital_io_out(self.card_number, io_number)
        else:
            get_digital_out = DHITBOT.get_digital_out
            get_digital_out.argtypes = [INT, INT]
            get_digital_out.restype = INT
            return get_digital_out(self.card_number, io_number)

    def get_digital_in(self, io_number):
        """
            获取 io 输入点状态

            :param io_number: io 输入点编号

            :return:
                -1：io_number 参数错误
                0：io 输入点没有被触发
                1：io 输入点被触发
                3：未初始化
        """
        if sysstr == "Windows":
            robot_get_digital_io_in = DHITBOT.robot_get_digital_io_in
            robot_get_digital_io_in.argtypes = [INT, INT]
            robot_get_digital_io_in.restype = INT
            return robot_get_digital_io_in(self.card_number, io_number)
        else:
            get_digital_in = DHITBOT.get_digital_in
            get_digital_in.argtypes = [INT, INT]
            get_digital_in.restype = INT
            return get_digital_in(self.card_number, io_number)

    def set_efg_state(self, efg_type, efg_distance):
        """
            设定电动夹爪状态

            :param efg_type: 8 EFG-8，20 EFG-20
            :param efg_distance:
                Type==8：
                    0 张开
                    1 闭合
                Type==20：实际行程（mm）

            :return:
                -1：控制参数发生变化
                0：type 参数错误
                1：设置成功
                3：未初始化;
        """
        if sysstr == "Windows":
            robot_set_efg_state = DHITBOT.robot_set_efg_state
            robot_set_efg_state.argtypes = [INT, INT, FLOAT]
            robot_set_efg_state.restype = INT
            return robot_set_efg_state(self.card_number, efg_type, efg_distance)
        else:
            set_efg_state = DHITBOT.set_efg_state
            set_efg_state.argtypes = [INT, INT, FLOAT]
            set_efg_state.restype = INT
            return set_efg_state(self.card_number, efg_type, efg_distance)

    def get_efg_state(self):
        """
            获取电动夹爪状态

            返回 1，更新成员变量中的 efg_type 和 efg_distance
            1632 机型不支持在运动过程中调用

            :return:
                1：成功
                3：失败，未初始化;
        """
        c_efg_type = ctypes.pointer(INT(0))
        c_efg_distance = ctypes.pointer(FLOAT(0))

        if sysstr == "Windows":
            get_efg_state = DHITBOT.get_efg_state
            get_efg_state.argtypes = [INT, POINTER, POINTER]
            ret = get_efg_state(self.card_number, c_efg_type, c_efg_distance)
        else:
            get_efg_state = DHITBOT.get_efg_state
            get_efg_state.argtypes = [INT, POINTER, POINTER]
            ret = get_efg_state(self.card_number, c_efg_type, c_efg_distance)

        return ret, c_efg_type.contents.value, c_efg_distance.contents.value

    def movej_xyz_lr(self, goal_x, goal_y, goal_z, goal_r, speed, roughly, lr):
        """
            以 movej 的运动方式，并以指定手系达目标点(过时，推荐使用 new_movej_xyz_lr)

            move_flag 等于 false 时，进行首次调用，返回 1 后，可以重复调用该函数设定新的目标点位
            距离当前目标点有一定距离时，并且当前目标点 roughly大于 0，
            再次设定新的目标，机械臂将以一定的速度在当前目标点附近通过，而后去往新的目标点。

            :param goal_x: 目标点 x 坐标（mm）
            :param goal_y: 目标点 y 坐标（mm）
            :param goal_z: 目标点 z 坐标（mm）
            :param goal_r: 目标点 r 坐标（deg）
            :param speed: xyz 点的线速度（mm/s）或轴 4 的旋转角速度（deg/s）
            :param roughly: 0 先运动到前目标点，并且在当前目标点的速度等于 0，而后在去往新的目标点，
                1 在有新目标点时，将在当前目标点附近以最大速度通过，此参数取值范围 0 到 1，越大通过速度越快，但是通过点距离当前目标点越远。
            :param lr: 1 右手系，-1 左手洗，angle2>0 右手系，否则为左手系

            :return:
                0：正在执行其他指令，本次指令无效
                1：本次指令生效，机械臂开始运动
                2：设置速度小于等于零
                3：未初始化
                4：过程点无法到达
                6：伺服未开启
                7：存在中间过程点无法以机械臂当前姿态（手系）达到
                11：手机端在控制
                99：急停中
                101：传入参数 NOT A NUMBER
                102：发生碰撞，本次指令无效
                103：轴发生复位，需要重新初始化，本次指令无效
        """
        if sysstr == "Windows":
            robot_movej_xyz_lr = DHITBOT.robot_movej_xyz_lr
            robot_movej_xyz_lr.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, INT]
            robot_movej_xyz_lr.restype = INT
            return robot_movej_xyz_lr(self.card_number, goal_x, goal_y, goal_z, goal_r, speed, roughly, lr)
        else:
            movej_xyz_lr = DHITBOT.movej_xyz_lr
            movej_xyz_lr.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, INT]
            movej_xyz_lr.restype = INT
            return movej_xyz_lr(self.card_number, goal_x, goal_y, goal_z, goal_r, speed, roughly, lr)

    def new_movej_xyz_lr(self, goal_x, goal_y, goal_z, goal_r, speed, roughly, lr):
        """
            以 movej 的运动方式，并以指定手系达目标点

            move_flag 等于 false 时，进行首次调用，返回 1 后，可以重复调用该函数设定新的目标点位
            距离当前目标点有一定距离时，并且当前目标点 roughly大于 0，
            再次设定新的目标，机械臂将以一定的速度在当前目标点附近通过，而后去往新的目标点。

            :param goal_x: 目标点 x 坐标（mm）
            :param goal_y: 目标点 y 坐标（mm）
            :param goal_z: 目标点 z 坐标（mm）
            :param goal_r: 目标点 r 坐标（deg）
            :param speed: xyz 点的线速度（mm/s）或轴 4 的旋转角速度（deg/s）
            :param roughly: 0 先运动到前目标点，并且在当前目标点的速度等于 0，而后在去往新的目标点，
                1 在有新目标点时，将在当前目标点附近以最大速度通过，此参数取值范围 0 到 1，越大通过速度越快，但是通过点距离当前目标点越远。
            :param lr: 1 右手系，-1 左手洗，angle2>0 右手系，否则为左手系

            :return:
                0：正在执行其他指令，本次指令无效
                1：本次指令生效，机械臂开始运动
                2：设置速度小于等于零
                3：未初始化
                4：过程点无法到达
                6：伺服未开启
                7：存在中间过程点无法以机械臂当前姿态（手系）达到
                11：手机端在控制
                99：急停中
                101：传入参数 NOT A NUMBER
                102：发生碰撞，本次指令无效
                103：轴发生复位，需要重新初始化，本次指令无效
        """
        if sysstr == "Windows":
            robot_new_movej_xyz_lr = DHITBOT.robot_new_movej_xyz_lr
            robot_new_movej_xyz_lr.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, INT]
            robot_new_movej_xyz_lr.restype = INT
            return robot_new_movej_xyz_lr(self.card_number, goal_x, goal_y, goal_z, goal_r, speed, roughly, lr)
        else:
            new_movej_xyz_lr = DHITBOT.new_movej_xyz_lr
            new_movej_xyz_lr.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, INT]
            new_movej_xyz_lr.restype = INT
            return new_movej_xyz_lr(self.card_number, goal_x, goal_y, goal_z, goal_r, speed, roughly, lr)

    def new_set_acc(self, j1_max_acc, j2_max_acc, j3_max_acc, j4_max_acc):
        """
            设定 new_movej_xyz_lr 运动模型的关节加速度百分比
            无，范围>=30,<=220

            :param j1_max_acc: 关节 1 加速度百分比
            :param j2_max_acc: 关节 2 加速度百分比
            :param j3_max_acc: 关节 3 加速度百分比
            :param j4_max_acc: 关节 4 加速度百分比

            :return:
                 1：默认返回 1
        """
        if sysstr == "Windows":
            robot_new_set_acc = DHITBOT.robot_new_set_acc
            robot_new_set_acc.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_new_set_acc.restype = INT
            return robot_new_set_acc(self.card_number, j1_max_acc, j2_max_acc, j3_max_acc, j4_max_acc)
        else:
            new_set_acc = DHITBOT.new_set_acc
            new_set_acc.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT]
            new_set_acc.restype = INT
            return new_set_acc(self.card_number, j1_max_acc, j2_max_acc, j3_max_acc, j4_max_acc)

    def j5_motor_zero(self):
        """
            1 搭配步进电机扩展模块使用，调用后会将当前位置作为零位
            2 搭配第五轴使用时，无效

            :return:
                 0：手臂未连接
                 1：设定成功
                 3：手臂未初始化
                 4：不支持该功能
        """
        if sysstr == "Windows":
            robot_j5_motor_zero = DHITBOT.robot_j5_motor_zero
            robot_j5_motor_zero.argtypes = [INT]
            robot_j5_motor_zero.restype = INT
            return robot_j5_motor_zero(self.card_number)
        else:
            j5_motor_zero = DHITBOT.j5_motor_zero
            j5_motor_zero.argtypes = [INT]
            j5_motor_zero.restype = INT
            return j5_motor_zero(self.card_number)

    def set_j5_motor_pos(self, deg, speed):
        """
            搭配步进电机扩展模块使用，设定步进电机的目前位置，范围限制正负 1000 圈
            搭配第五轴使用时，范围正负 150 度

            手臂本体四个关节在运动时，禁止调用此接口

            :param deg: 目标角度 单位 deg
            :param speed: 平均速度 单位 deg/s

            :return:
                0：其他运动函数调用中
                1：设定成功
                2：speed 小于等于零
                3：未初始化
                4：手臂当前 xyzr 超出运动范围
                99：急停中
                102：手臂发生碰撞
                103：关节复位
                105：关节异常
                106：不支持该功能
        """
        if sysstr == "Windows":
            robot_set_j5_motor_pos = DHITBOT.robot_set_j5_motor_pos
            robot_set_j5_motor_pos.argtypes = [INT, FLOAT, FLOAT]
            robot_set_j5_motor_pos.restype = INT
            return robot_set_j5_motor_pos(self.card_number, deg, speed)
        else:
            set_j5_motor_pos = DHITBOT.set_j5_motor_pos
            set_j5_motor_pos.argtypes = [INT, FLOAT, FLOAT]
            set_j5_motor_pos.restype = INT
            return set_j5_motor_pos(self.card_number, deg, speed)

    def get_j5_parameter(self):
        """
            搭配步进电机扩展模块或第五轴使用，返回电机电机当前位置

            :return:
        """
        if sysstr == "Windows":
            robot_get_j5_parameter = DHITBOT.robot_get_j5_parameter
            robot_get_j5_parameter.argtypes = [INT]
            robot_get_j5_parameter.restype = FLOAT
            return robot_get_j5_parameter(self.card_number)
        else:
            get_j5_parameter = DHITBOT.get_j5_parameter
            get_j5_parameter.argtypes = [INT]
            get_j5_parameter.restype = FLOAT
            return get_j5_parameter(self.card_number)

    def movej_j5(self, deg, speed):
        """
            搭配第五轴使用

            第五轴旋转范围正负 150deg

            :param deg: 目标角度 单位 deg
            :param speed: 平均速度 单位 deg/s

            :return:
                0：其他运动函数调用中
                1：设定成功
                2：speed 小于等于零
                3：未初始化
                4：手臂当前 xyzr 超出运动范围
                99：急停中
                102：手臂发生碰撞
                103：关节复位
                105：关节异常
                106：不支持该功能
        """
        if sysstr == "Windows":
            robot_movej_j5 = DHITBOT.robot_movej_j5
            robot_movej_j5.argtypes = [INT, FLOAT, FLOAT]
            robot_movej_j5.restype = INT
            return robot_movej_j5(self.card_number, deg, speed)
        else:
            movej_j5 = DHITBOT.movej_j5
            movej_j5.argtypes = [INT, FLOAT, FLOAT]
            movej_j5.restype = INT
            return movej_j5(self.card_number, deg, speed)

    def get_efg_state_dji(self):
        """
            搭配 EFG-20 上电夹指不动版本使用，用于查询夹爪位置
            仅用于控制上电夹指不动 EFG-20 电动夹爪，上电位置为 0

            :return:
                返回夹爪当前类型和夹指当前位置
        """
        c_efg_type = ctypes.pointer(INT(0))
        c_efg_distance = ctypes.pointer(FLOAT(0))

        if sysstr == "Windows":
            robot_get_efg_state_dji = DHITBOT.robot_get_efg_state_dji
            robot_get_efg_state_dji.argtypes = [INT, POINTER, POINTER]
            robot_get_efg_state_dji.restype = INT
            ret = robot_get_efg_state_dji(self.card_number, c_efg_type, c_efg_distance)
        else:
            get_efg_state_dji = DHITBOT.get_efg_state_dji
            get_efg_state_dji.argtypes = [INT, POINTER, POINTER]
            get_efg_state_dji.restype = INT
            ret = get_efg_state_dji(self.card_number, c_efg_type, c_efg_distance)

        return ret, c_efg_type.contents.value, c_efg_distance.contents.value

    def set_efg_state_dji(self, efg_type, efg_distance):
        """
            搭配 EFG-20 上电夹指不动版本使用，用于控制夹爪移动

            仅用于控制上电夹指不动 EFG-20 电动夹爪，上电位置为 0

            :param efg_type: 传入 20
            :param efg_distance: type==20：实际行程（mm），范围正负 40

            :return:
                -1：控制参数发生变化
                0：type 参数错误
                1：设置成功
                3：未初始化;
        """
        if sysstr == "Windows":
            robot_set_efg_state_dji = DHITBOT.robot_set_efg_state_dji
            robot_set_efg_state_dji.argtypes = [INT, INT, FLOAT]
            robot_set_efg_state_dji.restype = INT
            return robot_set_efg_state_dji(self.card_number, efg_type, efg_distance)
        else:
            set_efg_state_dji = DHITBOT.set_efg_state_dji
            set_efg_state_dji.argtypes = [INT, INT, FLOAT]
            set_efg_state_dji.restype = INT
            return set_efg_state_dji(self.card_number, efg_type, efg_distance)

    def new_stop_move(self):
        """
            立即结束当前正在执行的指令

            相比stop_move，优化了停止算法，建议搭配new_movej_xyz_lr使用

            :return:
        """
        if sysstr == "Windows":
            robot_new_stop_move = DHITBOT.robot_new_stop_move
            robot_new_stop_move.argtypes = [INT]
            return robot_new_stop_move(self.card_number)
        else:
            new_stop_move = DHITBOT.new_stop_move
            new_stop_move.argtypes = [INT]
            return new_stop_move(self.card_number)

    def get_encoder_coor(self):
        """
            更新编码器位置，调用后 encoder_x,encoder_y,encoder_z等变量会进行更新

            :return:
        """
        c_x = ctypes.pointer(FLOAT(0))
        c_y = ctypes.pointer(FLOAT(0))
        c_z = ctypes.pointer(FLOAT(0))
        c_angle1 = ctypes.pointer(FLOAT(0))
        c_angle2 = ctypes.pointer(FLOAT(0))
        c_r = ctypes.pointer(FLOAT(0))
        c_communicate_success = ctypes.pointer(BOOL(False))
        c_initial_finish = ctypes.pointer(BOOL(False))
        c_move_flag = ctypes.pointer(BOOL(False))

        if sysstr == "Windows":
            robot_get_encoder_param = DHITBOT.robot_get_encoder_param
            robot_get_encoder_param.argtypes = [INT, POINTER, POINTER, POINTER, POINTER,
                                                POINTER, POINTER, POINTER, POINTER]
            robot_get_encoder_param(self.card_number, c_x, c_y, c_z,
                                    c_angle1, c_angle2,
                                    c_r, c_communicate_success, c_initial_finish, c_move_flag)
        else:
            get_encoder_coor = DHITBOT.get_encoder_coor
            get_encoder_coor.argtypes = [INT, POINTER, POINTER, POINTER, POINTER,
                                         POINTER, POINTER, POINTER, POINTER]
            get_encoder_coor(self.card_number, c_x, c_y, c_z,
                             c_angle1, c_angle2,
                             c_r, c_communicate_success, c_initial_finish, c_move_flag)
        return c_x.contents.value, c_y.contents.value, c_z.contents.value, \
               c_angle1.contents.value, c_angle2.contents.value, \
               c_r.contents.value, c_communicate_success.contents.value, \
               c_initial_finish.contents.value, c_move_flag.contents.value

    def new_movej_angle(self, goal_angle1, goal_angle2, goal_z, goal_r, speed, roughly):
        """
            以 movej 的运动方式到达目标点

            move_flag 等于 false 时，进行首次调用，返回 1 后，可以重复调用该函数设定新的目标点位
            距离当前目标点有一定距离时，并且当前目标点 roughly大于 0，
            再次设定新的目标，机械臂将以一定的速度在当前目标点附近通过，而后去往新的目标点。

            :param goal_angle1: 目标点轴 1 角度坐标（deg）
            :param goal_angle2: 目标点轴 2 角度坐标（deg）
            :param goal_z: 目标点 z 坐标（mm）
            :param goal_r: 目标点 r 坐标（deg）
            :param speed: xyz 点的线速度（mm/s）或轴 4 的旋转角速度（deg/s）
            :param roughly: 0 先运动到前目标点，并且在当前目标点的速度等于 0，而后在去往新的目标点，
                1 在有新目标点时，将在当前目标点附近以最大速度通过，此参数取值范围 0 到 1，越大通过速度越快，但是通过点距离当前目标点越远。

            :return:
                0：正在执行其他指令，本次指令无效
                1：本次指令生效，机械臂开始运动
                2：设置速度小于等于零
                3：未初始化
                4：过程点无法到达
                6：伺服未开启
                7：存在中间过程点无法以机械臂当前姿态（手系）达到
                11：手机端在控制
                99：急停中
                101：传入参数 NOT A NUMBER
                102：发生碰撞，本次指令无效
                103：轴发生复位，需要重新初始化，本次指令无效
        """
        if sysstr == "Windows":
            robot_new_movej_angle = DHITBOT.robot_new_movej_angle
            robot_new_movej_angle.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_new_movej_angle.restype = INT
            return robot_new_movej_angle(self.card_number, goal_angle1, goal_angle2, goal_z, goal_r, speed, roughly)
        else:
            new_movej_angle = DHITBOT.new_movej_angle
            new_movej_angle.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT, FLOAT]
            new_movej_angle.restype = INT
            return new_movej_angle(self.card_number, goal_angle1, goal_angle2, goal_z, goal_r, speed, roughly)

    def new_set_efg_state(self, channel, efg_type, distance):
        """
            设定电动夹爪状态

            切换控制类型需要重启机械臂和 sdk,
            当电动夹爪是 EFG-20NMA、EFG-30NMA 或 EFG-50NMA 时，需要进行上电校准操作，
            EFG-20NMA 执行new_set_efg_state (channel,-20, -1000)上电校准操作，
            EFG-30NMA 执行new_set_efg_state (channel,-30, -1000)上电校准操作，
            EFG-50NMA 执行new_set_efg_state (channel,-50, -1000)上电校准操作

            :param channel: 0: 通道 0，1: 通道 1
            :param efg_type:
                8: EFG-8，
                20: EFG-20NM
                -20:EFG-20NMA
                30:EFG-30NM
                -30:EFG-30NMA
                50:EFG-50NM
                -50:50NMA
            :param distance:
                Type==8：
                    0 张开
                    1 闭合
                Type==20，-20，30，-30，50，-50：实际行程（mm）

            :return:
                -10：急停中
                -1：该机型不支持
                0：type 参数错误
                1：设置指令成功
                2：输入参数错误
                3：未初始化
                101：参数异常，被篡改
        """
        if sysstr == "Windows":
            robot_new_set_efg_state = DHITBOT.robot_new_set_efg_state
            robot_new_set_efg_state.argtypes = [INT, INT, INT, FLOAT]
            robot_new_set_efg_state.restype = INT
            return robot_new_set_efg_state(self.card_number, channel, efg_type, distance)
        else:
            new_set_efg_state = DHITBOT.new_set_efg_state
            new_set_efg_state.argtypes = [INT, INT, INT, FLOAT]
            new_set_efg_state.restype = INT
            return new_set_efg_state(self.card_number, channel, efg_type, distance)

    def new_get_efg_state(self, channel, efg_type):
        """
            获取电动夹爪状态

            位置值存储在全局变量 efg_distance 中

            :param channel: 0: 通道 0，1: 通道 1
            :param efg_type:
                8: EFG-8，
                20: EFG-20NM
                -20:EFG-20NMA
                30:EFG-30NM
                -30:EFG-30NMA
                50:EFG-50NM
                -50:50NMA

            :return:
                -1：该机型不支持；
                1：获取成功；
                2：输入参数错误；
                3：未初始化；
        """
        c_efg_distance = ctypes.pointer(FLOAT(0))

        if sysstr == "Windows":
            robot_new_get_efg_state = DHITBOT.robot_new_get_efg_state
            robot_new_get_efg_state.argtypes = [INT, POINTER, POINTER, POINTER]
            ret = robot_new_get_efg_state(self.card_number, channel, efg_type, c_efg_distance)
        else:
            get_efg_state = DHITBOT.get_efg_state
            get_efg_state.argtypes = [INT, POINTER, POINTER, POINTER]
            ret = get_efg_state(self.card_number, channel, efg_type, c_efg_distance)

        return ret, c_efg_distance.contents.value

    def com485_initial(self, baudRate):
        """
            485接口初始化
            默认从站 1

            :param baudRate: 波特率

            :return:
                1：夹爪初始化成功；
                2：未初始化；
                3：未连接；
                4：波特率过小；
                5：波特率过大；
                6：接收超时；
                7：设定反馈超时；
                8：非 485 扩展模块；
                -1：I/O 板发送超时；
        """
        if sysstr == "Windows":
            com485_initial = DHITBOT.com485_initial
            com485_initial.argtypes = [INT, INT]
            com485_initial.restype = INT
            return com485_initial(self.card_number, baudRate)
        else:
            com485_initial = DHITBOT.com485_initial
            com485_initial.argtypes = [INT, INT]
            com485_initial.restype = INT
            return com485_initial(self.card_number, baudRate)

    def com485_send(self, data, length):
        """
            RS485 夹爪发送数据控制夹爪

            :param data: 485 夹爪数据
            :param length: 485 夹爪数据长度

            :return:
                1：夹爪发送数据成功；
                -1：I/0 板发送超时；
                -2：485 发送超时；
                2：准备发送状态位置超时；
                3：下位机进入接收发送数据状态超时；
                6：接收超时；
                8：非 485 扩展模块；
        """
        if sysstr == "Windows":
            robot_com485_send = DHITBOT.robot_com485_send
            robot_com485_send.argtypes = [INT, LPCSTR, INT]
            robot_com485_send.restype = INT
            return robot_com485_send(self.card_number, bytes(data, encoding="utf8"), length)
        else:
            com485_send = DHITBOT.com485_send
            com485_send.argtypes = [INT, LPCSTR, INT]
            com485_send.restype = INT
            return com485_send(self.card_number, bytes(data, encoding="utf8"), length)

    def com485_recv(self, data):
        # TODO 未实现字符串接受
        """
            RS485 夹爪接收返回数据

            :param data: 485 夹爪返回数据

            :return:
                8：夹爪返回数据长度；
                -1：非 485 扩展模块；
                0：485 接收失败；
        """
        if sysstr == "Windows":
            robot_com485_recv = DHITBOT.robot_com485_recv
            robot_com485_recv.argtypes = [INT, LPCSTR]
            robot_com485_recv.restype = INT
            return robot_com485_recv(self.card_number, bytes(data, encoding="utf8"))
        else:
            com485_recv = DHITBOT.com485_recv
            com485_recv.argtypes = [INT, LPCSTR]
            com485_recv.restype = INT
            return com485_recv(self.card_number, bytes(data, encoding="utf8"))

    def get_hard_emergency_stop_state(self):
        """
            获取急停状态

            硬急停机型支持

            return:
                -1：该机型不支持；
                0：未处于急停状态；
                1：处于急停状态；
                3：未连接；
                4：没有急停功能；
        """
        if sysstr == "Windows":
            robot_get_hard_emergency_stop_state = DHITBOT.robot_get_hard_emergency_stop_state
            robot_get_hard_emergency_stop_state.argtypes = [INT]
            robot_get_hard_emergency_stop_state.restype = INT
            return robot_get_hard_emergency_stop_state(self.card_number)
        else:
            get_hard_emergency_stop_state = DHITBOT.get_hard_emergency_stop_state
            get_hard_emergency_stop_state.argtypes = [INT]
            get_hard_emergency_stop_state.restype = INT
            return get_hard_emergency_stop_state(self.card_number)

    def clear_hard_emergency_stop(self):
        """
            急停按钮复位后，发送清除急停状态，进入正常模式

            硬急停机型支持

            return:
                -1：该机型不支持；
                0：未处于急停状态；
                1：解除成功；
                1：解除超时
                3：未连接；
                4：没有急停功能；
                5：正处于急停状态
        """
        if sysstr == "Windows":
            robot_clear_hard_emergency_stop = DHITBOT.robot_clear_hard_emergency_stop
            robot_clear_hard_emergency_stop.argtypes = [INT]
            robot_clear_hard_emergency_stop.restype = INT
            return robot_clear_hard_emergency_stop(self.card_number)
        else:
            clear_hard_emergency_stop = DHITBOT.get_hard_emergency_stop_state
            clear_hard_emergency_stop.argtypes = [INT]
            clear_hard_emergency_stop.restype = INT
            return clear_hard_emergency_stop(self.card_number)

    def check_joint(self, joint_num, state):
        """
            检查关节是否有效

            :param joint_num: 关节号 1-4
            :param state: true 开启关节 false 屏蔽

            :return:
                true：设置关节是否生效成功；
                false：关节号错误；
        """
        if sysstr == "Windows":
            robot_check_joint = DHITBOT.robot_check_joint
            robot_check_joint.argtypes = [INT, INT, BOOL]
            robot_check_joint.restype = BOOL
            return robot_check_joint(self.card_number, joint_num, state)
        else:
            check_joint = DHITBOT.check_joint
            check_joint.argtypes = [INT, INT, BOOL]
            check_joint.restype = BOOL
            return check_joint(self.card_number, joint_num, state)

    def is_robot_goto_target(self, target_x, target_y, target_z, target_r):
        """
            查询机械臂是否到达目标点

            :param target_x: 目标点 x 坐标（mm）
            :param target_y: 目标点 y 坐标（mm）
            :param target_z: 目标点 z 坐标（mm）
            :param target_r: 目标点 r 坐标（mm）

            :return:
                0：未到达；
                1：已到达；
        """
        if sysstr == "Windows":
            robot_is_robot_goto_target = DHITBOT.robot_is_robot_goto_target
            robot_is_robot_goto_target.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_is_robot_goto_target.restype = INT
            return robot_is_robot_goto_target(self.card_number, target_x, target_y, target_z, target_r)
        else:
            is_robot_goto_target = DHITBOT.is_robot_goto_target
            is_robot_goto_target.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT]
            is_robot_goto_target.restype = INT
            return is_robot_goto_target(self.card_number, target_x, target_y, target_z, target_r)

    def emergency_stop(self):
        """
            立刻停止机械臂运动，然后释放除上下以外关节的转矩

            :return:
                0：未到达；
                1：已到达；
        """
        if sysstr == "Windows":
            robot_emergency_stop = DHITBOT.robot_emergency_stop
            robot_emergency_stop.argtypes = [INT]
            robot_emergency_stop.restype = INT
            return robot_emergency_stop(self.card_number)
        else:
            emergency_stop = DHITBOT.emergency_stop
            emergency_stop.argtypes = [INT]
            emergency_stop.restype = INT
            return emergency_stop(self.card_number)

    def judge_in_range_xyzr(self, x, y, z, r):
        """
            判断点位是否可以到达

            :param x: x 坐标(mm)
            :param y: y 坐标(mm)
            :param z: z 坐标(mm)
            :param r: r 坐标(mm)

            :return:
                false：超出范围无法到达；
                true：可以到达；
        """
        if sysstr == "Windows":
            robot_judge_in_range_xyzr = DHITBOT.robot_judge_in_range_xyzr
            robot_judge_in_range_xyzr.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT]
            robot_judge_in_range_xyzr.restype = BOOL
            return robot_judge_in_range_xyzr(self.card_number, x, y, z, r)
        else:
            judge_in_range_xyzr = DHITBOT.emergency_stop
            judge_in_range_xyzr.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT]
            judge_in_range_xyzr.restype = BOOL
            return judge_in_range_xyzr(self.card_number, x, y, z, r)

    def single_joint_move(self, axis, distance, speed):
        """
            驱动机械臂某一个轴旋转指定角度
            move_flag 等于 false 时调用有效

            :param axis: 关节号 1-4 正方向
            :param distance: 旋转角度(deg)
            :param speed: 轴 3 为线速度(mm/s),其他为旋转速度(deg/s)

            :return:
                0：正在执行其他指令，本次指令无效；
                1：本次指令生效，机械臂开始运动；
                2：设置速度小于等于零；
                3：未初始化；
                5：轴号参数错误；
                6：伺服未开启；
                11：手机端在控制；
                101：传入参数 NOT A NUMBER；
                102：发生碰撞，本次指令无效；
                103：轴发生复位，需要重新初始化，本次指令无效；
        """
        if sysstr == "Windows":
            robot_single_joint_move = DHITBOT.robot_single_joint_move
            robot_single_joint_move.argtypes = [INT, FLOAT, FLOAT]
            robot_single_joint_move.restype = INT
            return robot_single_joint_move(self.card_number, axis, distance, speed)
        else:
            single_joint_move = DHITBOT.single_joint_move
            single_joint_move.argtypes = [INT, FLOAT, FLOAT]
            single_joint_move.restype = INT
            return single_joint_move(self.card_number, axis, distance, speed)

    def xyz_move(self, direction, distance, speed):
        """
            驱动机械臂沿某一方向运动指定距离
            move_flag 等于 false 时调用有效 运动轨迹为直线

            :param direction: 1 x 轴正方向，2 y 轴正方向，3 z 轴正方向
            :param distance: 移动距离（mm）
            :param speed: 移动速度（mm/s）

            :return:
                0：正在执行其他指令，本次指令无效；
                1：本次指令生效，机械臂开始运动；
                2：设置速度小于等于零；
                3：未初始化；
                4：过程点无法到达；
                5：方向参数错误；
                6：伺服未开启；
                7：该姿态无法完成直线运动；
                11：手机端在控制；
                101：传入参数 NOT A NUMBER；
                102：发生碰撞，本次指令无效；
                103：轴发生复位，需要重新初始化，本次指令无效；
        """
        if sysstr == "Windows":
            robot_xyz_move = DHITBOT.robot_xyz_move
            robot_xyz_move.argtypes = [INT, FLOAT, FLOAT]
            robot_xyz_move.restype = INT
            return robot_xyz_move(self.card_number, direction, distance, speed)
        else:
            xyz_move = DHITBOT.xyz_move
            xyz_move.argtypes = [INT, FLOAT, FLOAT]
            xyz_move.restype = INT
            return xyz_move(self.card_number, direction, distance, speed)

    def set_interpolation_position_buf_catch_count(self, count):
        """
            设置轨迹插补缓存区长度，减小或者增大停止或者暂停延时

            :param count: 插补缓存区长度，默认 200，区间 [32，4096]

            :return:
                1：设置成功；
                3：未初始化；
        """
        if sysstr == "Windows":
            robot_set_Interpolation_position_buf_catch_count = DHITBOT.robot_set_Interpolation_position_buf_catch_count
            robot_set_Interpolation_position_buf_catch_count.argtypes = [INT, FLOAT, FLOAT]
            robot_set_Interpolation_position_buf_catch_count.restype = INT
            return robot_set_Interpolation_position_buf_catch_count(self.card_number, count)
        else:
            set_Interpolation_position_buf_catch_count = DHITBOT.set_Interpolation_position_buf_catch_count
            set_Interpolation_position_buf_catch_count.argtypes = [INT, FLOAT, FLOAT]
            set_Interpolation_position_buf_catch_count.restype = INT
            return set_Interpolation_position_buf_catch_count(self.card_number, count)

    def set_robot_buf_size(self, bufsize):
        """
            设置手臂执行缓存区长度，减小或者增大停止或者暂停延时
            速度较快时，不能设置太小，会导致动作卡顿

            :param bufsize: 插补缓存区长度，默认 850，区间 [32，900]

            :return:
                1：设置成功；
                3：未初始化；
        """
        if sysstr == "Windows":
            robot_set_robot_buf_size = DHITBOT.robot_set_robot_buf_size
            robot_set_robot_buf_size.argtypes = [INT, INT]
            robot_set_robot_buf_size.restype = INT
            return robot_set_robot_buf_size(self.card_number, bufsize)
        else:
            set_robot_buf_size = DHITBOT.set_robot_buf_size
            set_robot_buf_size.argtypes = [INT, INT]
            set_robot_buf_size.restype = INT
            return set_robot_buf_size(self.card_number, bufsize)

    def set_robot_joint_torque_value(self, jointnum, value):
        """
            设置各关节转矩设定值，限制电机输出转矩范围，来调节碰撞检测的灵敏度
            速度较快时，负载较重时，不能设置太小，会导致误报碰撞，具体大小根据需求调节设定

            :param jointnum: 轴编号
            :param value: 转矩设定值，[1000，20000]

            :return:
                0：未连接；
                1：设置成功；
                2：轴号错误；
                3：未初始化；
        """
        if sysstr == "Windows":
            robot_set_robot_joint_torque_value = DHITBOT.robot_set_robot_joint_torque_value
            robot_set_robot_joint_torque_value.argtypes = [INT, INT, INT]
            robot_set_robot_joint_torque_value.restype = INT
            return robot_set_robot_joint_torque_value(self.card_number, jointnum, value)
        else:
            raise Exception("'set_robot_joint_torque_value' Unsupported in Linux system")

    def set_stop_io(self, io_number, io_value):
        """
            设置停止 I/O

            :param io_number: I/O 号
            :param io_value: I/0 信号值

            :return:
                0：设置停止 I/O 成功；
        """
        if sysstr == "Windows":
            robot_set_stop_io = DHITBOT.robot_set_stop_io
            robot_set_stop_io.argtypes = [INT, INT, INT]
            robot_set_stop_io.restype = INT
            return robot_set_stop_io(self.card_number, io_number, io_value)
        else:
            set_stop_io = DHITBOT.set_stop_io
            set_stop_io.argtypes = [INT, INT, INT]
            set_stop_io.restype = INT
            return set_stop_io(self.card_number, io_number, io_value)

    def set_allow_distance_at_target_position(self, x_distance, y_distance, z_distance, r_distance):
        # TODO 文档未描述
        set_allow_distance_at_target_position = DHITBOT.set_allow_distance_at_target_position
        set_allow_distance_at_target_position.argtypes = [INT, FLOAT, FLOAT, FLOAT, FLOAT]
        set_allow_distance_at_target_position.restype = INT
        return set_allow_distance_at_target_position(self.card_number, x_distance, y_distance, z_distance, r_distance)


# import queue
# import copy
# import multiprocessing
# from Utils.tools import GetUUID
#
#
# class MultiTask:
#     def __init__(self, task_id=None, func=None, args=None):
#         self.task_id = task_id
#         self.func = func
#         self.args = args
#         self.empty = False
#         if task_id is None and func is None and args is None:
#             self.empty = True
#
#
# class MultiResult:
#     def __init__(self, result_id=None, ret=None):
#         self.result_id = result_id
#         self.ret = ret
#         self.empty = False
#         if result_id is None and ret is None:
#             self.empty = True
#
#
# class TaskExecutor(threading.Thread):
#     __running = False
#
#     def __init__(self, obj, pool):
#         """
#             执行队列
#
#             :param obj: 注册的实例类
#         """
#         super().__init__()
#         self.setDaemon(True)
#         self.__obj = obj
#         self.__data_pool = pool
#         self.__tasks_queue = queue.Queue()
#         self.start()
#
#     def run(self):
#         """
#             主线程
#
#             :return:
#         """
#         self.__running = True
#         while self.__running:
#             task = self.__tasks_queue.get()
#             if not task.empty:
#                 if hasattr(self.__obj, task.func):
#                     try:
#                         func = getattr(self.__obj, task.func)
#                         ret = func(**task.args)
#                     except Exception as err:
#                         ret = err
#                 else:
#                     ret = Exception("Illegal function")
#                 self.__data_pool.put(MultiResult(task.task_id, ret))
#                 time.sleep(0.001)
#             else:
#                 self.__running = False
#                 break
#
#     def add(self, task):
#         """
#             添加任务
#
#             :param task: 任务
#             :return:
#         """
#         self.__tasks_queue.put(task)
#
#     def clear(self):
#         """
#             清除任务队列
#
#             :return:
#         """
#         self.__tasks_queue.queue.clear()
#
#     def shutdown(self):
#         """
#             关闭任务队列
#
#             :return:
#         """
#         _instance = MultiTask()
#         self.add(_instance)
#         self.join()
#
#
# class HitbotProcess:
#     def __init__(self, config):
#         self.connected = False
#         self.is_estop = False
#         self.rotate = self
#
#         # Config
#         self.config = config
#         # Flag
#         self.is_resulted = False
#         self.is_processed = False
#         # Multi processing
#         self.multi_queue = multiprocessing.Queue()
#         self.result_queue = multiprocessing.Queue()
#         self.process = multiprocessing.Process(target=self.processing, args=(self.multi_queue,
#                                                                              self.result_queue,
#                                                                              self.config,))
#         self.process.daemon = True
#         self.process.start()
#         # Result thread
#         self.result_thread = threading.Thread(target=self.resulting, args=(self.result_queue, ))
#         self.result_thread.setDaemon(True)
#         self.result_thread.start()
#         # Data pool
#         self.multi_pool = dict()
#
#     def processing(self, multi_queue, result_queue, config):
#         BLOCK_FUNC = ["initialize", "connect", "robot_startup",
#                       "move_joint", "move_line", "disconnect"]
#         # Hitbot instance
#         hitbot = Hitbot(config)
#         # Executor
#         executor = TaskExecutor(hitbot, result_queue)
#         block_executor = TaskExecutor(hitbot, result_queue)
#         # Main loop
#         self.is_processed = True
#         while self.is_processed:
#             task = multi_queue.get()
#             if task.empty:
#                 executor.clear()
#                 executor.shutdown()
#                 block_executor.clear()
#                 block_executor.shutdown()
#                 self.is_processed = False
#                 break
#             # Add in executor
#             if task.func in BLOCK_FUNC:
#                 task.block = True
#                 block_executor.add(task)
#             else:
#                 executor.add(task)
#             time.sleep(0.01)
#
#     def resulting(self, result_queue):
#         # Main loop
#         self.is_resulted = True
#         while self.is_resulted:
#             result = result_queue.get()
#             if result.empty:
#                 self.is_resulted = False
#                 break
#             self.multi_pool[result.result_id] = result.ret
#             time.sleep(0.01)
#
#     def transmit(self, func, args):
#         uid = GetUUID()
#         task = MultiTask(uid, func, args)
#         self.multi_queue.put(task)
#         while True:
#             if uid in self.multi_pool.keys():
#                 ret = copy.deepcopy(self.multi_pool[uid])
#                 self.multi_pool.pop(uid)
#                 if isinstance(ret, Exception):
#                     raise ret
#                 else:
#                     return ret
#             time.sleep(0.01)
#
#     def get_robot_info(self, model):
#         return self.transmit('get_robot_info', {'model': model})
#
#     def initialize(self):
#         """
#             初始化机械臂控制库
#
#             :return:
#                 成功返回: RobotErrorType.RobotError_SUCC
#                 失败返回: 其他
#         """
#         return self.transmit('initialize', {})
#
#     def uninitialize(self):
#         """
#             反初始化机械臂控制库
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('uninitialize', {})
#
#     def connect(self):
#         """
#             链接机械臂
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('connect', {})
#
#     def disconnect(self):
#         """
#             断开机械臂链接
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('disconnect', {})
#
#     def robot_startup(self):
#         """
#             启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('robot_startup', {})
#
#     def robot_shutdown(self):
#         """
#             关闭机械臂（失能掉电等）
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('robot_shutdown', {})
#
#     def reset_event(self):
#         """
#             重置机械臂异常
#         """
#         return self.transmit('reset_event', {})
#
#     # ///////////////////////////////////////////////////////////
#     # Callback function declarations
#     # ///////////////////////////////////////////////////////////
#     def enable_robot_event(self):
#         """
#             使能事件回调
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('enable_robot_event', {})
#
#     def robot_register_callback(self, callback):
#         """
#             注册事件回调
#         """
#         return self.transmit('robot_register_callback', {'callback': callback})
#
#     # ///////////////////////////////////////////////////////////
#     # IO function declarations
#     # ///////////////////////////////////////////////////////////
#     def set_io_status(self, io_name, io_value):
#         return self.transmit('set_io_status', {'io_name': io_name, 'io_value': io_value})
#
#     # ///////////////////////////////////////////////////////////
#     # Motion function declarations
#     # ///////////////////////////////////////////////////////////
#     def set_joint_acc(self, maxacc):
#         """
#             设置关节运动加速度
#
#             :prams maxacc: 关节运动最大加速度
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('set_joint_acc', {'maxacc': maxacc})
#
#     def set_joint_vel(self, maxvel):
#         """
#             设置关节运动速度
#
#             :prams maxvel: 关节运动最大速度
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('set_joint_vel', {'maxvel': maxvel})
#
#     def set_line_acc(self, maxacc):
#         """
#             设置末端直线运动加速度
#
#             :prams maxvel: 末端直线运动加速度
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('set_line_acc', {'maxacc': maxacc})
#
#     def set_line_vel(self, maxvel):
#         """
#             设置末端直线运动速度
#
#             :prams maxvel: 末端直线运动速度
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('set_line_vel', {'maxvel': maxvel})
#
#     def move_joint(self, joints, pos, ori, block=True):
#         """
#             机械臂轴动
#
#             :prams joints: 关节目标
#             :prams pos: 位置目标[x, y, z]
#             :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
#             :prams block: 运动是否阻塞
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('move_joint', {'joints': joints, 'pos': pos, 'ori': ori, 'block': block})
#
#     def move_line(self, joints, pos, ori, block=True):
#         """
#             机械臂保持当前姿态直线运动
#
#             :prams joints: 关节目标
#             :prams pos: 位置目标[x, y, z]
#             :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
#             :prams block: 运动是否阻塞
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('move_line', {'joints': joints, 'pos': pos, 'ori': ori, 'block': block})
#
#     def forward_kin(self, joints):
#         """
#             正解
#
#             :prams joints: 关节目标
#
#             :return 解算后的位姿信息，
#                 六个关节角 {'joint': [],
#                 位置 'pos': []
#                 姿态 'ori': []}
#         """
#         return self.transmit('forward_kin', {'joints': joints})
#
#     def inverse_kin(self, joints, pos, ori):
#         """
#             逆解
#
#             :prams joints: 关节目标
#             :prams pos: 位置目标[x, y, z]
#             :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
#
#             :return 解算后的位姿信息，
#                 六个关节角 {'joint': [],
#                 位置 'pos': []
#                 姿态 'ori': []}
#         """
#         return self.transmit('move_line', {'joints': joints, 'pos': pos, 'ori': ori})
#
#     def move_stop(self):
#         """
#             停止机械臂运动
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('move_stop', {})
#
#     # 2023.04.11 nyz add
#     def stop_motion(self):
#         """
#              停止示教运动
#
#              :return
#              成功返回: RobotErrorType.RobotError_SUCC
#              失败返回: 其他
#          """
#         return self.transmit('stop_motion', {})
#
#     def teach_motion_start(self, move_type, joints, pos, ori):
#         """
#             设置示教运动开始
#
#             :prams move_type: 示教运动类型  "MoveL"  or "MoveJ"
#             :prams joints: 关节目标
#             :prams pos: 位置目标[x, y, z]
#             :prams ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
#
#             :return
#             成功返回: RobotErrorType.RobotError_SUCC
#             失败返回: 其他
#         """
#         return self.transmit('teach_motion_start', {'move_type': move_type,
#                                                     'joints': joints, 'pos': pos, 'ori': ori})
#
#     # ///////////////////////////////////////////////////////////
#     # State function declarations
#     # ///////////////////////////////////////////////////////////
#     def get_current_waypoint(self):
#         """
#             获取机械臂当前位姿信息
#
#             :return 当前位姿信息，
#                 六个关节角 {'joint': [],
#                 位置 'pos': []
#                 姿态 'ori': []}
#         """
#         return self.transmit('get_current_waypoint', {})
#
#     def get_max_value(self, direction, work_radius, vel):
#         """
#             计算机械臂XYZ平移最大值时的关节角度
#
#             :param direction: 方向
#             :param work_radius: 工作半径
#             :param vel: 速度
#
#             :return 最大值时关节角度
#         """
#         return self.transmit('teach_motion_start', {'direction': direction, 'work_radius': work_radius, 'vel': vel})
#
#     def get_stepping_value(self, steps):
#         """
#             计算机械臂步进值
#
#             :param steps: 步进距离
#
#             :return 步进后的目标位置
#         """
#         return self.transmit('get_stepping_value', {'steps': steps})
#
#     # ///////////////////////////////////////////////////////////
#     # Coordinate function declarations
#     # ///////////////////////////////////////////////////////////
#     def set_coordinate(self, coordinate):
#         """
#             设置坐标系
#             coordinate = {'name': 'Coordinate name',
#                           'coord_type': 'base' or 'tool' or 'user',
#                           'pos': [0.0, 0.0, 0.0], # X, Y, Z
#                           'ori': [1.0, 0.0, 0.0, 0.0], # Quaternion (W, X, Y, Z)}
#
#             :return
#         """
#         return self.transmit('set_coordinate', {'coordinate': coordinate})
#
#     def get_coordinate(self):
#         """
#             获取当前坐标系
#             coordinate = {'name': 'Coordinate name',
#                           'coord_type': 'base' or 'tool' or 'user',
#                           'pos': [0.0, 0.0, 0.0], # X, Y, Z
#                           'ori': [1.0, 0.0, 0.0, 0.0], # Quaternion (W, X, Y, Z)}
#
#             :return 当前坐标系
#         """
#         return self.transmit('get_coordinate', {})
#
#     def shutdown(self):
#         self.is_processed = False
#         self.process.terminate()
#         self.process.join()
