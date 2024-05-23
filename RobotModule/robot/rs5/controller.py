# -*- coding: utf-8 -*-
# Thirdparty
import math
import time
import numpy

# Location
from RobotModule.gripper import defines as gripper_defines

from OmniLibs.driver import driver as omni
from ..defines import *

# Utils
from Utils.logger import LoggerManager
from Utils.unit import OrientationMethod

logger = LoggerManager().getLogger('rs5')


# 2023.11.14 nyz add
class RobotInfo:
    rs5 = dict()
    rs5["axis_number"] = '5'
    rs5["axis_type"] = "['revolute', 'prismatic', 'revolute', 'revolute', 'revolute']"
    rs5["lower"] = '[-179.9, -0.0005, -115.0, -179.9, -179.9]'
    rs5["upper"] = '[179.9, 0.485, 115.0, 179.9, 179.9]'
    rs5["work_radius"] = '0.6'


# /********************************************************************************************************************/
# /******************************************      RS5 Gripper Controller      ****************************************/
# /********************************************************************************************************************/
class Gripper(object):
    SUPPORTED = ["DH485", "DHCAN", "DHRGICAN", "JodellEPGCAN", "SIGCAN"]

    def __init__(self):
        self.EOAT = None
        self.robot = None

    def load(self, robot, EOAT):
        """
            Load gripper

            :param robot: Robot handle
            :param EOAT: End of arm tool
        """
        self.EOAT = EOAT
        if self.EOAT not in self.SUPPORTED:
            raise RobotError(RobotErrorType.RobotError_Base, error_msg="Unsupported inborn gripper")
        self.robot = robot
        self.robot.load_EOAT(EOAT)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, velocity=None, velocity_rotary=None):
        """
            Initialize inborn gripper.

            :param velocity: Initialization velocity
            :param velocity_rotary: Initialization velocity for rotary

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("initialize", args={})
            while True:
                gripper_status = self.robot.emit_EOAT_signal("get_gripper_initialize_status", args={})
                if self.EOAT == "JodellEPGCAN":
                    if gripper_status & 0x01 == 0x01 and gripper_status & 0x30 == 0x30:
                        break
                elif self.EOAT == "DHRGICAN":
                    if velocity is not None:
                        self.robot.emit_EOAT_signal("set_gripper_init_velocity", args={"velocity": int(velocity)})
                    if velocity_rotary is not None:
                        self.robot.emit_EOAT_signal("set_rotary_init_velocity", args={"velocity": int(velocity_rotary)})
                    rotary_status = self.robot.emit_EOAT_signal("get_rotary_initialize_status", args={})
                    if gripper_status == 0x01 and rotary_status == 0x01:
                        break
                else:
                    if gripper_status == 0x01:
                        break
                time.sleep(0.01)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def finalize(self):
        """
            Finalize inborn gripper.

            :return:
        """
        try:
            self.robot.unload_EOAT()
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def set_gripper_force(self, force):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_gripper_force", args={"force": int(force)})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def set_gripper_position(self, position, block=True):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value
            :param block: Is blocked motion

            :return:
        """
        try:
            current_position = self.robot.emit_EOAT_signal("get_gripper_position", args={})
            self.robot.emit_EOAT_signal("set_gripper_position", args={"position": int(position)})
            if current_position != position:
                time.sleep(0.2)
            if block:
                while True:
                    status = self.robot.emit_EOAT_signal("get_gripper_status", args={})
                    if status != 0x00:
                        break
                    time.sleep(0.01)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def set_gripper_velocity(self, velocity):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_gripper_velocity", args={"velocity": int(velocity)})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    # For Rotary gripper
    def set_rotary_position(self, position, block=True):
        """
            Set rotary position, position unit is degree(°).

            :param position: Position value
            :param block: Is blocked motion

            :return:
        """
        try:
            current_position = self.robot.emit_EOAT_signal("get_rotary_position", args={})
            self.robot.emit_EOAT_signal("set_rotary_position", args={"position": int(position)})
            if current_position != position:
                time.sleep(0.2)
            if block:
                while True:
                    status = self.robot.emit_EOAT_signal("get_rotary_status", args={})
                    if status != 0x00:
                        break
                    time.sleep(0.01)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def set_rotary_velocity(self, velocity):
        """
            Set rotary velocity, rotary will move base this velocity.

            :param velocity: Velocity value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_rotary_velocity", args={"velocity": int(velocity)})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def set_rotary_force(self, force):
        """
            Set rotary force, rotary will rotate with this force until blocked.

            :param force: Force value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_rotary_force", args={"force": int(force)})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def rotary_stop(self):
        """
            Rotary stop.
            The stop process is a planned stop with a maximum duration of 0.5 seconds.

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("rotary_stop", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def reset_rotary_position(self, mode):
        """
            Reset rotary position whthin one circle.
            Position set to 0~360 while positon is over zero before reset.
            Position set to -360~0 while positon is below zero before reset.

            :param mode: Reset rotary position mode

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("reset_rotary_position", args={"mode": mode})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def get_gripper_initialize_status(self):
        """
            Get gripper initialize status, check gripper is initialized or not.

            :return: Initialize status
        """
        try:
            return self.robot.emit_EOAT_signal("get_gripper_initialize_status", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position
        """
        try:
            return self.robot.emit_EOAT_signal("get_gripper_position", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            status = self.robot.emit_EOAT_signal("get_gripper_status", args={})
            if self.EOAT == "JodellEPGCAN":
                if status == 0x00:
                    return gripper_defines.STATUS_GRIPING
                elif status == 0x40 or status == 0x80:
                    return gripper_defines.STATUS_GRIP_CATCH
                else:
                    return gripper_defines.STATUS_GRIP_NO_CATCH
            elif self.EOAT == "SIGCAN":
                if status == 0x00:
                    return gripper_defines.STATUS_GRIPING
                elif status == 0x01 or status == 0x02:
                    return gripper_defines.STATUS_GRIP_CATCH
                elif status == 0x04:
                    return gripper_defines.STATUS_GRIP_FALL
                else:
                    return gripper_defines.STATUS_GRIP_NO_CATCH
            else:
                if status == 0x00:
                    return gripper_defines.STATUS_GRIPING
                elif status == 0x02:
                    return gripper_defines.STATUS_GRIP_CATCH
                elif status == 0x03:
                    return gripper_defines.STATUS_GRIP_FALL
                else:
                    return gripper_defines.STATUS_GRIP_NO_CATCH
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    # For Rotary gripper
    def get_rotary_initialize_status(self):
        """
            Get rotary initialize status, check rotary is initialized or not.

            :return: Initialize status
        """
        try:
            return self.robot.emit_EOAT_signal("get_rotary_initialize_status", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def get_rotary_position(self):
        """
            Get rotary position.

            :return: Gripper position
        """
        try:
            return self.robot.emit_EOAT_signal("get_rotary_position", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def get_rotary_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            status = self.robot.emit_EOAT_signal("get_rotary_status", args={})
            return status
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_Base, err.message_code, err.message)


# /********************************************************************************************************************/
# /*******************************************      RS5 Robot Controller      *****************************************/
# /********************************************************************************************************************/
class RS5(object):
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
        # Motion related
        self.joint_velocity = 1.0           # degree/s
        self.joint_acceleration = 1.0       # degree/s2
        self.linear_velocity = 100.0        # mm/s
        self.linear_acceleration = 100.0    # mm/s2
        # Coordinate related
        self.coordinate = {}
        # Rotate related
        self.rotate = self
        self.move_state = False
        # Gripper related
        self.grip = Gripper()
        # State light
        self.statelight = None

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
        logger.error("Robot raise error: [%s]code %s: %s" % (error_type, error_code, error_msg))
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
        self.robot = omni.Driver()
        return RobotErrorType.RobotError_SUCC

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.disconnect()

    def connect(self):
        """
            链接机械臂

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            robot_mode = omni.ONLINE
            if "mode" in self.config.keys():
                robot_mode = self.config["mode"]
            robot_parameters = None
            if "parameters" in self.config.keys():
                robot_parameters = self.config["parameters"]
            if self.robot.isInitialized != omni.INITIALIZED:
                self.robot.load("RS5", mode=robot_mode, parameters=robot_parameters)
                if 'inborn_gripper' in self.config.keys():
                    inborn_gripper = self.config["inborn_gripper"]
                    if inborn_gripper is not None:
                        self.grip.load(self.robot, inborn_gripper)
                self.statelight = self.robot.statelight
            self.connected = True
            return RobotErrorType.RobotError_SUCC
        except omni.OmniError as err:
            self.robot.finalize()
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def disconnect(self):
        """
            断开机械臂链接

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.robot_shutdown()
        self.connected = False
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
        try:
            self.robot.finalize()
        except omni.OmniError as err:
            logger.warning("Disconnect robot with error: %s" % err.message)
        finally:
            return RobotErrorType.RobotError_SUCC

    # 2024.05.22 sjhuang add
    def robot_stop(self):
        """
            停止当前机械臂运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            self.robot.stop()
        except omni.OmniError as err:
            logger.warning("Stop robot with error: %s" % err.message)
        finally:
            return RobotErrorType.RobotError_SUCC

    # 2023.11.14 nyz add
    def get_robot_info(self, model):
        return RobotInfo.__dict__[model]

    def check_event(self):
        """
            检查机械臂是否发生异常事件
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise self.last_error
        if not self.connected:
            self.raise_error(RobotErrorType.RobotError_NoLink, 0, "Robot disconnected")

    def reset_event(self):
        """
            重置机械臂异常
        """
        # 清除机械臂错误
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            try:
                if self.last_error.error_type == RobotEventType.RobotEvent_collision \
                        or self.last_error.error_type == RobotEventType.RobotEvent_softEmergency:
                    self.robot.recover()
                if self.last_error.error_type == RobotEventType.RobotEvent_armCanbusError:
                    # Finalize
                    self.robot.finalize()
                    # Reload
                    robot_mode = omni.ONLINE
                    if "mode" in self.config.keys():
                        robot_mode = self.config["mode"]
                    robot_parameters = None
                    if "parameters" in self.config.keys():
                        robot_parameters = self.config["parameters"]
                    if self.robot.isInitialized != omni.INITIALIZED:
                        self.robot.load("RS5", mode=robot_mode, parameters=robot_parameters)
                        if 'inborn_gripper' in self.config.keys():
                            inborn_gripper = self.config["inborn_gripper"]
                            self.grip.load(self.robot, inborn_gripper)
            except omni.OmniError as err:
                print("reset_event: %s" % repr(err))
                # self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)
            finally:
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
        try:
            self.robot.set_event_callback(self.robot_event_callback)
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        callback_event = {
            'type': event["event_type"],
            'code': event["error_code"],
            'content': event["content"]
        }
        if callback_event['type'] == omni.EVENT_COLLISION:
            callback_event['type'] = RobotEventType.RobotEvent_collision
        if callback_event['type'] == omni.EVENT_DISCONNECTED:
            callback_event['type'] = RobotEventType.RobotEvent_armCanbusError
        if callback_event['type'] == omni.EVENT_ESTOP:
            callback_event['type'] = RobotEventType.RobotEvent_softEmergency
        if callback_event['type'] not in RobotEventType.NoError:
            self.last_error = RobotError(callback_event['type'], callback_event['code'], callback_event['content'])
        else:
            self.last_event = RobotEvent(callback_event['type'], callback_event['code'], callback_event['content'])
        # 外部回调
        if callable(self.callback):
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
            设置面板IO状态（该机械臂无效）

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
        self.joint_acceleration = maxacc
        return RobotErrorType.RobotError_SUCC

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :params maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.joint_velocity = maxvel
        return RobotErrorType.RobotError_SUCC

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :params maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.linear_acceleration = maxacc
        return RobotErrorType.RobotError_SUCC

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :params maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.linear_velocity = maxvel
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
        try:
            joint_ids = self.robot.get_joint_ids()
            if not omni.CheckTypes.is_list_of_numbers(joints, len(joint_ids)):
                self.raise_error(RobotErrorType.RobotError_ERROR_ARGS, 0, "Illegal joints size")
            joints = [math.degrees(joints[0]), joints[1] * 1000, math.degrees(joints[2]),
                      math.degrees(joints[3]), math.degrees(joints[4])]
            if index is None:
                self.robot.move_joints(joint_ids, joints, self.joint_velocity, self.joint_acceleration, block)
            else:
                joint_id = joint_ids[index]
                joint = joints[index]
                self.robot.move_joints(int(joint_id), joint, self.joint_velocity, self.joint_acceleration, block)
            return RobotErrorType.RobotError_SUCC
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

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
        self.check_event()
        try:
            matrix = OrientationMethod.quaternion_matrix(ori)
            point = omni.Point3D.fromlist([axis * 1000 for axis in pos])
            euler = OrientationMethod.euler_from_matrix(matrix)
            c_point, c_euler = self.robot.get_endpos()
            o_point = c_point - point
            if o_point.module() < 4 or abs(o_point.z) > 4:
                self.robot.move_endpos([axis * 1000 for axis in pos],
                                       euler, self.linear_velocity, self.linear_acceleration, block)
            else:
                self.robot.movel([axis * 1000 for axis in pos],
                                 euler, self.linear_velocity, self.linear_acceleration, block)
            return RobotErrorType.RobotError_SUCC
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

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
            joint_ids = self.robot.get_joint_ids()
            if not omni.CheckTypes.is_list_of_numbers(joints, len(joint_ids)):
                self.raise_error(RobotErrorType.RobotError_ERROR_ARGS, 0, "Illegal joints size")
            joints = [math.degrees(joints[0]), joints[1] * 1000, math.degrees(joints[2]),
                      math.degrees(joints[3]), math.degrees(joints[4])]
            point, euler = self.robot.kinematics.forward(joints)
            matrix = OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw)
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            # 2023.11.17 add by nyz
            joints = [math.radians(joints[0]), joints[1] / 1000, math.radians(joints[2]),
                      math.radians(joints[3]), math.radians(joints[4])]
            # 2023.11.17 add end
            result = {'joint': joints, 'pos': [axis / 1000 for axis in point.tolist()], 'ori': quaternion}
            return result
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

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
            joint_ids = self.robot.get_joint_ids()
            if not omni.CheckTypes.is_list_of_numbers(joints, len(joint_ids)):
                self.raise_error(RobotErrorType.RobotError_ERROR_ARGS, 0, "Illegal joints size")
            joints = [math.degrees(joints[0]), joints[1] * 1000, math.degrees(joints[2]),
                      math.degrees(joints[3]), math.degrees(joints[4])]
            matrix = OrientationMethod.quaternion_matrix(ori)
            euler = OrientationMethod.euler_from_matrix(matrix)
            joints = self.robot.kinematics.inverse([axis * 1000 for axis in pos], euler, previews=joints)
            joints = [math.radians(joints[0]), joints[1] / 1000, math.radians(joints[2]),
                      math.radians(joints[3]), math.radians(joints[4])]
            result = {'joint': joints, 'pos': pos, 'ori': ori}
            return result
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def set_vel(self, vel):
        """
            设置示教速度

            :params vel: 示教速度
        """
        pass

    def set_rotate(self, direction, angle):
        """
            转动姿态

            :params direction: 转动方向
            :params angle: 转动角度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        try:
            self.move_state = True
            current_waypoint = self.get_current_waypoint()
            if direction == "rx":
                offset_angle = [angle, 0.0, 0.0]
            elif direction == "ry":
                offset_angle = [0.0, angle, 0.0]
            elif direction == "rz":
                offset_angle = [0.0, 0.0, angle]
            else:
                offset_angle = [0.0, 0.0, 0.0]
            matrix_origin = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
            matrix_offset = OrientationMethod.euler_matrix(offset_angle[0], offset_angle[1], offset_angle[2])
            matrix = numpy.dot(numpy.array(matrix_origin), numpy.array(matrix_offset))
            ori = OrientationMethod.quaternion_from_matrix(matrix)
            waypoint = self.inverse_kin(current_waypoint['joint'], current_waypoint['pos'], ori)
            return self.move_joint(waypoint['joint'], waypoint['pos'], waypoint['ori'], block=False)
        except RobotError as err:
            raise err
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Base, RobotErrorType.RobotError_Base, repr(err))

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

    def stop(self):
        """
            结束示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.stop_motion()

    def stop_motion(self):
        """
            停止示教运动

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.check_event()
        try:
            self.robot.stop()
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)
        finally:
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
        joints = self.robot.get_joints(self.robot.get_joint_ids())
        point, euler = self.robot.get_endpos()
        matrix = OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw)
        quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        joints = [math.radians(joints[0]), joints[1] / 1000, math.radians(joints[2]),
                  math.radians(joints[3]), math.radians(joints[4])]
        return {'joint': joints, 'pos': [axis / 1000 for axis in point.tolist()], 'ori': quaternion}

    def get_robot_state(self):
        """
            获取机械臂当前状态

            :return 机械臂当前状态
                    机械臂当前停止:RobotStatus.Stopped
                    机械臂当前运行:RobotStatus.Running
                    机械臂当前暂停:RobotStatus.Paused
                    机械臂当前暂停:RobotStatus.Error
        """
        motion_status = self.robot.motion_status.status
        if motion_status.run != omni.ST_NONE:
            return RobotStatus.Running
        elif motion_status.run == omni.ST_NONE and motion_status.quiescence == omni.ST_PAUSE:
            return RobotStatus.Paused
        elif motion_status.error != omni.XIMAGING_OK:
            return RobotStatus.Error
        elif not motion_status.ready:
            return RobotStatus.Release
        else:
            return RobotStatus.Stopped

    def get_max_value(self, direction, work_radius, vel):
        """
            计算机械臂XYZ平移最大值时的关节角度

            :param direction: 方向
            :param work_radius: 工作半径
            :param vel: 速度

            :return 最大值时关节角度
        """
        # 获取当前位置
        current_waypoint = self.get_current_waypoint()
        rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
        rotation_matrix[0][3] = current_waypoint["pos"][0]
        rotation_matrix[1][3] = current_waypoint["pos"][1]
        rotation_matrix[2][3] = current_waypoint["pos"][2]

        rate_offset = 1.0
        if vel > 30:
            rate_offset = 0.3
        elif 10 <= vel <= 30:
            rate_offset = vel / 100
        elif 1 < vel < 10:
            rate_offset = 0.05
        else:
            rate_offset = 0.02

        if not self.coordinate:
            # 分类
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
        ik_result = self.inverse_kin(current_waypoint['joint'], pos, quaternion)
        if ik_result is not None:
            return {'joint': ik_result["joint"], 'pos': pos, 'ori': quaternion}
        else:
            return {'joint': current_waypoint["joint"],
                    'pos': [current_waypoint['pos'][0], current_waypoint['pos'][1], current_waypoint['pos'][2]],
                    'ori': current_waypoint['ori']}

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
