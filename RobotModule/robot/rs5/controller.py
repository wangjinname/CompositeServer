# -*- coding: utf-8 -*-
# Thirdparty
import math
import time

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
    rs5["lower"] = '[-359.9, -0.0005, -119.0, -179.9, -359.9]'
    rs5["upper"] = '[359.9, 0.475, 119.0, 179.9, 359.9]'
    rs5["work_radius"] = '0.6'
    rs5["euler_degree_freedom"] = '1'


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
            raise RobotError(RobotErrorType.RobotError_Assert, "Unsupported inborn gripper")
        self.robot = robot
        self.robot.load_EOAT(EOAT)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, **kwargs):
        """
            Initialize inborn gripper.

            :param kwargs:
                velocity: Initialization velocity
                velocity_rotary: Initialization velocity for rotary

            :return:
        """
        velocity = None
        if "velocity" in kwargs.keys():
            velocity = kwargs["velocity"]

        velocity_rotary = None
        if "velocity_rotary" in kwargs.keys():
            velocity_rotary = kwargs["velocity_rotary"]

        try:
            self.robot.emit_EOAT_signal("initialize", args={})
            if self.EOAT == "DHCAN":
                # 确认抓手初始化状态
                start = time.monotonic()
                while True:
                    gripper_status = self.robot.emit_EOAT_signal("get_gripper_initialize_status", args={})
                    if gripper_status == 0x02:
                        logger.info("%s Initializing" % self.EOAT)
                        break
                    if time.monotonic() - start > 3.0:
                        logger.warning("%s Initialization status is not changed" % self.EOAT)
                        break
                    time.sleep(0.1)
            else:
                time.sleep(0.5)
            # 等待初始化完成
            while True:
                error_status = self.robot.emit_EOAT_signal("get_error_status", args={})
                if error_status:
                    raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                     "%s initialization falied with error: %s" % (self.EOAT, error_status))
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
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def finalize(self):
        """
            Finalize inborn gripper.

            :return:
        """
        try:
            self.robot.unload_EOAT()
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def set_gripper_force(self, force):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_gripper_force", args={"force": force})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def set_gripper_position(self, position, block=True):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value
            :param block: Is blocked motion

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_gripper_position", args={"position": position})
            if self.EOAT == "DHCAN":
                # 确认抓手运动开始
                start = time.monotonic()
                while True:
                    gripper_status = self.robot.emit_EOAT_signal("get_gripper_status", args={})
                    if gripper_status == 0x00:
                        logger.info("%s Moving" % self.EOAT)
                        break
                    if time.monotonic() - start > 0.2:
                        logger.warning("%s Movement status is not changed" % self.EOAT)
                        break
                    time.sleep(0.1)
            else:
                time.sleep(0.2)

            if block:
                while True:
                    error_status = self.robot.emit_EOAT_signal("get_error_status", args={})
                    if error_status:
                        raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                         "%s initialization falied with error: %s" % (self.EOAT, error_status))
                    status = self.robot.emit_EOAT_signal("get_gripper_status", args={})
                    if status != 0x00:
                        break
                    time.sleep(0.01)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def set_gripper_velocity(self, velocity):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_gripper_velocity", args={"velocity": velocity})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    # For Rotary gripper
    def set_rotary_position(self, position, block=True):
        """
            Set rotary position, position unit is degree(°).

            :param position: Position value
            :param block: Is blocked motion

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_rotary_position", args={"position": position})
            if block:
                while True:
                    error_status = self.robot.emit_EOAT_signal("get_error_status", args={})
                    if error_status:
                        raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                         "%s initialization falied with error: %s" % (self.EOAT, error_status))
                    status = self.robot.emit_EOAT_signal("get_rotary_status", args={})
                    if status != 0x00:
                        break
                    time.sleep(0.01)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def set_rotary_velocity(self, velocity):
        """
            Set rotary velocity, rotary will move base this velocity.

            :param velocity: Velocity value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_rotary_velocity", args={"velocity": velocity})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def set_rotary_force(self, force):
        """
            Set rotary force, rotary will rotate with this force until blocked.

            :param force: Force value

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("set_rotary_force", args={"force": force})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def rotary_stop(self):
        """
            Rotary stop.
            The stop process is a planned stop with a maximum duration of 0.5 seconds.

            :return:
        """
        try:
            self.robot.emit_EOAT_signal("rotary_stop", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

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
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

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
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position
        """
        try:
            return self.robot.emit_EOAT_signal("get_gripper_position", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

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
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    # For Rotary gripper
    def get_rotary_initialize_status(self):
        """
            Get rotary initialize status, check rotary is initialized or not.

            :return: Initialize status
        """
        try:
            return self.robot.emit_EOAT_signal("get_rotary_initialize_status", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def get_rotary_position(self):
        """
            Get rotary position.

            :return: Gripper position
        """
        try:
            return self.robot.emit_EOAT_signal("get_rotary_position", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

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
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)


# /********************************************************************************************************************/
# /*****************************************      RS5 Scan Code Controller      ***************************************/
# /********************************************************************************************************************/
def _check_event(func):
    """
        事件检查修饰器
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], ScanCode):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            raise AssertError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        _self.check_event()
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class ScanCode(object):
    SUPPORTED = ["ScanHome"]

    def __init__(self):
        self.assembly = None
        self.robot = None
        # 错误记录
        self.last_error = None
        # 回调方法
        self.callback_model = None
        self.callback = None

    def load(self, robot, assembly):
        """
            Load assembly

            :param robot: Robot handle
            :param assembly: assembly of Robot
        """
        self.assembly = assembly
        if self.assembly not in self.SUPPORTED:
            raise RobotError(RobotErrorType.RobotError_Assert, "Unsupported inborn %s" % assembly)
        self.robot = robot
        self.robot.load_assembly(assembly)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, **kwargs):
        """
            Initialize inborn scan code.

            :param kwargs: None

            :return:
        """
        try:
            self.robot.emit_assembly_signal(self.assembly, "initialize", args={})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def finalize(self):
        """
            Finalize inborn scan code.

            :return:
        """
        try:
            self.robot.unload_assembly(self.assembly)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    @_check_event
    def scan(self, block=False, timeout=5):
        """
            Barcode Scan

            :param block: Is waiting code result or not
            :param timeout: Scan code timed out

            :return:
        """
        try:
            return self.robot.emit_assembly_signal(self.assembly, "scan", {"block": block, "timeout": timeout})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    @_check_event
    def get_scan(self, timeout=5):
        """
            Get scan result

            :param timeout: Scan code timed out

            :return:
        """
        try:
            return self.robot.emit_assembly_signal(self.assembly, "get_scan", {"timeout": timeout})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    @_check_event
    def stop_scan(self):
        """
            Get scan result

            :return:
        """
        try:
            return self.robot.emit_assembly_signal(self.assembly, "stop_scan", {})
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240820
    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

    # Add by sjhuang 20240718
    def peripheral_reset(self):
        """
            外围设备事件重置

            :return:
        """
        # 清除错误
        pass

    def enable_peripheral_event(self):
        """
            使能事件回调

            :return:
        """
        pass

    def peripheral_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        pass

    def peripheral_register_callback(self, model, callback):
        """
            注册事件回调

            :param model: 外围设备名称
            :param callback: 回调方法句柄

            :return:
        """
        self.callback_model = model
        self.callback = callback
    # Add by sjhuang 20241105 end


# /********************************************************************************************************************/
# /*******************************************      RS5 Robot Controller      *****************************************/
# /********************************************************************************************************************/
class RS5(object):
    def __init__(self, config):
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
        # Robot handle
        self.robot = None
        # Motion related
        self.joint_velocity = 2.6           # degree/s
        self.joint_acceleration = 3.5       # degree/s2
        self.linear_velocity = 0.18         # mm/s
        self.linear_acceleration = 0.20     # mm/s2
        # Coordinate related
        self.coordinate = {}
        # Rotate related
        self.rotate = self
        self.move_state = False
        # Gripper related
        self.grip = Gripper()
        # Scan Code related
        self.scan_code = ScanCode()
        # State light
        self.statelight = None
        # Calibration flag

    def __del__(self):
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
        self.robot = omni.Driver()

    def uninitialize(self):
        """
            反初始化机械臂控制库

            :return:
        """
        self.disconnect()

    def connect(self):
        """
            链接机械臂

            :return:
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
                if 'inborn_scan_code' in self.config.keys():
                    inborn_scan_code = self.config["inborn_scan_code"]
                    if inborn_scan_code is not None:
                        self.scan_code.load(self.robot, inborn_scan_code)
                self.statelight = self.robot.statelight
            self.connected = True
        except omni.OmniError as err:
            self.robot.finalize()
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, err.message)

    def disconnect(self):
        """
            断开机械臂链接

            :return:
        """
        self.robot_shutdown()
        self.connected = False

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return:
        """
        pass

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return:
        """
        try:
            self.robot.finalize()
        except omni.OmniError as err:
            logger.warning("Disconnect robot with error: %s" % err.message)

    # 2024.05.22 sjhuang add
    def robot_stop(self):
        """
            停止当前机械臂运动

            :return:
        """
        try:
            self.robot.stop()
        except omni.OmniError as err:
            logger.warning("Stop robot with error: %s" % err.message)

    def check_event(self):
        """
            检查机械臂是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_Disconnected, "Robot disconnected")

    def reset_event(self):
        """
             重置机械臂异常

             :return:
         """
        # 清除机械臂错误
        if self.last_error is not None:
            try:
                if self.last_error.message_code == RobotErrorType.RobotError_Disconnected:
                    # Finalize
                    try:
                        self.robot.finalize()
                    except omni.OmniError as err:
                        logger.warning(err.message)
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
                            if inborn_gripper is not None:
                                self.grip.load(self.robot, inborn_gripper)
                        if 'inborn_scan_code' in self.config.keys():
                            inborn_scan_code = self.config["inborn_scan_code"]
                            if inborn_scan_code is not None:
                                self.scan_code.load(self.robot, inborn_scan_code)
                        # 重新绑定事件
                        self.robot.set_event_callback(self.robot_event_callback)
                else:
                    self.robot.recover()
                self.last_error = None
            except omni.OmniError as err:
                print("reset_event: %s" % repr(err))

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    def enable_robot_event(self):
        """
            使能事件回调

            :return:
        """
        try:
            self.robot.set_event_callback(self.robot_event_callback)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, err.message)

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        callback_event = {
            'type': event["event_type"],
            'content': event["content"]
        }
        if callback_event['type'] == omni.EVENT_COLLISION:
            callback_event['type'] = RobotErrorType.RobotError_Collision
        elif callback_event['type'] == omni.EVENT_DISCONNECTED:
            callback_event['type'] = RobotErrorType.RobotError_Disconnected
        elif callback_event['type'] == omni.EVENT_ESTOP:
            callback_event['type'] = RobotErrorType.RobotError_EmergencyStop
        else:
            callback_event['type'] = RobotErrorType.RobotError_ExecuteError
        self.last_error = RobotError(callback_event['type'], callback_event['content'])
        # 外部回调
        if callable(self.callback):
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
        self.joint_acceleration = maxacc * 360 / math.pi

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :param maxvel: 关节运动最大速度

            :return:
        """
        self.joint_velocity = maxvel * 360 / math.pi

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :param maxacc: 末端直线运动加速度

            :return:
        """
        self.linear_acceleration = maxacc * 1000

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :param maxvel: 末端直线运动速度

            :return:
        """
        self.linear_velocity = maxvel * 1000

    def move_joint(self, joints, pos, ori, block=True, index=None, stepping=False, advance=False, teaching=False):
        """
            机械臂轴动

            :param joints: 关节目标
            :param pos: 位置目标[x, y, z]
            :param ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :param block: 运动是否阻塞
            :param index: 关节序号
            :param stepping: 是否步进运动
            :param advance: 是否提前结束运动
            :param teaching: 是否是示教运动

            :return:
        """
        self.check_event()
        try:
            # if teaching:
            #     self.robot.pause_collision()
            joint_ids = self.robot.get_joint_ids()
            if not omni.CheckTypes.is_list_of_numbers(joints, len(joint_ids)):
                raise RobotError(RobotErrorType.RobotError_IllegalParams, "Illegal joints size")
            joints = [math.degrees(joints[0]), joints[1] * 1000, math.degrees(joints[2]),
                      math.degrees(joints[3]), math.degrees(joints[4])]
            if index is None or not isinstance(index, list):
                self.robot.move_joints(joint_ids, joints, velocity=self.joint_velocity,
                                       acceleration=self.joint_acceleration, block=block, advance=advance)
            else:
                joint_ids_avaliable = []
                joints_avaliable = []
                for i in range(len(index)):
                    if abs(index[i]):
                        joint_ids_avaliable.append(joint_ids[i])
                        joints_avaliable.append(joints[i])
                # self.robot.move_joints(joint_ids_avaliable, joints_avaliable,
                #                        velocity=self.joint_velocity, acceleration=self.joint_acceleration,
                #                        block=block, advance=advance)
                if '2' in joint_ids_avaliable or stepping:
                    self.robot.move_joints(joint_ids_avaliable, joints_avaliable,
                                           self.joint_velocity, self.joint_acceleration,
                                           block=block, advance=advance)
                else:
                    self.robot.movej(joint_ids_avaliable, joints_avaliable,
                                     self.joint_velocity, self.joint_acceleration,
                                     block=block, advance=False)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)
        # finally:
        #     if teaching:
        #         self.robot.resume_collision()

    def move_line(self, joints, pos, ori, block=True, stepping=False, advance=False, teaching=False):
        """
            机械臂保持当前姿态直线运动

            :param joints: 关节目标
            :param pos: 位置目标[x, y, z]
            :param ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]
            :param block: 运动是否阻塞
            :param stepping: 是否步进运动
            :param advance: 是否提前结束运动
            :param teaching: 是否是示教运动

            :return:
        """
        self.check_event()
        try:
            # if teaching:
            #     self.robot.pause_collision()
            matrix = OrientationMethod.quaternion_matrix(ori)
            point = omni.Point3D.fromlist([axis * 1000 for axis in pos])
            euler = OrientationMethod.euler_from_matrix(matrix)
            c_point, c_euler = self.robot.get_endpos()
            o_point = c_point - point
            # self.robot.move_endpos([axis * 1000 for axis in pos],
            #                        euler, self.linear_velocity, self.linear_acceleration, block)
            if o_point.module() < 2 or abs(o_point.z) > 2 or stepping:
                self.robot.move_endpos([axis * 1000 for axis in pos],
                                       euler, self.linear_velocity, self.linear_acceleration,
                                       block=block, advance=False)
            else:
                self.robot.movel([axis * 1000 for axis in pos],
                                 euler, self.linear_velocity, self.linear_acceleration,
                                 block=block, advance=False)
            # joints = [math.degrees(joints[0]), joints[1] * 1000, math.degrees(joints[2]),
            #           math.degrees(joints[3]), math.degrees(joints[4])]
            # self.robot.movej(self.robot.get_joint_ids(), joints, self.joint_velocity, self.joint_acceleration, block)
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)
        # finally:
        #     if teaching:
        #         self.robot.resume_collision()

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
        try:
            joint_ids = self.robot.get_joint_ids()
            if not omni.CheckTypes.is_list_of_numbers(joints, len(joint_ids)):
                raise RobotError(RobotErrorType.RobotError_IllegalParams, "Illegal joints size")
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
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def inverse_kin(self, joints, pos, ori):
        """
            逆解

            :param joints: 关节目标
            :param pos: 位置目标[x, y, z]
            :param ori: 姿态目标[w, x, y, z]或[q1, q2, q3, q4]

            :return:
                解算后的位姿信息，
                    六个关节角 {'joint': [],
                    位置 'pos': []
                    姿态 'ori': []}
        """
        try:
            joint_ids = self.robot.get_joint_ids()
            if not omni.CheckTypes.is_list_of_numbers(joints, len(joint_ids)):
                raise RobotError(RobotErrorType.RobotError_IllegalParams, "Illegal joints size")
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
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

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
            self.move_line(joints, pos, ori, block=False, teaching=True)
        elif move_type == "MoveJ":
            self.move_state = True
            self.move_joint(joints, pos, ori, block=False, index=index, teaching=True)
        elif move_type == "MoveRotate":
            self.move_state = True
            self.move_joint(joints, pos, ori, block=False, teaching=True)

    def stop(self):
        """
            结束示教运动

            :return:
        """
        self.stop_motion()

    def stop_motion(self):
        """
             停止示教运动

             :return:
        """
        self.check_event()
        try:
            self.robot.stop()
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)
        finally:
            self.move_state = False
            # self.robot.resume_collision()

    # ///////////////////////////////////////////////////////////
    # State function declarations
    # ///////////////////////////////////////////////////////////
    def get_current_waypoint(self):
        """
            获取机械臂当前位姿信息

            :return: 当前位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        joints = self.robot.get_joints(self.robot.get_joint_ids())
        joints = [math.radians(joints[0]), joints[1] / 1000, math.radians(joints[2]),
                  math.radians(joints[3]), math.radians(joints[4])]
        try:
            point, euler = self.robot.get_endpos()
            matrix = OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw)
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            return {'joint': joints, 'pos': [axis / 1000 for axis in point.tolist()], 'ori': quaternion}
        except omni.OmniError:
            matrix = OrientationMethod.euler_matrix(0.0, 0.0, 0.0)
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            return {'joint': joints, 'pos': [0.0, 0.0, 0.0], 'ori': quaternion}

    def get_robot_state(self):
        """
            获取机械臂当前状态

            :return:
                机械臂当前状态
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

            :return: 最大值时关节角度
        """
        self.check_event()
        try:
            # 工作范围
            joints = self.robot.get_joints(self.robot.get_joint_ids())
            if not self.coordinate or self.coordinate['coord_type'] == RobotCoordType.Base_Coordinate:
                point, euler, edge_joints = self.robot.kinematics.get_edge_point(joints, direction.lower())
            else:
                # Calc by tool coordinate
                point, euler, edge_joints = self.robot.kinematics.get_edge_point(joints, direction.lower(), 1)
            matrix = OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw)
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            edge_joints = [math.radians(edge_joints[0]), edge_joints[1] / 1000,
                           math.radians(edge_joints[2]), math.radians(edge_joints[3]),
                           math.radians(edge_joints[4])]
            return {'joint': edge_joints, 'pos': [axis / 1000 for axis in point.tolist()], 'ori': quaternion}
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def get_stepping_value(self, steps):
        """
            计算机械臂步进值

            :param steps: 步进距离, {'joint': [0.0, 0.0, 0.0, 0.0, 0.0],
                'pos': [0.0005, 0, 0], 'ori': [1.0, 0.0, 0.0, 0.0]}

            :return: 步进后的目标位置
        """
        # 格式转换
        pos = [axis * 1000 for axis in steps['pos']]
        point = omni.Point3D.fromlist(pos)
        matrix = OrientationMethod.quaternion_matrix(steps['ori'])
        euler = omni.Euler.fromlist(OrientationMethod.euler_from_matrix(matrix))
        # 获取当前末端位姿
        joints = self.robot.get_joints(self.robot.get_joint_ids())
        # 步进距离计算
        if not self.coordinate or self.coordinate['coord_type'] == RobotCoordType.Base_Coordinate:
            point, euler, stepping_joints = self.robot.kinematics.get_stepping_point(joints, point, euler)
        else:
            # Calc by tool coordinate
            point, euler, stepping_joints = self.robot.kinematics.get_stepping_point(joints, point, euler, 1)
        matrix = OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw)
        quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        stepping_joints = [math.radians(stepping_joints[0]), stepping_joints[1] / 1000,
                           math.radians(stepping_joints[2]), math.radians(stepping_joints[3]),
                           math.radians(stepping_joints[4])]
        return {'joint': stepping_joints, 'pos': [axis / 1000 for axis in point.tolist()], 'ori': quaternion}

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
    # Hold/Release function declarations
    # ///////////////////////////////////////////////////////////
    def release(self):
        try:
            self.robot.release(self.robot.get_joint_ids())
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def hold(self):
        try:
            self.robot.hold(self.robot.get_joint_ids())
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    # ///////////////////////////////////////////////////////////
    # Identify function declarations
    # ///////////////////////////////////////////////////////////
    def teaching_identify(self):
        try:
            self.robot.teaching_identify()
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    def collision_identify(self):
        try:
            self.robot.collision_identify()
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)

    # ///////////////////////////////////////////////////////////
    # Calibration function declarations
    # ///////////////////////////////////////////////////////////
    def calibrate(self):
        """
            校准机械臂关节，RS5机械臂固定校准2轴

            :return:
        """
        try:
            self.robot.calibrate([2])
        except omni.OmniError as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, err.message)
