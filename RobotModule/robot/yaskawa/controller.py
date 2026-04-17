# -*- coding: utf-8 -*-
import copy
import numpy
import time
import platform
import math
import os
import ctypes
import ctypes.wintypes
from ctypes import *

# Location
from ..defines import *

# Utils
from Utils.unit import OrientationMethod
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('yaskawa')

sysstr = platform.system()
if sysstr == "Windows":
    YMCONNECT_DLL = os.path.join(os.path.dirname(__file__), "YMConnect_1_1_8_Windows", "Release", "YMConnect.dll")
else:
    YMCONNECT_DLL = os.path.join(os.path.dirname(__file__), "YMConnect_1_1_9_Linux", "libYMConnect.so")

try:
    ymconnect = ctypes.CDLL(YMCONNECT_DLL)
except Exception as e:
    logger.error(f"Failed to load YMConnect DLL: {e}")
    ymconnect = None


# /********************************************************************************************************************/
# /****************************************      Yaskawa Robot Info      **********************************************/
# /********************************************************************************************************************/
class RobotInfo:
    gp25 = dict()
    gp25["axis_number"] = '6'
    gp25["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gp25["lower"] = '[-170.0, -90.0, -150.0, -180.0, -120.0, -360.0]'
    gp25["upper"] = '[170.0, 90.0, 150.0, 180.0, 120.0, 360.0]'
    gp25["work_radius"] = '1.73'
    gp25["euler_degree_freedom"] = '3'
    
    gp12 = dict()
    gp12["axis_number"] = '6'
    gp12["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gp12["lower"] = '[-170.0, -90.0, -150.0, -180.0, -120.0, -360.0]'
    gp12["upper"] = '[170.0, 90.0, 150.0, 180.0, 120.0, 360.0]'
    gp12["work_radius"] = '1.44'
    gp12["euler_degree_freedom"] = '3'
    
    gp8 = dict()
    gp8["axis_number"] = '6'
    gp8["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    gp8["lower"] = '[-170.0, -90.0, -150.0, -180.0, -120.0, -360.0]'
    gp8["upper"] = '[170.0, 90.0, 150.0, 180.0, 120.0, 360.0]'
    gp8["work_radius"] = '1.02'
    gp8["euler_degree_freedom"] = '3'


# /********************************************************************************************************************/
# /****************************************      Yaskawa Event Defined      ******************************************/
# /********************************************************************************************************************/
class YaskawaEventType:
    YaskawaEvent_None = 999999
    YaskawaEvent_ConnectError = 1
    YaskawaEvent_Disconnect = 2
    YaskawaEvent_Alarm = 3
    YaskawaEvent_EmergencyStop = 4
    YaskawaEvent_ServoOff = 5
    YaskawaEvent_MotionError = 6

    NoError = (YaskawaEvent_None,)

    def __init__(self):
        pass


class YaskawaErrorType:
    YaskawaError_SUCC = 0
    YaskawaError_Base = 2000
    YaskawaError_InitFailed = YaskawaError_Base + 1
    YaskawaError_Uninit = YaskawaError_Base + 2
    YaskawaError_NoLink = YaskawaError_Base + 3
    YaskawaError_Move = YaskawaError_Base + 4
    YaskawaError_LoginFailed = YaskawaError_Base + 5
    YaskawaError_NotLogin = YaskawaError_Base + 6
    YaskawaError_ErrorArgs = YaskawaError_Base + 7

    def __init__(self):
        pass


# 定义SDK接口结构
class YmConnectStructures:
    # 枚举类型
    class ControlGroupId:
        R1 = 1
        R2 = 2
        R3 = 3
        R4 = 4
        R5 = 5
        R6 = 6
        R7 = 7
        R8 = 8
        B1 = 11
        B2 = 12
        B3 = 13
        B4 = 14
        B5 = 15
        B6 = 16
        B7 = 17
        B8 = 18
        S1 = 21
        S2 = 22
        S3 = 23
        S4 = 24
        S5 = 25
        S6 = 26
        S7 = 27
        S8 = 28
        S9 = 29
        S10 = 30
        S11 = 31
        S12 = 32
        S13 = 33
        S14 = 34
        S15 = 35
        S16 = 36
        S17 = 37
        S18 = 38
        S19 = 39
        S20 = 40
        S21 = 41
        S22 = 42
        S23 = 43
        S24 = 44

    class CoordinateType:
        Pulse = 0
        BaseCoordinate = 16
        RobotCoordinate = 17
        ToolCoordinate = 18
        UserCoordinate = 19
        MasterTool = 20
        Undefined = 55
        JointDegrees = 56

    class MoveInterpolationType:
        NoneSelected = 0
        MoveJoint = 1
        MoveLinear = 2
        MoveCircular = 3

    class SpeedType:
        VJ = 0  # Joint speed (percent)
        V = 1   # Linear speed (mm/sec)
        VR = 2  # Rotational speed (deg/sec)

    class KinematicConversions:
        JointAngleToCartesianPos = 0
        PulseToJointAngle = 1
        JointAngleToPulse = 2
        PulseToCartesianPos = 3
        CartesianPosToJointAngle = 4
        CartesianPosToPulse = 5

    class KinematicType:
        Default = 0
        Delta = 1
        Figure = 2

    class FrontOrBack:
        Front = 0
        Back = 1

    class UpperOrLower:
        Upper = 0
        Lower = 1

    class FlipOrNoFlip:
        Flip = 0
        NoFlip = 1

    class AxisAngle:
        LessThan180 = 0
        GreaterThanOrEqual180 = 1

    # 数据结构
    class StatusInfo(ctypes.Structure):
        _fields_ = [
            ("StatusCode", ctypes.c_int),
            ("Message", ctypes.c_char * 256)
        ]

    class Figure(ctypes.Structure):
        _fields_ = [
            ("frontOrBack", ctypes.c_int),
            ("upperOrLower", ctypes.c_int),
            ("flipOrNoFlip", ctypes.c_int),
            ("axisAngles", ctypes.c_int * 8)
        ]

    class PositionData(ctypes.Structure):
        _fields_ = [
            ("coordinateType", ctypes.c_int),
            ("figure", Figure),
            ("toolNumber", ctypes.c_uint32),
            ("userCoordinateNumber", ctypes.c_uint32),
            ("axisData", ctypes.c_double * 8)
        ]

    class ControllerStateData(ctypes.Structure):
        _fields_ = [
            ("cycleMode", ctypes.c_int),
            ("isRunning", ctypes.c_bool),
            ("controlMode", ctypes.c_int),
            ("isInHold", ctypes.c_bool),
            ("isAlarming", ctypes.c_bool),
            ("isErroring", ctypes.c_bool),
            ("isServoOn", ctypes.c_bool)
        ]

    class MotionAccelDecel(ctypes.Structure):
        _fields_ = [
            ("accelRatio", ctypes.c_double),
            ("decelRatio", ctypes.c_double)
        ]

    class Motion(ctypes.Structure):
        _fields_ = [
            ("groupId", ctypes.c_int),
            ("speed", ctypes.c_double),
            ("speedType", ctypes.c_int),
            ("attributes", MotionAccelDecel),
            ("interpolationType", ctypes.c_int),
            ("accuracy", ctypes.c_int),
            ("position", PositionData)
        ]

# 定义SDK函数原型
if ymconnect is not None:
    # 主连接函数
    ymconnect.OpenConnection.restype = ctypes.c_void_p
    ymconnect.OpenConnection.argtypes = [ctypes.c_char_p, ctypes.POINTER(YmConnectStructures.StatusInfo), ctypes.c_uint32, ctypes.c_uint32, ctypes.c_bool, ctypes.c_char_p]
    
    ymconnect.CloseConnection.restype = None
    ymconnect.CloseConnection.argtypes = [ctypes.c_void_p]
    
    # ControlGroupInterface函数
    ymconnect.GetControlGroupInterface.restype = ctypes.c_void_p
    ymconnect.GetControlGroupInterface.argtypes = [ctypes.c_void_p]
    
    ymconnect.ReadPositionData.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.ReadPositionData.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.c_int, ctypes.c_uint8, ctypes.c_uint8, ctypes.POINTER(YmConnectStructures.PositionData)]
    
    # FaultInterface函数
    ymconnect.GetFaultInterface.restype = ctypes.c_void_p
    ymconnect.GetFaultInterface.argtypes = [ctypes.c_void_p]
    
    ymconnect.ClearAllFaults.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.ClearAllFaults.argtypes = [ctypes.c_void_p]
    
    # ControllerStateInterface函数
    ymconnect.GetControllerStateInterface.restype = ctypes.c_void_p
    ymconnect.GetControllerStateInterface.argtypes = [ctypes.c_void_p]
    
    ymconnect.ReadState.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.ReadState.argtypes = [ctypes.c_void_p, ctypes.POINTER(YmConnectStructures.ControllerStateData)]
    
    # KinematicsInterface函数
    ymconnect.GetKinematicsInterface.restype = ctypes.c_void_p
    ymconnect.GetKinematicsInterface.argtypes = [ctypes.c_void_p]
    
    ymconnect.ConvertPosition.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.ConvertPosition.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(YmConnectStructures.PositionData), ctypes.c_int, ctypes.POINTER(YmConnectStructures.PositionData)]
    
    ymconnect.ConvertPositionFromCartesian.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.ConvertPositionFromCartesian.argtypes = [ctypes.c_void_p, ctypes.c_int, ctypes.POINTER(YmConnectStructures.PositionData), ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(YmConnectStructures.PositionData)]
    
    # MotionManagerInterface函数
    ymconnect.GetMotionManagerInterface.restype = ctypes.c_void_p
    ymconnect.GetMotionManagerInterface.argtypes = [ctypes.c_void_p]
    
    ymconnect.AddPointToTrajectory.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.AddPointToTrajectory.argtypes = [ctypes.c_void_p, ctypes.POINTER(YmConnectStructures.Motion), ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p]
    
    ymconnect.MotionStart.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.MotionStart.argtypes = [ctypes.c_void_p]
    
    ymconnect.MotionStop.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.MotionStop.argtypes = [ctypes.c_void_p, ctypes.c_bool]
    
    ymconnect.ClearAllTrajectory.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.ClearAllTrajectory.argtypes = [ctypes.c_void_p]
    
    # ControlCommandsInterface函数
    ymconnect.GetControlCommandsInterface.restype = ctypes.c_void_p
    ymconnect.GetControlCommandsInterface.argtypes = [ctypes.c_void_p]
    
    ymconnect.SetHold.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.SetHold.argtypes = [ctypes.c_void_p, ctypes.c_int]
    
    ymconnect.SetServos.restype = ctypes.POINTER(YmConnectStructures.StatusInfo)
    ymconnect.SetServos.argtypes = [ctypes.c_void_p, ctypes.c_int]

# /********************************************************************************************************************/
# /****************************************      Yaskawa Robot Controller      **************************************/
# /********************************************************************************************************************/
class Yaskawa:
    __client_count = 0

    def __init__(self, config):
        Yaskawa.__client_count += 1
        self.config = config
        self.connected = False
        self.last_error = None
        self.is_estop = False
        self.callback = None
        self.event_enabled = False
        self.coordinate = {}
        self.move_state = False
        self.rotate = self
        self.joint_velocity = 20.0
        self.joint_acceleration = 50.0
        self.linear_velocity = 100.0
        self.linear_acceleration = 500.0
        self.statelight = None
        self.is_calibrated = False
        self.controller = None
        self.control_group_interface = None
        self.fault_interface = None
        self.controller_state_interface = None
        self.kinematics_interface = None
        self.motion_manager_interface = None
        self.control_commands_interface = None

    def __del__(self):
        Yaskawa.__client_count -= 1
        self.uninitialize()

    def get_robot_info(self, model):
        return RobotInfo.__dict__[model]

    def create_context(self):
        return None

    def get_context(self):
        return None

    def initialize(self):
        if ymconnect is None:
            raise RobotError(RobotErrorType.RobotError_LibNotInit, "'YMConnect' library not found")

    def uninitialize(self):
        self.disconnect()

    def connect(self):
        if ymconnect is None:
            raise RobotError(RobotErrorType.RobotError_LibNotInit, "'YMConnect' library not found")

        ip = '127.0.0.1'
        if "ip" in self.config.keys():
            ip = self.config["ip"]
        
        logger.info(f"Connecting to Yaskawa robot at {ip}")
        
        try:
            if not self.connected:
                # 准备状态信息结构
                status_info = YmConnectStructures.StatusInfo()
                
                # 调用OpenConnection连接到机器人
                ip_bytes = ip.encode('utf-8')
                version_bytes = b"1.1.9"
                self.controller = ymconnect.OpenConnection(ip_bytes, ctypes.byref(status_info), 500, 3, True, version_bytes)
                
                if status_info.StatusCode != 0:
                    error_msg = status_info.Message.decode('utf-8')
                    raise RobotError(RobotErrorType.RobotError_ConnectFailed, f"Connect failed: {error_msg}")
                
                if self.controller is None:
                    raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Failed to create controller")
                
                # 获取各个接口
                self.control_group_interface = ymconnect.GetControlGroupInterface(self.controller)
                self.fault_interface = ymconnect.GetFaultInterface(self.controller)
                self.controller_state_interface = ymconnect.GetControllerStateInterface(self.controller)
                self.kinematics_interface = ymconnect.GetKinematicsInterface(self.controller)
                self.motion_manager_interface = ymconnect.GetMotionManagerInterface(self.controller)
                self.control_commands_interface = ymconnect.GetControlCommandsInterface(self.controller)
                
                if not self.control_group_interface or not self.fault_interface or not self.controller_state_interface or not self.kinematics_interface or not self.motion_manager_interface or not self.control_commands_interface:
                    raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Failed to get interfaces")
                
                self.connected = True
                logger.info("Yaskawa robot connected successfully")
        except Exception as e:
            if self.controller:
                ymconnect.CloseConnection(self.controller)
                self.controller = None
            self.control_group_interface = None
            self.fault_interface = None
            self.controller_state_interface = None
            self.kinematics_interface = None
            self.motion_manager_interface = None
            self.control_commands_interface = None
            raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                             f"Login failed with ip: {ip}, error: {str(e)}")

    def disconnect(self):
        if self.connected:
            try:
                self.robot_shutdown()
                if self.controller:
                    ymconnect.CloseConnection(self.controller)
                    self.controller = None
                self.control_group_interface = None
                self.fault_interface = None
                self.controller_state_interface = None
                self.kinematics_interface = None
                self.motion_manager_interface = None
                self.control_commands_interface = None
                self.connected = False
                time.sleep(0.5)
                logger.info("Yaskawa robot disconnected successfully")
            except Exception as e:
                logger.error(f"Disconnect error: {e}")

    def robot_startup(self):
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Robot not connected")

        collision = 6
        if "collision" in self.config.keys():
            collision = self.config["collision"]
        
        tool_dynamics = RobotDefaultParameters.tool_dynamics
        if "payload" in self.config.keys():
            tool_dynamics["payload"] = self.config["payload"]
        if "COM" in self.config.keys():
            tool_dynamics["position"] = self.config["COM"]

        self.check_event()
        self.is_calibrated = False
        time.sleep(0.5)

    def init_profile(self):
        self.check_event()
        pass

    def robot_shutdown(self):
        if self.connected:
            try:
                time.sleep(0.5)
            except Exception as e:
                logger.error(f"Robot shutdown error: {e}")

    def robot_stop(self):
        try:
            self.move_pause()
            self.move_faststop()
        except Exception as e:
            logger.error(f"Robot stop error: {e}")
        self.move_state = False

    def check_event(self):
        if self.last_error is not None:
            raise self.last_error
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "no socket link")

    def reset_event(self):
        if self.last_error is not None:
            self.last_error = None
        
        try:
            if self.connected and self.fault_interface:
                # 调用SDK清除所有错误
                status = ymconnect.ClearAllFaults(self.fault_interface)
                if status and status.contents.StatusCode != 0:
                    error_msg = status.contents.Message.decode('utf-8')
                    logger.error(f"Clear all faults failed: {error_msg}")
                else:
                    logger.info("All faults cleared successfully")
        except Exception as e:
            logger.error(f"Reset event error: {str(e)}")

    def enable_robot_event(self):
        self.event_enabled = True

    def robot_event_callback(self, event):
        if event['type'] == YaskawaEventType.YaskawaEvent_EmergencyStop:
            self.is_estop = True
        elif event['type'] == YaskawaEventType.YaskawaEvent_Disconnect:
            self.disconnect()
        
        if event['type'] not in YaskawaEventType.NoError:
            message = f"Event type{event['type']} code={event.get('code', 'N/A')} msg={event.get('content', '')}"
            self.last_error = RobotError(RobotErrorType.RobotError_Event, message)
            if callable(self.callback):
                self.callback({'type': RobotErrorType.RobotError_Event, 'content': message})

    def robot_register_callback(self, callback):
        self.callback = callback

    def set_robot_event_callback(self, callback):
        pass

    def get_board_io_config(self, io_type=RobotIOType.User_DO):
        self.check_event()
        return []

    def set_io_status(self, io_name, io_value):
        self.check_event()
        pass

    def get_do_name(self, type, io, index):
        self.check_event()
        return f"{type}_{io}_{index}"

    def read_io_status(self, io_name):
        self.check_event()
        return 0

    def get_board_io_status(self, io_type, io_name):
        self.check_event()
        return 0

    def set_board_io_status(self, io_type, io_name, io_value):
        self.check_event()
        pass

    def set_tool_power_type(self, power_type=RobotToolPowerType.OUT_0V):
        self.check_event()
        pass

    def get_tool_power_type(self):
        self.check_event()
        return RobotToolPowerType.OUT_0V

    def set_tool_io_type(self, io_addr=RobotToolIoAddr.TOOL_DIGITAL_IO_0,
                         io_dir=RobotToolDigitalIoDir.IO_OUT):
        self.check_event()
        pass

    def get_tool_power_voltage(self):
        self.check_event()
        return 0.0

    def get_tool_io_status(self, io_name):
        self.check_event()
        return 0

    def set_tool_io_status(self, io_name, io_status):
        self.check_event()
        pass

    def set_joint_acc(self, maxacc):
        self.check_event()
        # 直接更新成员变量，在运动时会传递给Motion结构体
        self.joint_acceleration = maxacc

    def set_joint_vel(self, maxvel):
        self.check_event()
        # 直接更新成员变量，在运动时会传递给Motion结构体
        self.joint_velocity = maxvel

    def set_line_acc(self, maxacc):
        self.check_event()
        # 直接更新成员变量，在运动时会传递给Motion结构体
        self.linear_acceleration = maxacc

    def set_line_vel(self, maxvel):
        self.check_event()
        # 直接更新成员变量，在运动时会传递给Motion结构体
        self.linear_velocity = maxvel

    def move_joint(self, joints, pos, ori, block=True, index=None, stepping=False, advance=False):
        self.check_event()
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Robot not connected")
        
        try:
            # 构造位置数据
            position_data = YmConnectStructures.PositionData()
            position_data.coordinateType = YmConnectStructures.CoordinateType.JointDegrees
            position_data.toolNumber = 0
            position_data.userCoordinateNumber = 0
            for i in range(min(6, len(joints))):
                position_data.axisData[i] = joints[i]
            for i in range(len(joints), 8):
                position_data.axisData[i] = 0.0
            
            # 构造运动数据
            motion = YmConnectStructures.Motion()
            motion.groupId = YmConnectStructures.ControlGroupId.R1
            motion.speed = self.joint_velocity
            motion.speedType = YmConnectStructures.SpeedType.VJ
            motion.attributes.accelRatio = self.joint_acceleration / 100.0
            motion.attributes.decelRatio = self.joint_acceleration / 100.0
            motion.interpolationType = YmConnectStructures.MoveInterpolationType.MoveJoint
            motion.accuracy = -1
            motion.position = position_data
            
            # 清除轨迹
            status = ymconnect.ClearAllTrajectory(self.motion_manager_interface)
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_MoveError, f"Clear trajectory failed: {error_msg}")
            
            # 添加轨迹点
            status = ymconnect.AddPointToTrajectory(self.motion_manager_interface, ctypes.byref(motion), None, None, None)
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_MoveError, f"Add point to trajectory failed: {error_msg}")
            
            # 开始运动
            status = ymconnect.MotionStart(self.motion_manager_interface)
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_MoveError, f"Motion start failed: {error_msg}")
            
            self.move_state = True
            if block:
                time.sleep(0.1)
                while self.move_state:
                    time.sleep(0.1)
                    if self.get_robot_state() != RobotStatus.Running:
                        break
        except Exception as e:
            self.move_state = False
            raise RobotError(RobotErrorType.RobotError_MoveError, f"Move joint error: {str(e)}")

    def move_line(self, joints, pos, ori, block=True, stepping=False, advance=False):
        self.check_event()
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Robot not connected")
        
        try:
            # 构造位置数据
            position_data = YmConnectStructures.PositionData()
            position_data.coordinateType = YmConnectStructures.CoordinateType.BaseCoordinate
            position_data.toolNumber = 0
            position_data.userCoordinateNumber = 0
            for i in range(min(3, len(pos))):
                position_data.axisData[i] = pos[i]
            for i in range(3, min(6, 3 + len(ori))):
                position_data.axisData[i] = ori[i-3]
            for i in range(6, 8):
                position_data.axisData[i] = 0.0
            
            # 构造运动数据
            motion = YmConnectStructures.Motion()
            motion.groupId = YmConnectStructures.ControlGroupId.R1
            motion.speed = self.linear_velocity
            motion.speedType = YmConnectStructures.SpeedType.V
            motion.attributes.accelRatio = self.linear_acceleration / 1000.0  # 转换为比例
            motion.attributes.decelRatio = self.linear_acceleration / 1000.0
            motion.interpolationType = YmConnectStructures.MoveInterpolationType.MoveLinear
            motion.accuracy = -1
            motion.position = position_data
            
            # 清除轨迹
            status = ymconnect.ClearAllTrajectory(self.motion_manager_interface)
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_MoveError, f"Clear trajectory failed: {error_msg}")
            
            # 添加轨迹点
            status = ymconnect.AddPointToTrajectory(self.motion_manager_interface, ctypes.byref(motion), None, None, None)
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_MoveError, f"Add point to trajectory failed: {error_msg}")
            
            # 开始运动
            status = ymconnect.MotionStart(self.motion_manager_interface)
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_MoveError, f"Motion start failed: {error_msg}")
            
            self.move_state = True
            if block:
                time.sleep(0.1)
                while self.move_state:
                    time.sleep(0.1)
                    if self.get_robot_state() != RobotStatus.Running:
                        break
        except Exception as e:
            self.move_state = False
            raise RobotError(RobotErrorType.RobotError_MoveError, f"Move line error: {str(e)}")

    def move_rotate(self, user_coord, rotate_axis, rotate_angle):
        self.check_event()
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Robot not connected")
        
        try:
            self.move_state = True
        except Exception as e:
            self.move_state = False
            raise RobotError(RobotErrorType.RobotError_MoveError, f"Move rotate error: {str(e)}")

    def forward_kin(self, joints):
        self.check_event()
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Robot not connected")
        
        try:
            # 准备关节位置数据
            input_position = YmConnectStructures.PositionData()
            input_position.coordinateType = YmConnectStructures.CoordinateType.JointDegrees
            input_position.toolNumber = 0
            input_position.userCoordinateNumber = 0
            for i in range(min(6, len(joints))):
                input_position.axisData[i] = joints[i]
            for i in range(len(joints), 8):
                input_position.axisData[i] = 0.0
            
            # 准备输出位置数据
            output_position = YmConnectStructures.PositionData()
            
            # 调用SDK正运动学函数
            status = ymconnect.ConvertPosition(self.kinematics_interface, YmConnectStructures.ControlGroupId.R1, ctypes.byref(input_position), YmConnectStructures.KinematicConversions.JointAngleToCartesianPos, ctypes.byref(output_position))
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_KinematicsError, f"Forward kinematics failed: {error_msg}")
            
            # 构建返回结果
            pos = [output_position.axisData[0], output_position.axisData[1], output_position.axisData[2]]
            ori = [output_position.axisData[3], output_position.axisData[4], output_position.axisData[5]]
            
            return {'joint': list(joints), 'pos': pos, 'ori': ori}
        except Exception as e:
            raise RobotError(RobotErrorType.RobotError_KinematicsError, f"Forward kinematics error: {str(e)}")

    def inverse_kin(self, joints, pos, ori, last_joints=None):
        self.check_event()
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Robot not connected")
        
        try:
            # 准备笛卡尔位置数据
            input_position = YmConnectStructures.PositionData()
            input_position.coordinateType = YmConnectStructures.CoordinateType.BaseCoordinate
            input_position.toolNumber = 0
            input_position.userCoordinateNumber = 0
            for i in range(min(3, len(pos))):
                input_position.axisData[i] = pos[i]
            for i in range(3, min(6, 3 + len(ori))):
                input_position.axisData[i] = ori[i-3]
            for i in range(6, 8):
                input_position.axisData[i] = 0.0
            
            # 准备初始关节数据
            prev_angle = (ctypes.c_double * 8)()
            if last_joints:
                for i in range(min(6, len(last_joints))):
                    prev_angle[i] = last_joints[i]
            elif joints:
                for i in range(min(6, len(joints))):
                    prev_angle[i] = joints[i]
            
            # 准备输出关节数据
            output_position = YmConnectStructures.PositionData()
            
            # 调用SDK逆运动学函数
            status = ymconnect.ConvertPositionFromCartesian(self.kinematics_interface, YmConnectStructures.ControlGroupId.R1, ctypes.byref(input_position), YmConnectStructures.KinematicConversions.CartesianPosToJointAngle, YmConnectStructures.KinematicType.Delta, prev_angle, ctypes.byref(output_position))
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_KinematicsError, f"Inverse kinematics failed: {error_msg}")
            
            # 构建返回结果
            result_joints = []
            for i in range(6):
                result_joints.append(output_position.axisData[i])
            
            return result_joints
        except Exception as e:
            raise RobotError(RobotErrorType.RobotError_KinematicsError, f"Inverse kinematics error: {str(e)}")

    def move_stop(self):
        self.check_event()
        try:
            if self.connected and self.motion_manager_interface:
                status = ymconnect.MotionStop(self.motion_manager_interface, True)
                if status and status.contents.StatusCode != 0:
                    error_msg = status.contents.Message.decode('utf-8')
                    logger.error(f"Stop motion failed: {error_msg}")
                else:
                    logger.info("Motion stopped successfully")
        except Exception as e:
            logger.error(f"Move stop error: {str(e)}")
        self.move_state = False

    def move_faststop(self):
        self.check_event()
        try:
            if self.connected and self.motion_manager_interface:
                status = ymconnect.MotionStop(self.motion_manager_interface, True)
                if status and status.contents.StatusCode != 0:
                    error_msg = status.contents.Message.decode('utf-8')
                    logger.error(f"Fast stop failed: {error_msg}")
                else:
                    logger.info("Emergency stop executed successfully")
        except Exception as e:
            logger.error(f"Move faststop error: {str(e)}")
        self.move_state = False

    def move_pause(self):
        self.check_event()
        try:
            if self.connected and self.control_commands_interface:
                status = ymconnect.SetHold(self.control_commands_interface, 1)  # 1 = ON
                if status and status.contents.StatusCode != 0:
                    error_msg = status.contents.Message.decode('utf-8')
                    logger.error(f"Pause motion failed: {error_msg}")
                else:
                    logger.info("Motion paused successfully")
        except Exception as e:
            logger.error(f"Move pause error: {str(e)}")
        self.move_state = False

    def move_continue(self):
        self.check_event()
        try:
            if self.connected and self.control_commands_interface:
                status = ymconnect.SetHold(self.control_commands_interface, 2)  # 2 = OFF
                if status and status.contents.StatusCode != 0:
                    error_msg = status.contents.Message.decode('utf-8')
                    logger.error(f"Continue motion failed: {error_msg}")
                else:
                    logger.info("Motion continued successfully")
                    self.move_state = True
        except Exception as e:
            logger.error(f"Move continue error: {str(e)}")

    def stop_motion(self):
        self.move_pause()
        self.move_faststop()
        self.move_state = False

    def teach_motion_start(self, move_type, joints, pos, ori, index=None):
        self.check_event()
        pass

    def teach_motion(self, queue):
        pass

    def motion_process_is_alive(self):
        return False

    def get_current_waypoint(self):
        self.check_event()
        if not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "Robot not connected")
        
        try:
            # 准备位置数据结构
            position_data = YmConnectStructures.PositionData()
            
            # 调用SDK读取位置数据（关节坐标）
            status = ymconnect.ReadPositionData(self.control_group_interface, YmConnectStructures.ControlGroupId.R1, YmConnectStructures.CoordinateType.JointDegrees, 0, 0, ctypes.byref(position_data))
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_ReadError, f"Read joint position failed: {error_msg}")
            
            # 保存关节数据
            joint = []
            for i in range(6):
                joint.append(position_data.axisData[i])
            
            # 调用SDK读取位置数据（笛卡尔坐标）
            status = ymconnect.ReadPositionData(self.control_group_interface, YmConnectStructures.ControlGroupId.R1, YmConnectStructures.CoordinateType.BaseCoordinate, 0, 0, ctypes.byref(position_data))
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_ReadError, f"Read cartesian position failed: {error_msg}")
            
            # 构建返回结果
            pos = [position_data.axisData[0], position_data.axisData[1], position_data.axisData[2]]
            ori = [position_data.axisData[3], position_data.axisData[4], position_data.axisData[5]]
            
            return {'joint': joint, 'pos': pos, 'ori': ori}
        except Exception as e:
            raise RobotError(RobotErrorType.RobotError_ReadError, f"Get current waypoint error: {str(e)}")

    def get_robot_state(self):
        self.check_event()
        if not self.connected:
            return RobotStatus.Stopped
        
        try:
            # 准备状态数据结构
            controller_state = YmConnectStructures.ControllerStateData()
            
            # 调用SDK读取状态数据
            status = ymconnect.ReadState(self.controller_state_interface, ctypes.byref(controller_state))
            if status and status.contents.StatusCode != 0:
                error_msg = status.contents.Message.decode('utf-8')
                raise RobotError(RobotErrorType.RobotError_ReadError, f"Read robot state failed: {error_msg}")
            
            # 根据SDK返回的状态映射到RobotStatus
            if controller_state.isErroring or controller_state.isAlarming:
                return RobotStatus.Error
            elif controller_state.isRunning:
                return RobotStatus.Running
            elif controller_state.isInHold:
                return RobotStatus.Paused
            else:
                return RobotStatus.Stopped
        except Exception as e:
            logger.error(f"Get robot state error: {str(e)}")
            return RobotStatus.Stopped

    def get_max_value(self, direction, work_radius, vel):
        self.check_event()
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
        self.check_event()
        current_waypoint = self.get_current_waypoint()
        
        if self.coordinate is not None and self.coordinate['coord_type'] != RobotCoordType.Base_Coordinate:
            rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
            rotation_matrix[0][3] = current_waypoint["pos"][0]
            rotation_matrix[1][3] = current_waypoint["pos"][1]
            rotation_matrix[2][3] = current_waypoint["pos"][2]
            
            offset_matrix = OrientationMethod.quaternion_matrix(steps["ori"])
            offset_matrix[0][3] = offset_matrix[0][3] + steps["pos"][0]
            offset_matrix[1][3] = offset_matrix[1][3] + steps["pos"][1]
            offset_matrix[2][3] = offset_matrix[2][3] + steps["pos"][2]
            rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
            
            pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        else:
            pos = [current_waypoint["pos"][0] + steps["pos"][0],
                   current_waypoint["pos"][1] + steps["pos"][1],
                   current_waypoint["pos"][2] + steps["pos"][2]]
            
            rotation_matrix = OrientationMethod.quaternion_matrix(current_waypoint['ori'])
            offset_matrix = OrientationMethod.quaternion_matrix(steps["ori"])
            rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
            matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
        
        return {'pos': pos, 'ori': quaternion}

    def set_coordinate(self, coordinate):
        self.check_event()
        self.coordinate = coordinate

    def get_coordinate(self):
        self.check_event()
        return self.coordinate

    def set_rotate(self, direction, angle):
        self.check_event()
        pass

    def set_vel(self, velc):
        self.check_event()
        pass

    def stop(self):
        self.move_state = False

    def is_move(self):
        return self.move_state

    def get_max_angle(self, direction):
        self.check_event()
        return 0.0

    def __calc_edge(self, current_wp, dx, dy, dz, max_iter):
        new_wp = copy.deepcopy(current_wp)
        for _ in range(max_iter):
            try:
                if self.coordinate is not None and self.coordinate['coord_type'] != RobotCoordType.Base_Coordinate:
                    rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                    rotation_matrix[0][3] = new_wp["pos"][0]
                    rotation_matrix[1][3] = new_wp["pos"][1]
                    rotation_matrix[2][3] = new_wp["pos"][2]
                    
                    offset_matrix = OrientationMethod.quaternion_matrix([1, 0, 0, 0])
                    offset_matrix[0][3] += dx
                    offset_matrix[1][3] += dy
                    offset_matrix[2][3] += dz
                    rotation_matrix = numpy.dot(rotation_matrix, offset_matrix)
                    
                    pos = [rotation_matrix[0][3], rotation_matrix[1][3], rotation_matrix[2][3]]
                    matrix = [rotation_matrix[0][:3], rotation_matrix[1][:3], rotation_matrix[2][:3]]
                    ori = OrientationMethod.quaternion_from_matrix(matrix)
                else:
                    pos = [new_wp["pos"][0] + dx, new_wp["pos"][1] + dy, new_wp["pos"][2] + dz]
                    ori = new_wp['ori']
                
                new_joints = self.inverse_kin(new_wp['joint'], pos, ori, new_wp['joint'])
                new_wp['joint'] = new_joints
                new_wp['pos'] = pos
                new_wp['ori'] = ori
            except:
                break
        
        return new_wp['joint']

    def __calc_ori_edge(self, current_wp, rx, ry, rz, max_iter):
        new_wp = copy.deepcopy(current_wp)
        for _ in range(max_iter):
            try:
                rotation_matrix = OrientationMethod.quaternion_matrix(new_wp['ori'])
                offset_matrix = OrientationMethod.quaternion_matrix([1.0, rx * 0.01, ry * 0.01, rz * 0.01])
                new_matrix = numpy.dot(rotation_matrix, offset_matrix)
                new_ori = OrientationMethod.quaternion_from_matrix([new_matrix[0][:3], new_matrix[1][:3], new_matrix[2][:3]])
                
                new_joints = self.inverse_kin(new_wp['joint'], new_wp['pos'], new_ori, new_wp['joint'])
                new_wp['joint'] = new_joints
                new_wp['ori'] = new_ori
            except:
                break
        
        return new_wp['joint']

    def is_connected(self):
        return self.connected

    def get_last_error(self):
        return self.last_error

    def register_event_callback(self, callback):
        self.callback = callback

    def enable_event(self):
        self.event_enabled = True

    def disable_event(self):
        self.event_enabled = False

    def load_EOAT(self, EOAT):
        self.check_event()
        pass

    def unload_EOAT(self):
        self.check_event()
        pass

    def emit_EOAT_signal(self, signal, args):
        self.check_event()
        return None


# /********************************************************************************************************************/
# /****************************************      Yaskawa Gripper Controller      **************************************/
# /********************************************************************************************************************/
class Gripper(object):
    SUPPORTED = ["DH485", "DHCAN", "DHRGICAN", "JodellEPGCAN", "SIGCAN"]

    def __init__(self):
        self.EOAT = None
        self.robot = None

    def load(self, robot, EOAT):
        self.EOAT = EOAT
        if self.EOAT not in self.SUPPORTED:
            raise RobotError(RobotErrorType.RobotError_Assert, "Unsupported inborn gripper")
        self.robot = robot
        self.robot.load_EOAT(EOAT)

    def initialize(self, **kwargs):
        velocity = kwargs.get("velocity")
        velocity_rotary = kwargs.get("velocity_rotary")
        self.robot.emit_EOAT_signal("initialize", args={})
        time.sleep(0.5)

    def finalize(self):
        self.robot.unload_EOAT()

    def set_gripper_force(self, force):
        try:
            self.robot.emit_EOAT_signal("set_gripper_force", args={"force": force})
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))

    def set_gripper_position(self, position, block=True):
        try:
            self.robot.emit_EOAT_signal("set_gripper_position", args={"position": position})
            if block:
                time.sleep(0.2)
                while True:
                    error_status = self.robot.emit_EOAT_signal("get_error_status", args={})
                    if error_status:
                        raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                         f"{self.EOAT} initialization failed with error: {error_status}")
                    status = self.robot.emit_EOAT_signal("get_gripper_status", args={})
                    if status != 0x00:
                        break
                    time.sleep(0.01)
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))

    def set_gripper_velocity(self, velocity):
        try:
            self.robot.emit_EOAT_signal("set_gripper_velocity", args={"velocity": velocity})
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))

    def set_rotary_position(self, position, block=True):
        try:
            self.robot.emit_EOAT_signal("set_rotary_position", args={"position": position})
            if block:
                while True:
                    error_status = self.robot.emit_EOAT_signal("get_error_status", args={})
                    if error_status:
                        raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                         f"{self.EOAT} initialization failed with error: {error_status}")
                    status = self.robot.emit_EOAT_signal("get_rotary_status", args={})
                    if status != 0x00:
                        break
                    time.sleep(0.01)
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))

    def set_rotary_velocity(self, velocity):
        try:
            self.robot.emit_EOAT_signal("set_rotary_velocity", args={"velocity": velocity})
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))

    def set_rotary_force(self, force):
        try:
            self.robot.emit_EOAT_signal("set_rotary_force", args={"force": force})
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))

    def rotary_stop(self):
        try:
            self.robot.emit_EOAT_signal("rotary_stop", args={})
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))


# /********************************************************************************************************************/
# /****************************************      Yaskawa Scan Code Controller      **************************************/
# /********************************************************************************************************************/
class ScanCode(object):
    def __init__(self):
        self.scan_type = None
        self.robot = None

    def load(self, robot, scan_type):
        self.scan_type = scan_type
        self.robot = robot

    def initialize(self, **kwargs):
        pass

    def finalize(self):
        pass

    def scan(self, block=True):
        try:
            result = self.robot.emit_EOAT_signal("scan", args={})
            if block:
                time.sleep(0.1)
            return result
        except Exception as err:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, str(err))