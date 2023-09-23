# Thirdparty
import math
import numpy as np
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


# /********************************************************************************************************************/
# /************************************************      ABBRobot      ************************************************/
# /********************************************************************************************************************/
class ConnectionMode(object):
    RAPID = "Rapid"
    RWS = "RWS"


# Event Defined
class ABBEventType:
    ABBEvent_SUCC = 0  # 无错误
    ABBEvent_INVALID_HANDLER = -1  # 无效的句柄
    ABBEvent_INVALID_PARAMETER = -2  # 无效的参数
    ABBEvent_COMMUNICATION_ERR = -3  # 通信错误
    ABBEvent_KINE_INVERSE_ERR = -4  # 逆解失败
    ABBEvent_EMERGENCY_PRESSED = -5  # 急停键没有松开

    ABBEvent_UNKNOWN = 9999  # 未知错误

    # 非错误事件
    NoError = ()
    UserPostEvent = ()
    ClearErrorEvent = ()

    def __init__(self):
        pass


class ABBRobot:
    def __init__(self):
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
            Initialize ABB Robot.

            :return:
        """
        self.is_initialized = True
        return True

    def uninitialize(self):
        """
            Uninitialize ABB Robot.

            :return:
        """
        self.disconnect()
        self.is_initialized = False
        return True

    def connect(self, ip='127.0.0.1', port=None, mode=ConnectionMode.RWS):
        """
            Connect to ABB Server.

            :param ip: ABB Server IP
            :param port: ABB Server Port
            :param mode: ABB Server connection mode

            :return:
        """
        self.client.initialize(ip)
        self.connected = True
        return RobotErrorType.RobotError_SUCC

    def disconnect(self):
        """
            Disconnect from ABB Server.

            :return:
        """
        self.client.shutdown()
        self.connected = False
        return RobotErrorType.RobotError_SUCC

    def robot_startup(self, collision=None, tool_parameters=None):
        """
            Startup ABB robot, set collision level and tool parameters.

            :param collision: Collision level
            :param tool_parameters: Kinematics and dynamics parameters

            :return:
        """
        self.client.startup()
        return RobotErrorType.RobotError_SUCC

    def robot_register_callback(self, callback):
        """
            Register callback function to robot.

            :param callback: Callback function

            :return:
        """
        self.callback = callback

    def robot_event_callback(self, sts, msg):
        """
            Callback trigger.

            :param sts: Event code
            :param msg: Event message

            :return:
        """
        # Outside Callback
        if callable(self.callback):
            callback_event = {
                'type': "error",
                'code': sts,
                'content': msg
            }
            self.callback(callback_event)

    def check_event(self):
        """
            Check Robot event state.

            :return:
        """
        if self.last_error.error_type != RobotErrorType.RobotError_SUCC:
            raise self.last_error

    def robot_shutdown(self):
        """
            Shutdown Robot.

            :return:
        """
        self.disconnect()
        return RobotErrorType.RobotError_SUCC

    def enable_robot_event(self):
        self.event_enabled = True
        return RobotErrorType.RobotError_SUCC

    def reset_event(self):
        """
            Reset Robot event.

            :return:
        """
        self.last_error = RobotError()

    def set_tool_io_type(self, io_addr=RobotToolIoAddr.TOOL_DIGITAL_IO_0, io_type=RobotToolDigitalIoDir.IO_OUT):
        pass

    def set_board_io_status(self, io_type, io_name, io_value):
        pass

    def set_io_status(self, io_type, io_name, io_value):
        pass

    def get_board_io_status(self, io_type, io_name):
        pass

    def set_joint_maxacc(self, joint_maxacc=None):
        """
            Set joint max acceleration.

            :param joint_maxacc: Joint max acceleration

            :return:
        """
        pass

    def set_joint_maxvelc(self, joint_maxvelc=None):
        """
            Set joint max velocity.

            :param joint_maxvelc: Joint max velocity

            :return:
        """
        try:
            self.client.SetSpeed(joint_maxvelc[0], joint_maxvelc[0] / 2)
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, AABBEvent_UNKNOWN, repr(err))

    def set_end_max_line_velc(self, end_maxvelc=20):
        """
            Set velocity of TCP.

            :param end_maxvelc: Velocity of TCP

            :return:
        """
        try:
            self.client.SetSpeed(end_maxvelc, end_maxvelc / 2)
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, AABBEvent_UNKNOWN, repr(err))

    def set_end_max_line_acc(self, end_maxacc=None):
        """
            Set acceleration of TCP.

            :param end_maxacc: Velocity of TCP

            :return:
        """
        pass

    def set_velocity(self, velc):
        """
            Set global velocity.

            :param velc: Velocity of TCP

            :return:
        """
        try:
            self.client.SetSpeed(velc, velc / 2)
            return RobotErrorType.RobotError_SUCC
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, AABBEvent_UNKNOWN, repr(err))

    def get_robot_state(self):
        """
            Get Robot state for movement.

            :return:
        """
        try:
            if self.client.GetMotionState():
                return RobotStatus.Running
            else:
                return RobotStatus.Stopped
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_UNKNOWN, repr(err))

    def move_joint(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000),
                   pos=(0, 0, 0), ori=(0, 0, 0, 0), issync=True):
        """
            Moves the robot by joint movement.

            :param joint_radian: Angle of robot measured in Radian
            :param pos: Target position
            :param ori: Target orientation
            :param issync: Is blocked or not

            :return:
        """
        try:
            self.client.MoveJ([math.degrees(joint_radian[0]), math.degrees(joint_radian[1]),
                               math.degrees(joint_radian[2]), math.degrees(joint_radian[3]),
                               math.degrees(joint_radian[4]), math.degrees(joint_radian[5])])
            return RobotErrorType.RobotError_SUCC
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_UNKNOWN, repr(err))

    def move_line(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000),
                  pos=(0, 0, 0), ori=(0, 0, 0, 0), issync=True):
        """
            Moves the robot linearly.

            :param joint_radian: Angle of robot measured in Radian
            :param pos: Target position
            :param ori: Target orientation
            :param issync: Is blocked or not

            :return:
        """
        try:
            self.client.MoveL([pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                               ori[0], ori[1], ori[2], ori[3]])
            return RobotErrorType.RobotError_SUCC
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_UNKNOWN, repr(err))

    def forward_kin(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000)):
        """
            Forward kinematics.

            :param joint_radian: Angle of robot measured in Radian

            :return:
        """
        try:
            pose = self.client.ForwardKinematics(math.degrees(joint_radian[0]), math.degrees(joint_radian[1]),
                                                 math.degrees(joint_radian[2]), math.degrees(joint_radian[3]),
                                                 math.degrees(joint_radian[4]), math.degrees(joint_radian[5]))
            position = pose[:3]
            quatornion = pose[3:]
            return {'joint': joint_radian, 'pos': [p / 1000 for p in position], 'ori': quatornion}
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_UNKNOWN, repr(err))

    def get_current_waypoint(self):
        """
            Get Current waypoint.

            :return:
        """
        try:
            joints = self.client.GetCurrentJoints()
            pose = self.client.GetCurrentPose()
            position = pose[:3]
            quatornion = pose[3:]
            target_pose = {'joint': [math.radians(joint) for joint in joints],
                           'pos': [p / 1000 for p in position], 'ori': quatornion}
            return target_pose
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_UNKNOWN, repr(err))

    def inverse_kin(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000),
                    pos=(0.0, 0.0, 0.0), ori=(0.0, 0.0, 0.0, 0.0)):
        """
            Inverse kinematics.

            :param joint_radian: Angle of robot measured in Radian
            :param pos: Position of Robot Pose
            :param ori: Orientation of Robot Pose

            :return:
        """
        try:
            target_joints = self.client.InverseKinematics(pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                                                          ori[0], ori[1], ori[2], ori[3])
            return {'joint': [math.radians(joint) for joint in target_joints], 'pos': pos, 'ori': ori}
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_UNKNOWN, repr(err))

    def teachMotionStart(self, moveType, joints, pos=(0, 0, 0), ori=(0, 0, 0, 0)):
        if moveType == "MoveL":
            self.move_line(joints, pos, ori)
        elif moveType == "MoveJ":
            self.move_joint(joints, pos, ori)

    def stopMotion(self):
        pass

    def stop(self):
        pass

    def isMove(self):
        return False

    def getMaxValue(self, direction, work_radius, vel):
        """
            计算 机械臂XYZ平移最大值时 关节角度

            :param direction: 方向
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
        ik_result = self.inverse_kin(current_wp['joint'], (x, y, z), current_wp['ori'])
        if ik_result is not None:
            return {'joint': current_wp["joint"], 'pos': (x, y, z), 'ori': current_wp['ori']}
        else:
            return {'joint': current_wp["joint"], 'pos': (current_wp['pos'][0], current_wp['pos'][1],
                                                          current_wp['pos'][2]), 'ori': current_wp['ori']}

    def setRotate(self, direction, angle):
        pass

    def getEventTypeNoError(self):
        return ABBEventType.NoError