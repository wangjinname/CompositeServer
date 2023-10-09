# Thirdparty
import math
import numpy as np
from threading import Thread
from multiprocessing import Queue

# Location
import requests.exceptions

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
    ABBEvent_COMMUNICATION_ERR = 1  # 通信错误
    ABBEvent_EXECUTION_ERR = 2  # 请求执行出错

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
        try:
            self.client.startup()
            self.last_error = RobotError()
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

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
        # TODO Shutdown RAPID Running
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
        # Acceleration is fixed in RAPID program
        pass

    def set_joint_maxvelc(self, joint_maxvelc=None):
        """
            Set joint max velocity.

            :param joint_maxvelc: Joint max velocity

            :return:
        """
        try:
            self.client.SetSpeed(joint_maxvelc[0], joint_maxvelc[0] / 2)
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def set_end_max_line_velc(self, end_maxvelc=20):
        """
            Set velocity of TCP.

            :param end_maxvelc: Velocity of TCP

            :return:
        """
        try:
            self.client.SetSpeed(end_maxvelc, end_maxvelc / 2)
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def set_end_max_line_acc(self, end_maxacc=None):
        """
            Set acceleration of TCP.

            :param end_maxacc: Velocity of TCP

            :return:
        """
        # Acceleration is fixed in RAPID program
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
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def get_robot_state(self):
        """
            Get Robot state for movement.

            :return:
        """
        self.check_event()
        try:
            if self.client.GetMotionState():
                return RobotStatus.Running
            else:
                return RobotStatus.Stopped
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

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
        self.check_event()
        try:
            self.client.MoveJ([math.degrees(joint_radian[0]), math.degrees(joint_radian[1]),
                               math.degrees(joint_radian[2]), math.degrees(joint_radian[3]),
                               math.degrees(joint_radian[4]), math.degrees(joint_radian[5])], is_blocking=issync)
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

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
        self.check_event()
        try:
            self.client.MoveL([pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                               ori[0], ori[1], ori[2], ori[3]], is_blocking=issync)
            return RobotErrorType.RobotError_SUCC
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def forward_kin(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000)):
        """
            Forward kinematics.

            :param joint_radian: Angle of robot measured in Radian

            :return:
        """
        self.check_event()
        try:
            pose = self.client.ForwardKinematics(math.degrees(joint_radian[0]), math.degrees(joint_radian[1]),
                                                 math.degrees(joint_radian[2]), math.degrees(joint_radian[3]),
                                                 math.degrees(joint_radian[4]), math.degrees(joint_radian[5]))
            position = pose[:3]
            quatornion = pose[3:]
            return {'joint': joint_radian, 'pos': [p / 1000 for p in position], 'ori': quatornion}
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def get_current_waypoint(self):
        """
            Get Current waypoint.

            :return:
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
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def inverse_kin(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000),
                    pos=(0.0, 0.0, 0.0), ori=(0.0, 0.0, 0.0, 0.0)):
        """
            Inverse kinematics.

            :param joint_radian: Angle of robot measured in Radian
            :param pos: Position of Robot Pose
            :param ori: Orientation of Robot Pose

            :return:
        """
        self.check_event()
        try:
            previews = self.client.GetCurrentJoints()[:6]
            configuration = self.client.GetCurrentPose()[7:11]
            target_joints = self.client.InverseKinematics(pos[0] * 1000, pos[1] * 1000, pos[2] * 1000,
                                                          ori[0], ori[1], ori[2], ori[3],
                                                          previews=previews, configuration=configuration)
            return {'joint': [math.radians(joint) for joint in target_joints], 'pos': pos, 'ori': ori}
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def teachMotionStart(self, moveType, joints, pos=(0, 0, 0), ori=(0, 0, 0, 0)):
        if moveType == "MoveL":
            self.move_line(joints, pos, ori, issync=False)
        elif moveType == "MoveJ":
            self.move_joint(joints, pos, ori, issync=False)

    def stopMotion(self):
        self.check_event()
        try:
            self.client.StopMotion()
        except requests.exceptions.ConnectionError as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_COMMUNICATION_ERR, repr(err))
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def stop(self):
        self.stopMotion()

    def isMove(self):
        return self.get_robot_state() == RobotStatus.Running

    def getMaxValue(self, direction, work_radius, vel):
        """
            计算 机械臂XYZ平移最大值时 关节角度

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
                x = x + (changeflg * addflg * changeV)
            elif direction == "y+" or direction == "y-":
                y = y + (changeflg * addflg * changeV)
            elif direction == "z+" or direction == "z-":
                z = z + (changeflg * addflg * changeV)
            ik = self.inverse_kin(current_wp['joint'], (x, y, z), current_wp['ori'])
            if (changeflg < 0 and ik is not None) or (changeflg > 0 and ik is None):
                changeCnt = changeCnt + 1
                changeflg = changeflg * -1
                changeV = changeV * 0.1
        ik_result = self.inverse_kin(current_wp['joint'], (x + offset_x, y + offset_y, z + offset_z), current_wp['ori'])
        return {'joint': ik_result["joint"], 'pos': (x + offset_x, y + offset_y, z + offset_z), 'ori': current_wp['ori']}

    def setRotate(self, direction, angle):
        try:
            current_wp = self.get_current_waypoint()

            offset_angle = None
            if direction == "rx":
                offset_angle = [angle, 0.0, 0.0]
            elif direction == "ry":
                offset_angle = [0.0, angle, 0.0]
            elif direction == "rz":
                offset_angle = [0.0, 0.0, angle]

            matrix_origin = OrientationMethod.quaternion_matrix(current_wp['ori'])
            matrix_offset = OrientationMethod.euler_matrix(offset_angle[0], offset_angle[1], offset_angle[2])
            matrix = np.dot(np.array(matrix_origin), np.array(matrix_offset))
            new_ori = OrientationMethod.quaternion_from_matrix(matrix)
            self.move_joint(tuple(current_wp['joint']), tuple(current_wp['pos']), tuple(new_ori), issync=False)
        except RobotError as err:
            raise err
        except Exception as err:
            self.raise_error(RobotErrorType.RobotError_Error, ABBEventType.ABBEvent_EXECUTION_ERR, repr(err))

    def getEventTypeNoError(self):
        return ABBEventType.NoError
