# Thirdparty
import math
import numpy

# Location
from OmniLibs.driver import driver as omni
from ..defines import *

# Utils
from Utils.logger import LoggerManager
from Utils.unit import OrientationMethod
logger = LoggerManager().getLogger('rs5')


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
        # Rotate related
        self.rotate = self
        self.move_state = False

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
        pass

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数
        """
        # 外部回调
        if callable(self.callback):
            content = self.get_event_content(event)
            callback_event = {
                'type': "error",
                'code': event,
                'content': str(content)
            }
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
            设置面板IO状态（该机械臂无效）

            :prams io_type: 面板IO类型
            :prams io_name: 面板IO名称
            :prams io_value: 面板IO状态值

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

            :prams maxacc: 关节运动最大加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.joint_acceleration = maxacc
        return RobotErrorType.RobotError_SUCC

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :prams maxvel: 关节运动最大速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.joint_velocity = maxvel
        return RobotErrorType.RobotError_SUCC

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :prams maxvel: 末端直线运动加速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.linear_acceleration = maxacc
        return RobotErrorType.RobotError_SUCC

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :prams maxvel: 末端直线运动速度

            :return
            成功返回: RobotErrorType.RobotError_SUCC
            失败返回: 其他
        """
        self.linear_velocity = maxvel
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
        try:
            self.robot.move_joints(self.robot.get_joint_ids(), [math.degrees(joint) for joint in joints],
                                   self.joint_velocity, self.joint_acceleration, block)
            return RobotErrorType.RobotError_SUCC
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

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
        try:
            matrix = OrientationMethod.quaternion_matrix(ori)
            euler = OrientationMethod.euler_from_matrix(matrix)
            self.robot.move_endpos([axis*1000 for axis in pos], euler, self.linear_velocity, self.linear_acceleration, block)
            return RobotErrorType.RobotError_SUCC
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def forward_kin(self, joints):
        """
            正解

            :prams joints: 关节目标

            :return 解算后的位姿信息，
                六个关节角 {'joint': [],
                位置 'pos': []
                姿态 'ori': []}
        """
        try:
            point, euler = self.robot.kinematics.forward([math.degrees(joint) for joint in joints])
            matrix = OrientationMethod.euler_matrix(euler.roll, euler.pitch, euler.yaw)
            quaternion = OrientationMethod.quaternion_from_matrix(matrix)
            result = {'joint': joints, 'pos': [axis/1000 for axis in point.tolist()], 'ori': quaternion}
            return result
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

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
        try:
            matrix = OrientationMethod.quaternion_matrix(ori)
            euler = OrientationMethod.euler_from_matrix(matrix)
            joints = self.robot.kinematics.inverse([axis*1000 for axis in pos], euler,
                                                   previews=[math.degrees(joint) for joint in joints])
            result = {'joint': [math.radians(joint) for joint in joints], 'pos': pos, 'ori': ori}
            return result
        except omni.OmniError as err:
            self.raise_error(RobotErrorType.RobotError_Base, err.message_code, err.message)

    def set_vel(self, vel):
        """
            设置示教速度

            :prams vel: 示教速度
        """
        pass

    def set_rotate(self, direction, angle):
        """
            转动姿态

            :prams direction: 转动方向
            :prams angle: 转动角度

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
        self.robot.stop()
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
        return {'joint': [math.radians(joint) for joint in joints],
                'pos': [axis / 1000 for axis in point.tolist()], 'ori': quaternion}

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
        x = current_waypoint['pos'][0]
        y = current_waypoint['pos'][1]
        z = current_waypoint['pos'][2]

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
        ik_result = self.inverse_kin(current_waypoint['joint'], [x, y, z], current_waypoint['ori'])
        if ik_result is not None:
            return {'joint': current_waypoint["joint"], 'pos': [x, y, z], 'ori': current_waypoint['ori']}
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

