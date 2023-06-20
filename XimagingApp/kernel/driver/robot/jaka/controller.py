from .linux.libs import jkrc
from ..robotDefine import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('jaka')

class JakaEventType:
    RobotEvent_None = 999999
    # 非错误事件
    NoError = ()
    UserPostEvent = ()
    ClearErrorEvent = ()
    def __init__(self):
        pass

class JakaErrorType:
    RobotError_SUCC = 0  # 无错误

    def __init__(self):
        pass


IO_CABINET = 0  # 控制柜面板IO
IO_TOOL = 1  # 工具IO
IO_EXTEND = 2  # 扩展IO

class JakaRobot:
    # 客户端个数
    __client_count = 0

    def __init__(self):
        self.connected = False
        self.last_error = RobotError()
        self.last_event = RobotEvent()
        self.atTrackTargetPos = False
        self.robot = None
        self.jaka_robot = None
        self.joint_speed = 1.0      # rad/s
        self.linear_speed = 100.0      # mm/s
        self.rotate = self
        self.moveStat = False
        JakaRobot.__client_count += 1

        self.is_estop = False
        self.callback = None

    def __del__(self):
        JakaRobot.__client_count -= 1
        self.uninitialize()

    def initialize(self, ip):
        """"
        * FUNCTION:    initialize
        * DESCRIPTION: 初始化机械臂控制库
        * INPUTS:
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.RobotError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        try:
            # 实例化机器人
            logger.info("jkrc.RC")
            self.jaka_robot = jkrc.RC(ip)
            return True
        except:
            return False

    def uninitialize(self):
        JakaRobot.logout()
        self.connected = False

    def connect(self, ip='localhost', port=8899):
        """"
       * FUNCTION:    connect
       * DESCRIPTION: 链接机械臂服务器
       * INPUTS:      ip 机械臂服务器地址
       *              port 端口号
       * OUTPUTS:
       * RETURNS:     成功返回: RobotError.RobotError_SUCC
       *              失败返回: 其他
       *
       * NOTES:
       """
        # 登录
        logger.info("jkrc.RC")
        self.jaka_robot = jkrc.RC(ip)
        logger.info("jaka_login")
        self.jaka_robot.login()
        self.connected = True
        return RobotErrorType.RobotError_SUCC

    def disconnect(self):
        """"
        * FUNCTION:    disconnect
        * DESCRIPTION: 断开机械臂服务器链接
        * INPUTS:
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.RobotError_SUCC
        * NOTES:
        """
        self.uninitialize()
        return RobotErrorType.RobotError_SUCC

    def robot_startup(self, collision=1, tool_dynamics=0):
        """
        * FUNCTION:    robot_startup
        * DESCRIPTION: 启动机械臂
        * INPUTS:      collision：碰撞等级范围(0~5) 缺省：1  0:为关闭碰撞; 1:为碰撞阈值25N; 2:为碰撞阈值50N; 3:为碰撞阈值75N; 4:为碰撞阈值100N; 5 为碰撞阈值125N
        *              tool_dynamics:运动学参数
        *              tool_dynamics = 位置，单位(m) ：{"position": (0.0, 0.0, 0.0),
        *                              负载，单位(kg)： "payload": 1.0,
        *                              惯量：          "inertia": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)}
        *
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.RobotError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        # 上电
        logger.info("jaka_power_on")
        self.jaka_robot.power_on()
        # 上使能
        logger.info("jaka_enable_robot")
        self.jaka_robot.enable_robot()
        # 设置机器人碰撞等级
        self.jaka_robot.set_collision_level(collision)
        # 设置机器人负载
        self.jaka_robot.set_payload(tool_dynamics["payload"], tool_dynamics["position"])
        return RobotErrorType.RobotError_SUCC

    def robot_shutdown(self):
        """
        * FUNCTION:    robot_shutdown
        * DESCRIPTION: 关闭机械臂
        * INPUTS:
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.RobotError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        JakaRobot.power_off()
        return RobotErrorType.RobotError_SUCC

    def enable_robot_event(self):
        if self.connected == True:
            logger.info("! senable_robot_event !")
            self.jaka_robot.set_error_handler(self.robot_event_callback)
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("RSHD uninitialized or not login!!!")
            return RobotErrorType.RobotError_NotLogin

    def robot_event_callback(self, event):
        """"
        * FUNCTION:    robot_event_callback
        * DESCRIPTION: 机械臂事件
        * INPUTS:      无输入
        * OUTPUTS:
        * RETURNS:     系统事件回调函数
        * NOTES:
        """
        logger.info("callback event = {0}".format(event))
        # 外部回调
        if callable(self.callback):
            txt = self.get_event_content(event)
            callback_event = {
                'type': "error",
                'code': event,
                'content': txt
            }
            self.callback(callback_event)

    def get_event_content(self, code):
        return code

    def robot_register_callback(self, callback_event):
        """"
        * FUNCTION:    robot_register_callback
        * DESCRIPTION: 注册aubo事件回调
        * INPUTS:      无输入
        * OUTPUTS:
        * RETURNS:     系统事件回调函数
        * NOTES:
        """
        self.callback = callback_event

    def reset_event(self):
        """"
        * FUNCTION:    reset_event
        * DESCRIPTION: 重置机械臂异常
        * INPUTS:      input
        * OUTPUTS:     output
        * RETURNS:     void
        """
        self.jaka_robot.clear_error()

    def set_tool_power_type(self, power_type=0):
        return RobotErrorType.RobotError_SUCC

    def set_tool_io_type(self, io_addr=RobotToolIoAddr.TOOL_DIGITAL_IO_0,
                         io_type=RobotToolDigitalIoDir.IO_OUT):
        pass

    def init_profile(self):
        return RobotErrorType.RobotError_SUCC

    def check_event(self):
        """"
        * FUNCTION:    check_event
        * DESCRIPTION: 检查机械臂是否发生异常事件
        * INPUTS:      input
        * OUTPUTS:     output
        * RETURNS:     void
        * NOTES:       如果接收到的是异常事件，则函数抛出异常事件
        """
        pass

    def set_tool_io_type(self, io_addr, io_type):
        pass

    def set_board_io_status(self, io_type, io_name, io_value):
        return self.set_io_status(io_type, io_name, io_value)

    def set_io_status(self, io_type, io_name, io_value):
        if io_type not in (IO_CABINET, IO_TOOL, IO_EXTEND):
            logger.warn("JAKA set_io_status io_type error !!!")
            return RobotErrorType.RobotError_ControlError
        if not isinstance(io_name, int):
            logger.warn("JAKA set_io_status io_name error !!!")
            return RobotErrorType.RobotError_ControlError
        ret = self.jaka_robot.set_digital_output(io_type, io_name, io_value)
        if ret[0] == 0:
            return RobotErrorType.RobotError_SUCC
        else:
            logger.warn("JAKA set_io_status error !!! error code:{0}".format(ret[0]))
            return RobotErrorType.RobotError_ControlError

    def get_board_io_status(self, io_type, io_name):
        if io_type not in (IO_CABINET, IO_TOOL, IO_EXTEND):
            logger.warn("JAKA get_board_io_status io_type error !!!")
            return RobotErrorType.RobotError_ControlError
        if not isinstance(io_name, int):
            logger.warn("JAKA get_board_io_status io_name error !!!")
            return RobotErrorType.RobotError_ControlError
        ret = self.jaka_robot.get_digital_output(io_type, io_name)
        if ret[0] == 0:
            return ret[1]
        else:
            logger.warn("JAKA get_board_io_status error !!! error code:{0}".format(ret[0]))
            return RobotErrorType.RobotError_ControlError

    def set_joint_maxacc(self, joint_maxacc=(1.0, 1.0, 1.0, 1.0, 1.0, 1.0)):
        return RobotErrorType.RobotError_SUCC


    def set_joint_maxvelc(self, joint_maxvelc=(1.0, 1.0, 1.0, 1.0, 1.0, 1.0)):
        self.joint_speed = 1.0 * joint_maxvelc[0]
        return RobotErrorType.RobotError_SUCC

    def set_end_max_line_velc(self, end_maxvelc=0.01):
        self.linear_speed = 1000.0 * end_maxvelc
        if self.linear_speed > 150:
            self.linear_speed = 150
        return RobotErrorType.RobotError_SUCC

    def setVelc(self, velc):
        self.joint_speed = 1.0 * velc
        logger.info("setVelc joint_speed:{0}".format(self.joint_speed))
        self.linear_speed = 1000.0 * velc
        if self.linear_speed > 150:
            self.linear_speed = 150
        logger.info("setVelc linear_speed:{0}".format(self.linear_speed))
        return RobotErrorType.RobotError_SUCC


    def set_end_max_line_acc(self, end_maxacc=0.1):
        return RobotErrorType.RobotError_SUCC


    def move_joint(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000), issync=True):
        """
        * FUNCTION:    move_joint
        * DESCRIPTION: 机械臂轴动
        * INPUTS:      joint_radian:六个关节的关节角，单位(rad)
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.RobotError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        ret = self.jaka_robot.joint_move(joint_radian, 0, issync, self.joint_speed)
        if ret[0] == 0:
            return RobotErrorType.RobotError_SUCC
        else:
            logger.info("move_joint error code = {0}".format(ret[0]))
            self.raise_error(RobotErrorType.RobotError_Move, ret[0], "move error")

    def move_line(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000), pos=(0, 0, 0), ori=(0, 0, 0, 0), issync=True):
        """
        * FUNCTION:    move_line
        * DESCRIPTION: 机械臂保持当前姿态直线运动
        * INPUTS:      joint_radian:六个关节的关节角，单位(rad) 不用
        * INPUTS:      pos 位置  单位：米
        * INPUTS:      ori 姿态  欧拉角 弧度
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.RobotError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        ret = self.jaka_robot.linear_move((pos[0]*1000, pos[1]*1000, pos[2]*1000, ori[0], ori[1], ori[2]), 0, issync, self.linear_speed)
        if ret[0] == 0:
            return RobotErrorType.RobotError_SUCC
        else:
            logger.info("move_line error code = {0}".format(ret[0]))
            self.raise_error(RobotErrorType.RobotError_Move, ret[0], "move error")

    def setRotate(self, direction, angle):
        self.moveStat = True
        current_wp = self.get_current_waypoint()
        if direction == "rx":
            current_wp['ori'][0] += angle
        elif direction == "ry":
            current_wp['ori'][1] += angle
        elif direction == "rz":
            current_wp['ori'][2] += angle
        # self.move_line(tuple(current_wp['joint']), tuple(current_wp['pos']), tuple(current_wp['ori']))
        joint = self.inverse_kin(tuple(current_wp['joint']), tuple(current_wp['pos']), tuple(current_wp['ori']))
        self.move_joint(joint['joint'], False)


    def forward_kin(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000)):
        """
        * FUNCTION:    forward_kin
        * DESCRIPTION: 正解
        * INPUTS:      joint_radian:六个关节的关节角，单位(rad)
        * OUTPUTS:
        * RETURNS:     成功返回: 关节正解结果，结果为详见NOTES
        *              失败返回: None
        *
        * NOTES:       六个关节角 {'joint': [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        *              位置 'pos': [-0.06403157614989634, -0.4185973810159096, 0.816883228463401], 单位 米
        *              姿态 'ori': [-0.11863209307193756, 0.3820514380931854, 0.0, 0.9164950251579285]}
        """
        ret = self.jaka_robot.kine_forward(joint_radian)
        if ret[0] == 0:
            rpy = [ret[1][3], ret[1][4], ret[1][5]]
            fk = {
                'joint': joint_radian,
                'pos': [ret[1][0]/1000, ret[1][1]/1000, ret[1][2]]/1000,
                'ori': rpy
            }
            return fk
        else:
            self.raise_error(RobotErrorType.RobotError_Move, ret[0], "forward_kin error")

    def quaternion_to_rpy(self, quaternion):
        ret = self.jaka_robot.quaternion_to_rot_matrix(quaternion)
        matrix = ret[1]
        ret = self.jaka_robot.rot_matrix_to_rpy(matrix)
        rpy = ret[1]
        return rpy

    def rpy_to_quaternion(self, rpy):
        ret = self.jaka_robot.rpy_to_rot_matrix(rpy)
        matrix = ret[1]
        ret = self.jaka_robot.rot_matrix_to_quaternion(matrix)
        quaternion = ret[1]
        return quaternion

    def inverse_kin(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000),
                    pos=(0.0, 0.0, 0.0), ori=(0.0, 0.0, 0.0)):
        """
        * FUNCTION:    inverse_kin
        * DESCRIPTION: 逆解
        * INPUTS:      joint_radian:起始点六个关节的关节角，单位(rad)
        *              pos位置(x, y, z)单位(m)
        *              ori姿态(rx, ry, rz)或四元数(w, x, y, z)
        * OUTPUTS:
        * RETURNS:     成功返回: 关节逆解结果，结果为详见NOTES
        *              失败返回: None
        """
        position_new = (0, 0, 0, 0, 0, 0)
        if len(ori) == 3:
            position_new = (pos[0]*1000, pos[1]*1000, pos[2]*1000, ori[0], ori[1], ori[2])
        elif len(ori) == 4:
            rpy = self.quaternion_to_rpy(ori)
            position_new = (pos[0]*1000, pos[1]*1000, pos[2]*1000, rpy[0], rpy[1], rpy[2])
        ret = self.jaka_robot.kine_inverse(joint_radian, position_new)
        if ret[0] == 0:
            ik = {"joint": ret[1]}
            return ik
        else:
            return None

    def get_current_waypoint(self):
        """
        * FUNCTION:    get_current_waypoint
        * DESCRIPTION: 获取机械臂当前位置信息
        * INPUTS:      grade碰撞等级:碰撞等级 范围（0～10）
        * OUTPUTS:
        * RETURNS:     成功返回: 关节位置信息，结果为详见NOTES
        *              失败返回: None
        *
        * NOTES:       六个关节角 {'joint': [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        *              位置 'pos': [-0.06403157614989634, -0.4185973810159096, 0.816883228463401],
        *              姿态 'ori': [-0.11863209307193756, 0.3820514380931854, 0.0, 0.9164950251579285]}
        """
        ret = self.jaka_robot.get_joint_position()
        joint = list(ret[1])
        ret = self.jaka_robot.get_tcp_position()
        pos = [ret[1][0]/1000.0, ret[1][1]/1000.0, ret[1][2]/1000.0]
        rpy = [ret[1][3], ret[1][4], ret[1][5]]
        # ori = self.rpy_to_quaternion(rpy)
        return {'joint': joint, 'pos': pos, 'ori': rpy}

    def get_robot_state(self):
        """
        * FUNCTION:    get_robot_state
        * DESCRIPTION: 获取机械臂当前状态
        * INPUTS:
        * OUTPUTS:
        * RETURNS:     成功返回: 机械臂当前状态
        *              机械臂当前停止:RobotStatus.Stopped
        *              机械臂当前运行:RobotStatus.Running
        *              机械臂当前暂停:RobotStatus.Paused
        *
        *              失败返回: None
        * NOTES:
        """
        ret = self.jaka_robot.get_program_state()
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

    @staticmethod
    def raise_error(error_type, error_code, error_msg):
        """"
        * FUNCTION:    raise_error
        * DESCRIPTION: 抛出异常事件
        * INPUTS:      无输入
        * OUTPUTS:
        * RETURNS:     无
        * NOTES:
        """
        raise RobotError(error_type, error_code, error_msg)

    def isMove(self):
        return self.moveStat

    def teachMotionStart(self, moveType, joints, pos=[0, 0, 0], ori=[0, 0, 0]):
        """"
        * FUNCTION:    teachMotionStart
        * DESCRIPTION: 设置示教运动开始
        * INPUTS:      moveType:示教运动类型  "MoveL"  or "MoveJ"
        * OUTPUTS:
        * RETURNS:     无
        * NOTES:
        """
        if moveType == "MoveL":
            logger.info("teachMotionStart moveType={0}, joints={1}, pos={2}, ori={3}".format(moveType, joints, pos, ori))
            self.moveStat = True
            self.move_line(joints, pos, ori, False)
        elif moveType == "MoveJ":
            self.moveStat = True
            self.move_joint(joints, False)

    def stopMotion(self):
        logger.info("stopMotion jaka motion_abort")
        self.jaka_robot.motion_abort()
        self.moveStat = False

    def getEventTypeNoError(self):
        return JakaEventType.NoError
