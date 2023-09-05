import math
import numpy as np
from ....utils.configureloader import ConfigureLoader
from .epsonClient import *
from ..robotDefine import *
from ....utils.defines import *
from threading import Thread
from multiprocessing import Queue
from Utils.logger import LoggerManager
from Utils.unit import OrientationMethod

logger = LoggerManager().getLogger('epson')

IO_CABINET = 0  # 控制柜面板IO
IO_TOOL = 1  # 工具IO
IO_EXTEND = 2  # 扩展IO
TIME_OUT = 60  # 通信超时时间


class EpsonEventType:
    RobotEvent_None = 999999
    # 非错误事件
    NoError = ()
    UserPostEvent = ()
    ClearErrorEvent = ()

    def __init__(self):
        pass


class EpsonErrorType(int, BaseEnum):
    EpsonError_SUCC = 0  # 无错误
    EpsonError_INVALID_HANDLER = -1  # 无效的句柄
    EpsonError_INVALID_PARAMETER = -2  # 无效的参数
    EpsonError_COMMUNICATION_ERR = -3  # 通信错误
    EpsonError_KINE_INVERSE_ERR = -4  # 逆解失败
    EpsonError_EMERGENCY_PRESSED = -5  # 急停键没有松开
    EpsonError_NOT_POWERED = -6  # 机器人未上电
    EpsonError_NOT_ENABLED = -7  # 机器人未使能
    EpsonError_DISABLE_SERVOMODE = -8  # 未进入SERVOMODE模式
    EpsonError_NOT_OFF_ENABLE = -9  # 关闭电源前未先下使能
    EpsonError_PROGRAM_IS_RUNNING = -10  # 程序正在运行
    EpsonError_CANNOT_OPEN_FILE = -11  # 打开文件失败
    EpsonError_Move = -12  # 运动过程中发生异常
    EpsonError_FTP_PREFROM = -14  # ftp异常
    EpsonError_CMD_ERROR = -15  # 指令返回异常
    EpsonError_ROBOT_BUSY = -16  # 指令返回机器人繁忙，不可执行任务
    EpsonError_CMD_RETURN_NONE = -17  # 指令无返回
    EpsonError_IO_ControlError = -100  # IO控制失败
    EpsonError_LOGIN_ERR = -101  # login失败
    EpsonError_STARTUP = -102  # STARTUP失败


class EpsonRobot:
    # 客户端个数
    __client_count = 0

    def __init__(self):
        self.joint_speed = 100
        self.linear_speed = 100
        EpsonRobot.__client_count += 1
        self.rotate = self
        self.epson_client = None
        self.is_estop = False
        self.callback = None
        self.resvThreading = None
        self.cmddata_getCurrentWP = None
        self.cmddata_getRobotState = None
        self.cmddata_moveL = None
        self.cmddata_moveJ = None
        self.cmddata_moveJA = None
        self.cmddata_forwardKin = None
        self.cmddata_inverseKin = None
        self.cmddata_reset = None
        self.cmddata_closeRobot = None
        self.cmddata_setMoveLSpeed = None
        self.cmddata_setMoveLAccel = None
        self.cmddata_setMoveJSpeed = None
        self.cmddata_setMoveJAccel = None
        self.config_loader = ConfigureLoader("config.ini")
        self.work_radius = float(self.config_loader.get_config("ROBOT", "work_radius"))

    def __del__(self):
        EpsonRobot.__client_count -= 1
        self.uninitialize()

    def uninitialize(self):
        logger.info("epson uninitialize")
        self.epson_client.shutdown()
        self.epson_client = None
        self.resvThreading.join(0)
        self.connected = False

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

    def initialize(self, ip):
        logger.info("initialize")
        if self.resvThreading is not None:
            self.resvThreading.join(0)
            self.resvThreading = None
        self.recvQueue = Queue()
        self.connected = False
        self.cmddata_getCurrentWP = None
        self.cmddata_getRobotState = None
        self.cmddata_moveL = None
        self.cmddata_moveJ = None
        self.cmddata_moveJA = None
        self.cmddata_forwardKin = None
        self.cmddata_inverseKin = None
        self.cmddata_reset = None
        self.cmddata_closeRobot = None
        self.cmddata_setMoveLSpeed = None
        self.cmddata_setMoveLAccel = None
        self.cmddata_setMoveJSpeed = None
        self.cmddata_setMoveJAccel = None
        return True

    def connect(self, ip='localhost', port=8899):
        """"
        * FUNCTION:    connect
        * DESCRIPTION: 链接机械臂服务器
        * INPUTS:      ip 机械臂服务器地址
        *              port 端口号
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.JakaError_SUCC
        *              失败返回: 其他
        *
        * NOTES:
        """
        logger.info("connect ip:{0}  port:{1}".format(ip, port))
        self.epson_client = EpsonClient(ip, port, self.recvQueue)
        self.epson_client.initialize()
        self.connected = True
        self.cmddata_getCurrentWP = None
        self.cmddata_getRobotState = None
        self.cmddata_moveL = None
        self.cmddata_moveJ = None
        self.cmddata_moveJA = None
        self.cmddata_forwardKin = None
        self.cmddata_inverseKin = None
        self.cmddata_reset = None
        self.cmddata_closeRobot = None
        self.cmddata_setMoveLSpeed = None
        self.cmddata_setMoveLAccel = None
        self.cmddata_setMoveJSpeed = None
        self.cmddata_setMoveJAccel = None
        self.resvThreading = Thread(target=self.recvData)
        self.resvThreading.setDaemon(True)
        self.resvThreading.start()
        return EpsonErrorType.EpsonError_SUCC

    def disconnect(self):
        """"
        * FUNCTION:    disconnect
        * DESCRIPTION: 断开机械臂服务器链接
        * INPUTS:
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.JakaError_SUCC
        * NOTES:
        """
        self.uninitialize()
        return EpsonErrorType.JakaError_SUCC

    def robot_startup(self, collision=1, tool_dynamics=0):
        """
        * FUNCTION:    robot_startup
        * DESCRIPTION: 启动机械臂
        * INPUTS:      collision：碰撞等级范围(0~5) 缺省：1  0:为关闭碰撞; 1:为碰撞阈值25N; 2:为碰撞阈值50N; 3:为碰撞阈值75N; 4:为碰撞阈值100N; 5 为碰撞阈值125N
        *              tool_dynamics:运动学参数
        *              tool_dynamics = 位置，单位(m) ：{"position": (0.0, 0.0, 0.0),
        *                              负载，单位(kg)： "payload": 1.0,
        *                              惯量：          "inertia": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)}
        *               上述参数目前都无效
        *
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.JakaError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        return EpsonErrorType.EpsonError_SUCC

    def getEventTypeNoError(self):
        return [EpsonErrorType.EpsonError_SUCC, 0]

    def robot_register_callback(self, callback):
        """"
        * FUNCTION:    robot_register_callback
        * DESCRIPTION: 注册aubo事件回调
        * INPUTS:      无输入
        * OUTPUTS:
        * RETURNS:     系统事件回调函数
        * NOTES:
        """
        self.callback = callback

    def robot_event_callback(self, sts, msg):
        """"
        * FUNCTION:    robot_event_callback
        * DESCRIPTION: 机械臂事件
        * INPUTS:      无输入
        * OUTPUTS:
        * RETURNS:     系统事件回调函数
        * NOTES:
        """
        # 外部回调
        if callable(self.callback):
            callback_event = {
                'type': "error",
                'code': sts,
                'content': msg
            }
            self.callback(callback_event)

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

    def recvData(self):
        """"
         * FUNCTION:    数据接收方法
         * DESCRIPTION: 接受EPSON机械臂数据的线程方法
         * NOTES:
         """
        while True:
            jdata = self.recvQueue.get()
            if jdata["cmd"] == "warning":  # 机器人主动上传的异常信息
                self.robot_event_callback(jdata["state"], jdata["msg"])
            elif jdata["cmd"] == CMD_GET_CURRENT_WP:  # 返回数据类型--获取当前位姿信息
                self.cmddata_getCurrentWP = jdata
            elif jdata["cmd"] == CMD_GET_ROBOT_STATE:  # 返回数据类型--获取机器人当前状态
                self.cmddata_getRobotState = jdata
            elif jdata["cmd"] == CMD_MOVE_L:  # 返回数据类型--直线运动
                self.cmddata_moveL = jdata
            elif jdata["cmd"] == CMD_MOVE_J:  # 返回数据类型--关节运动
                self.cmddata_moveJ = jdata
            elif jdata["cmd"] == CMD_MOVE_JA:  # 返回数据类型--关节运动
                self.cmddata_moveJA = jdata
            elif jdata["cmd"] == CMD_FORWARD_KIN:  # 返回数据类型--机器人正解运算
                self.cmddata_forwardKin = jdata
            elif jdata["cmd"] == CMD_INVERSE_KIN:  # 返回数据类型--机器人正解运算
                self.cmddata_inverseKin = jdata
            elif jdata["cmd"] == CMD_RESET:  # 返回数据类型--机器人重置
                self.cmddata_reset = jdata
            elif jdata["cmd"] == CMD_CLOSE_ROBOT:  # 返回数据类型--关闭机器人
                self.cmddata_closeRobot = jdata
            elif jdata["cmd"] == CMD_MOVE_L_SPEED:  # 返回数据类型--设置机器人直线运动速度
                self.cmddata_setMoveLSpeed = jdata
            elif jdata["cmd"] == CMD_MOVE_L_ACC:  # 返回数据类型--设置机器人直线运动加速度
                self.cmddata_setMoveLAccel = jdata
            elif jdata["cmd"] == CMD_MOVE_J_SPEED:  # 返回数据类型--设置机器人关节运动速度
                self.cmddata_setMoveJSpeed = jdata
            elif jdata["cmd"] == CMD_MOVE_J_ACC:  # 返回数据类型--设置机器人关节运动加速度
                self.cmddata_setMoveJAccel = jdata

    def robot_shutdown(self):
        """
        * FUNCTION:    robot_shutdown
        * DESCRIPTION: 关闭机械臂
        * INPUTS:
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.JakaError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        self.disconnect()
        return EpsonErrorType.EpsonError_SUCC

    def enable_robot_event(self):
        return EpsonErrorType.EpsonError_SUCC

    def reset_event(self):
        pass
        # self.epson_client.sendData(CMD_RESET)
        # st_time = time.monotonic()
        # while True:
        #     if self.cmddata_reset is not None:
        #         logger.info("reset_event :{0}".format(self.cmddata_reset))
        #         # 数据check
        #         ret = self.check_recv_data(self.cmddata_reset, CMD_RESET)
        #         if ret != EpsonErrorType.EpsonError_SUCC:
        #             self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot reset error")
        #         else:
        #             return EpsonErrorType.EpsonError_SUCC
        #     if (time.monotonic() - st_time) > TIME_OUT:
        #         self.raise_error(EpsonErrorType.EpsonError_Move, EpsonErrorType.EpsonError_Move, "robot communication timeout")
        #     time.sleep(0.1)

    def set_tool_power_type(self, power_type=0):
        return EpsonErrorType.EpsonError_SUCC

    def set_tool_io_type(self, io_addr=RobotToolIoAddr.TOOL_DIGITAL_IO_0, io_type=RobotToolDigitalIoDir.IO_OUT):
        # todo
        pass

    def set_board_io_status(self, io_type, io_name, io_value):
        return self.set_io_status(io_type, io_name, io_value)

    def set_io_status(self, io_type, io_name, io_value):
        return EpsonErrorType.EpsonError_SUCC

    def get_board_io_status(self, io_type, io_name):
        # todo
        pass

    def check_recv_data(self, data, cmd):
        """"
        * FUNCTION:    check_recv_data
        * DESCRIPTION: check收到的指令是否正常
        * INPUTS:      data 收到的数据对象，cmd 验证的命令
        * NOTES:
        """
        if (data is None) or data == "":
            logger.error("未收到数据 cmd:{0} ".format(cmd))
            return EpsonErrorType.EpsonError_CMD_RETURN_NONE
        if data["cmd"] != cmd:
            logger.error("收到的指令异常 cmd:{0} error:返回的指令名称不正确 recvData-> {1}".format(cmd, json.dumps(data)))
            return EpsonErrorType.EpsonError_COMMUNICATION_ERR
        elif data["state"] == CMD_STATE_ERROR:
            logger.error("收到的状态异常 cmd:{0} error: {1}".format(cmd, data["msg"]))
            return EpsonErrorType.EpsonError_CMD_ERROR
        elif data["state"] == CMD_STATE_BUSY:
            logger.error("收到的状态繁忙 cmd:{0} busy: {1}".format(cmd, data["msg"]))
            return EpsonErrorType.EpsonError_ROBOT_BUSY
        elif data["state"] == CMD_STATE_FINISH:
            return EpsonErrorType.EpsonError_SUCC
        else:
            logger.error("收到的指令异常 cmd:{0} unknown error: recvData-> {1}".format(cmd, json.dumps(data)))
            return EpsonErrorType.EpsonError_CMD_ERROR

    def set_joint_maxacc(self, joint_maxacc=(50, 50, 50, 50, 50, 50)):
        """"
        * FUNCTION:    set_joint_maxacc
        * DESCRIPTION: 设置关节运动最大加速度
        * INPUTS:      joint_maxacc 关节运动最大加速度 百分比
        * NOTES:
        """
        logger.info("set_joint_maxacc  joint_maxacc:{0}".format(joint_maxacc))
        acc = int(joint_maxacc[0])
        if acc < 1:
            acc = 1
        elif acc > 100:
            acc = 100
        self.cmddata_setMoveJAccel = None
        self.epson_client.sendData(CMD_MOVE_J_ACC, str(acc))
        st_time = time.monotonic()
        while True:
            if self.cmddata_setMoveJAccel is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_setMoveJAccel, CMD_MOVE_J_ACC)
                if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                elif ret != EpsonErrorType.EpsonError_SUCC:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                else:
                    return EpsonErrorType.EpsonError_SUCC
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")

    def set_joint_maxvelc(self, joint_maxvelc=(0.50, 0.50, 0.50, 0.50, 0.50, 0.50)):
        """"
        * FUNCTION:    set_joint_maxvelc
        * DESCRIPTION: 设置关节运动最大速度
        * INPUTS:      joint_maxvelc 关节运动最大速度 百分比
        * NOTES:
        """
        logger.info("set_joint_maxvelc joint_maxvelc:{0}".format(joint_maxvelc[0]))
        velc = int(joint_maxvelc[0] * 100)
        if velc < 1:
            velc = 1
        elif velc > 100:
            velc = 100
        self.cmddata_setMoveJSpeed = None
        self.epson_client.sendData(CMD_MOVE_J_SPEED, str(velc))
        st_time = time.monotonic()
        # return EpsonErrorType.EpsonError_SUCC
        while True:
            if self.cmddata_setMoveJSpeed is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_setMoveJSpeed, CMD_MOVE_J_SPEED)
                if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                    logger.error("set_joint_maxvelc errpr： robot busy now")
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                elif ret != EpsonErrorType.EpsonError_SUCC:
                    logger.error("set_joint_maxvelc error： robot state error")
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                else:
                    logger.info("set_joint_maxvelc OK")
                    return EpsonErrorType.EpsonError_SUCC
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")

    def set_end_max_line_velc(self, end_maxvelc=0.50):
        """"
        * FUNCTION:    set_end_max_line_velc
        * DESCRIPTION: 设置末端直线运动最大速度
        * INPUTS:      end_maxvelc 末端直线运动最大速度 百分比
        * NOTES:
        """
        logger.info("set_end_max_line_velc  end_maxvelc:{0}".format(end_maxvelc))
        velc = int(end_maxvelc * 100)
        if velc < 1:
            velc = 1
        elif velc > 100:
            velc = 100
        self.cmddata_setMoveLSpeed = None
        self.epson_client.sendData(CMD_MOVE_L_SPEED, str(velc))
        st_time = time.monotonic()
        while True:
            if self.cmddata_setMoveLSpeed is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_setMoveLSpeed, CMD_MOVE_L_SPEED)
                if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                elif ret != EpsonErrorType.EpsonError_SUCC:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                else:
                    return EpsonErrorType.EpsonError_SUCC
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")

    def set_end_max_line_acc(self, end_maxacc=50):
        """"
        * FUNCTION:    set_end_max_line_acc
        * DESCRIPTION: 设置末端直线运动最大加速度
        * INPUTS:      end_maxacc 末端直线运动最大加速度 百分比
        * NOTES:
        """
        logger.info("set_end_max_line_acc end_maxacc:{0}".format(end_maxacc))
        acc = int(end_maxacc)
        if acc < 1:
            acc = 1
        elif acc > 100:
            acc = 100
        self.cmddata_setMoveLAccel = None
        self.epson_client.sendData(CMD_MOVE_L_ACC, str(acc))
        st_time = time.monotonic()
        while True:
            if self.cmddata_setMoveLAccel is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_setMoveLAccel, CMD_MOVE_L_ACC)
                if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                elif ret != EpsonErrorType.EpsonError_SUCC:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                else:
                    return EpsonErrorType.EpsonError_SUCC
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")

    def setVelc(self, velc):
        """"
        * FUNCTION:    setVelc
        * DESCRIPTION: 关节速度和直线速度一起设置
        * INPUTS:      velc 关节速度和直线速度 百分比
        * NOTES:
        """
        self.set_end_max_line_velc(velc)
        self.set_joint_maxvelc([velc, velc, velc, velc, velc, velc])
        return EpsonErrorType.EpsonError_SUCC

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
        self.cmddata_getRobotState = None
        self.epson_client.sendData(CMD_GET_ROBOT_STATE)
        st_time = time.monotonic()
        while True:
            if self.cmddata_getRobotState is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_getRobotState, CMD_GET_ROBOT_STATE)
                if ret != EpsonErrorType.EpsonError_SUCC:
                    return ret
                else:
                    state = self.cmddata_getRobotState["msg"]
                    if state == "0":
                        return RobotStatus.Stopped
                    elif state == "1":
                        return RobotStatus.Running
                    else:
                        self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")

    def move_joint(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000), pos=(0, 0, 0), ori=(0, 0, 0), issync=True):
        """
        * FUNCTION:    move_joint
        * DESCRIPTION: 机械臂轴动
        * INPUTS:      位置和姿态
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.JakaError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        if pos[0] == 0 and pos[1] == 0 and pos[2] == 0:
            return self.move_joint_agl(joint_radian, issync)

        parameter = str(pos[0] * 1000) + PARA_SPLIT_TXT + str(pos[1] * 1000) + PARA_SPLIT_TXT + str(pos[2] * 1000) + PARA_SPLIT_TXT + \
                    str(math.degrees(ori[0])) + PARA_SPLIT_TXT + str(math.degrees(ori[1])) + PARA_SPLIT_TXT + str(math.degrees(ori[2]))
        self.cmddata_moveJ = None
        if issync == True:
            self.epson_client.sendData(CMD_MOVE_J, parameter)
            st_time = time.monotonic()
            while True:
                if self.cmddata_moveJ is not None:
                    # 数据check
                    ret = self.check_recv_data(self.cmddata_moveJ, CMD_MOVE_J)
                    if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                        self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                    elif ret != EpsonErrorType.EpsonError_SUCC:
                        self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                    else:
                        return EpsonErrorType.EpsonError_SUCC
                if (time.monotonic() - st_time) > 60000:
                    self.raise_error(EpsonErrorType.EpsonError_Move, EpsonErrorType.EpsonError_Move, "robot communication timeout")
                time.sleep(0.1)
        else:
            self.epson_client.sendData(CMD_MOVE_J, parameter)
            return EpsonErrorType.EpsonError_SUCC

    def move_joint_agl(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000), issync=True):
        """
        * FUNCTION:    move_joint
        * DESCRIPTION: 机械臂轴动
        * INPUTS:      位置和姿态
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.JakaError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        parameter = str(math.degrees(joint_radian[0])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[1])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[2])) \
                    + PARA_SPLIT_TXT + str(math.degrees(joint_radian[3])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[4])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[5]))
        self.cmddata_moveJA = None
        if issync == True:
            self.epson_client.sendData(CMD_MOVE_JA, parameter)
            st_time = time.monotonic()
            while True:
                if self.cmddata_moveJA is not None:
                    # 数据check
                    ret = self.check_recv_data(self.cmddata_moveJA, CMD_MOVE_J)
                    if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                        self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                    elif ret != EpsonErrorType.EpsonError_SUCC:
                        self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                    else:
                        return EpsonErrorType.EpsonError_SUCC
                if (time.monotonic() - st_time) > 60000:
                    self.raise_error(EpsonErrorType.EpsonError_Move, EpsonErrorType.EpsonError_Move, "robot communication timeout")
                time.sleep(0.1)
        else:
            self.epson_client.sendData(CMD_MOVE_JA, parameter)
            return EpsonErrorType.EpsonError_SUCC

    def move_line(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000), pos=(0, 0, 0), ori=(0, 0, 0), issync=True):
        """
        * FUNCTION:    move_joint
        * DESCRIPTION: 机械臂直线运动
        * INPUTS:      位置和姿态
        * OUTPUTS:
        * RETURNS:     成功返回: RobotError.JakaError_SUCC
        *              失败返回: 其他
        * NOTES:
        """
        parameter = str(pos[0] * 1000) + PARA_SPLIT_TXT + str(pos[1] * 1000) + PARA_SPLIT_TXT + str(pos[2] * 1000) + PARA_SPLIT_TXT + \
                    str(math.degrees(ori[0])) + PARA_SPLIT_TXT + str(math.degrees(ori[1])) + PARA_SPLIT_TXT + str(math.degrees(ori[2]))
        self.cmddata_moveL = None
        if issync == True:
            self.epson_client.sendData(CMD_MOVE_L, parameter)
            st_time = time.monotonic()
            while True:
                if self.cmddata_moveL is not None:
                    # 数据check
                    ret = self.check_recv_data(self.cmddata_moveL, CMD_MOVE_L)
                    if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                        self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                    elif ret != EpsonErrorType.EpsonError_SUCC:
                        self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                    else:
                        return EpsonErrorType.EpsonError_SUCC
                if (time.monotonic() - st_time) > 60000:
                    self.raise_error(EpsonErrorType.EpsonError_Move, EpsonErrorType.EpsonError_Move, "robot communication timeout")
        else:
            self.epson_client.sendData(CMD_MOVE_L, parameter)
            return EpsonErrorType.EpsonError_SUCC

    def forward_kin(self, joint_radian=(0.000000, 0.000000, 0.000000, 0.000000, 0.000000, 0.000000)):
        """
        * FUNCTION:    forward_kin
        * DESCRIPTION: 正解
        * INPUTS:      joint_radian:六个关节的关节角
        * OUTPUTS:
        * RETURNS:     成功返回: 关节正解结果，结果为详见NOTES
        *              失败返回: None
        *
        * NOTES:       六个关节角 {'joint': [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        *              位置 'pos': [-0.06403157614989634, -0.4185973810159096, 0.816883228463401], 毫米单位
        *              姿态 'ori': [-0.11863209307193756, 0.3820514380931854, 0.0, 0.9164950251579285]}
        """
        parameter = str(math.degrees(joint_radian[0])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[1])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[2])) + PARA_SPLIT_TXT + \
                    str(math.degrees(joint_radian[3])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[4])) + PARA_SPLIT_TXT + str(math.degrees(joint_radian[5]))
        self.cmddata_forwardKin = None
        self.epson_client.sendData(CMD_FORWARD_KIN, parameter)
        st_time = time.monotonic()
        while True:
            if self.cmddata_forwardKin is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_forwardKin, CMD_FORWARD_KIN)
                if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                elif ret != EpsonErrorType.EpsonError_SUCC:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                else:
                    pos_ori = self.cmddata_forwardKin["msg"].split(PARA_SPLIT_TXT)
                    kin = {'joint': joint_radian, 'pos': [float(pos_ori[0])/1000.0, float(pos_ori[1])/1000.0, float(pos_ori[2])/1000.0],
                           'ori': [math.radians(float(pos_ori[3])), math.radians(float(pos_ori[4])), math.radians(float(pos_ori[5]))]}
                    logger.info("正解结果：{0}".format(json.dumps(kin)))
                    return kin
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")

    def get_current_waypoint(self):
        """
        * FUNCTION:    get_current_waypoint
        * DESCRIPTION: 获取机械臂当前位置信息
        * OUTPUTS:
        * RETURNS:     成功返回: 关节位置信息，结果为详见NOTES
        *              失败返回: None
        *
        * NOTES:       六个关节角 {'joint': [1.0, 1.0, 1.0, 1.0, 1.0, 1.0],
        *              位置 'pos': [-0.06403157614989634, -0.4185973810159096, 0.816883228463401],
        *              姿态 'ori': [-0.11863209307193756, 0.3820514380931854, 0.0, 0.9164950251579285]}
        """
        self.cmddata_getCurrentWP = None
        self.epson_client.sendData(CMD_GET_CURRENT_WP)
        st_time = time.monotonic()
        while True:
            if self.cmddata_getCurrentWP is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_getCurrentWP, CMD_GET_CURRENT_WP)
                if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                elif ret != EpsonErrorType.EpsonError_SUCC:
                    self.raise_error(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                else:
                    wp = self.cmddata_getCurrentWP["msg"].replace(" ", "").split(PARA_SPLIT_TXT)
                    pos = [float(wp[0]) / 1000, float(wp[1]) / 1000, float(wp[2]) / 1000]
                    rpy = [math.radians(float(wp[3])), math.radians(float(wp[4])), math.radians(float(wp[5]))]
                    joint = [math.radians(float(wp[6])), math.radians(float(wp[7])), math.radians(float(wp[8])), math.radians(float(wp[9])), math.radians(float(wp[10])), math.radians(float(wp[11]))]
                    return {'joint': joint, 'pos': pos, 'ori': rpy}
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")
            time.sleep(0.1)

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
        parameter = str(pos[0] * 1000) + PARA_SPLIT_TXT + str(pos[1] * 1000) + PARA_SPLIT_TXT + str(pos[2] * 1000) + PARA_SPLIT_TXT + \
                    str(math.degrees(ori[0])) + PARA_SPLIT_TXT + str(math.degrees(ori[1])) + PARA_SPLIT_TXT + str(math.degrees(ori[2]))
        self.cmddata_inverseKin = None
        self.epson_client.sendData(CMD_INVERSE_KIN, parameter)
        st_time = time.monotonic()
        while True:
            if self.cmddata_inverseKin is not None:
                # 数据check
                ret = self.check_recv_data(self.cmddata_inverseKin, CMD_INVERSE_KIN)
                if ret != EpsonErrorType.EpsonError_SUCC:
                    return None
                else:
                    joints = self.cmddata_inverseKin["msg"].split(PARA_SPLIT_TXT)
                    ik = {"joint": [math.radians(float(joints[0])), math.radians(float(joints[1])), math.radians(float(joints[2])), math.radians(float(joints[3])), math.radians(float(joints[4])), math.radians(float(joints[5]))],
                          "pos": pos, "ori": ori}

                    logger.info("逆解结果：{0}".format(json.dumps(ik)))
                    return ik
            if (time.monotonic() - st_time) > TIME_OUT:
                self.raise_error(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")

    def teachMotionStart(self, moveType, joints, pos=[0, 0, 0], ori=[0, 0, 0]):
        """"
        * FUNCTION:    teachMotionStart
        * DESCRIPTION: 设置示教运动开始
        * INPUTS:      moveType:示教运动类型  "MoveL"  or "MoveJ"
        * OUTPUTS:
        * RETURNS:     无
        * NOTES:
        """
        logger.info("teachMotionStart moveType={0}, joints={1}, pos={2}, ori={3}".format(moveType, joints, pos, ori))
        if moveType == "MoveL":
            self.moveStat = True
            self.move_line(joints, pos, ori, False)
        elif moveType == "MoveJ":
            self.moveStat = True
            self.move_joint_agl(joints, False)
            # kin = self.forward_kin(joints)
            # self.move_joint(kin['joint'], kin['pos'], kin['ori'], False)

    def stopMotion(self):
        self.epson_client.sendData(CMD_STOP_MOTION)
        self.moveStat = False
        logger.info("stopMotion epson motion_abort")

    def stop(self):
        self.epson_client.sendData(CMD_STOP_MOTION)
        self.moveStat = False
        logger.info("stopMotion epson stop")

    def isMove(self):
        return self.moveStat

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
        elif vel >= 10 and vel <= 30:
            rate_offset = vel / 100
        elif vel > 1 and vel < 10:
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
        if ik_result != None:
            return {'joint': current_wp["joint"], 'pos': (x, y, z), 'ori': current_wp['ori']}
        else:
            return {'joint': current_wp["joint"], 'pos': (current_wp['pos'][0], current_wp['pos'][1], current_wp['pos'][2]), 'ori': current_wp['ori']}

    def setRotate(self, direction, angle):
        self.moveStat = True
        current_wp = self.get_current_waypoint()

        offset_angle = None
        if direction == "rx":
            offset_angle = [angle, 0.0, 0.0]
        elif direction == "ry":
            offset_angle = [0.0, angle, 0.0]
        elif direction == "rz":
            offset_angle = [0.0, 0.0, angle]

        matrix_origin = OrientationMethod.euler_matrix(current_wp['ori'][0], current_wp['ori'][1], current_wp['ori'][2])
        matrix_offset = OrientationMethod.euler_matrix(offset_angle[0], offset_angle[1], offset_angle[2])
        matrix = np.dot(np.array(matrix_origin), np.array(matrix_offset))
        new_euler = OrientationMethod.euler_from_matrix(matrix)

        logger.info("setRotate ori:{0}".format(current_wp['ori']))
        self.move_joint(tuple(current_wp['joint']), tuple(current_wp['pos']), tuple(new_euler), issync=False)
