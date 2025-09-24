# -*- coding: utf-8 -*-
# Thirdparty
import copy
import numpy
import time
import platform
import math
import multiprocessing
from multiprocessing import Queue

# Location
from ..defines import *

# Utils
from Utils.unit import OrientationMethod
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('aubo')

from .libs import libpyauboi5


# 2023.11.14 nyz add
class RobotInfo:
    i3 = dict()
    i3["axis_number"] = '6'
    i3["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i3["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i3["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i3["work_radius"] = '0.625'
    i3["euler_degree_freedom"] = '3'
    c3 = dict()
    c3["axis_number"] = '6'
    c3["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c3["lower"] = '[-174.9, -174.9, -174.9, -174.9, -174.9, -174.9]'
    c3["upper"] = '[174.9, 174.9, 174.9, 174.9, 174.9, 174.9]'
    c3["work_radius"] = '0.625'
    c3["euler_degree_freedom"] = '3'
    i5 = dict()
    i5["axis_number"] = '6'
    i5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i5["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i5["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i5["work_radius"] = '0.8865'
    i5["euler_degree_freedom"] = '3'
    c5 = dict()
    c5["axis_number"] = '6'
    c5["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    c5["lower"] = '[-174.9, -174.9, -174.9, -174.9, -174.9, -174.9]'
    c5["upper"] = '[174.9, 174.9, 174.9, 174.9, 174.9, 174.9]'
    c5["work_radius"] = '0.8865'
    c5["euler_degree_freedom"] = '3'
    i7 = dict()
    i7["axis_number"] = '6'
    i7["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i7["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i7["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i7["work_radius"] = '0.7865'
    i7["euler_degree_freedom"] = '3'
    i10 = dict()
    i10["axis_number"] = '6'
    i10["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i10["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i10["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i10["work_radius"] = '1.35'
    i10["euler_degree_freedom"] = '3'
    i12 = dict()
    i12["axis_number"] = '6'
    i12["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i12["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i12["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i12["work_radius"] = '1.25'
    i12["euler_degree_freedom"] = '3'
    i16 = dict()
    i16["axis_number"] = '6'
    i16["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i16["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i16["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i16["work_radius"] = '0.9675'
    i16["euler_degree_freedom"] = '3'
    i20 = dict()
    i20["axis_number"] = '6'
    i20["axis_type"] = "['revolute', 'revolute', 'revolute', 'revolute', 'revolute', 'revolute']"
    i20["lower"] = '[-359.9, -174.9, -174.9, -174.9, -174.9, -359.9]'
    i20["upper"] = '[359.9, 174.9, 174.9, 174.9, 174.9, 359.9]'
    i20["work_radius"] = '1.65'
    i20["euler_degree_freedom"] = '3'


# /********************************************************************************************************************/
# /********************************************      Aubo Event Defined      ******************************************/
# /********************************************************************************************************************/
class AuboEventType:
    AuboEvent_armCanbusError = 0  # 机械臂CAN总线错误
    AuboEvent_remoteHalt = 1  # 机械臂停止
    AuboEvent_remoteEmergencyStop = 2  # 机械臂远程急停
    AuboEvent_jointError = 3  # 关节错误
    AuboEvent_forceControl = 4  # 力控制
    AuboEvent_exitForceControl = 5  # 退出力控制
    AuboEvent_softEmergency = 6  # 软急停
    AuboEvent_exitSoftEmergency = 7  # 退出软急停
    AuboEvent_collision = 8  # 碰撞
    AuboEvent_collisionStatusChanged = 9  # 碰撞状态改变
    AuboEvent_tcpParametersSucc = 10  # 工具动力学参数设置成功
    AuboEvent_powerChanged = 11  # 机械臂电源开关状态改变
    AuboEvent_armPowerOff = 12  # 机械臂电源关闭
    AuboEvent_mountingPoseChanged = 13  # 安装位置发生改变
    AuboEvent_encoderError = 14  # 编码器错误
    AuboEvent_encoderLinesError = 15  # 编码器线数不一致
    AuboEvent_singularityOverspeed = 16  # 奇异点超速
    AuboEvent_currentAlarm = 17  # 机械臂电流异常
    AuboEvent_toolioError = 18  # 机械臂工具端错误
    AuboEvent_robotStartupPhase = 19  # 机械臂启动阶段
    AuboEvent_robotStartupDoneResult = 20  # 机械臂启动完成结果
    AuboEvent_robotShutdownDone = 21  # 机械臂关机结果
    AuboEvent_atTrackTargetPos = 22  # 机械臂轨迹运动到位信号通知
    AuboEvent_setPowerOnDone = 23  # 设置电源状态完成
    AuboEvent_releaseBrakeDone = 24  # 机械臂刹车释放完成
    AuboEvent_robotControllerStateChaned = 25  # 机械臂控制状态改变
    AuboEvent_robotControllerError = 26  # 机械臂控制错误----一般是算法规划出现问题时返回
    AuboEvent_socketDisconnected = 27  # socket断开连接
    AuboEvent_overSpeed = 28  # 超速
    AuboEvent_algorithmException = 29  # 机械臂算法异常
    AuboEvent_boardIoPoweron = 30  # 外部上电信号
    AuboEvent_boardIoRunmode = 31  # 联动/手动
    AuboEvent_boardIoPause = 32  # 外部暂停信号
    AuboEvent_boardIoStop = 33  # 外部停止信号
    AuboEvent_boardIoHalt = 34  # 外部关机信号
    AuboEvent_boardIoEmergency = 35  # 外部急停信号
    AuboEvent_boardIoRelease_alarm = 36  # 外部报警解除信号
    AuboEvent_boardIoOrigin_pose = 37  # 外部回原点信号
    AuboEvent_boardIoAutorun = 38  # 外部自动运行信号
    AuboEvent_safetyIoExternalEmergencyStope = 39  # 外部急停输入01
    AuboEvent_safetyIoExternalSafeguardStope = 40  # 外部保护停止输入02
    AuboEvent_safetyIoReduced_mode = 41  # 缩减模式输入
    AuboEvent_safetyIoSafeguard_reset = 42  # 防护重置
    AuboEvent_safetyIo3PositionSwitch = 43  # 三态开关1
    AuboEvent_safetyIoOperationalMode = 44  # 操作模式
    AuboEvent_safetyIoManualEmergencyStop = 45  # 示教器急停01
    AuboEvent_safetyIoSystemStop = 46  # 系统停止输入
    AuboEvent_alreadySuspended = 47  # 机械臂暂停
    AuboEvent_alreadyStopped = 48  # 机械臂停止
    AuboEvent_alreadyRunning = 49  # 机械臂运行
    AuboEvent_moveEnterStopState = 1300  # 运动进入到stop阶段
    AuboEvent_collisionLevelChange = 3001  # 运动进入到stop阶段
    AuboEvent_disconnected = 10001  # 机械臂断开连接
    AuboEvent_None = 999999

    # 非错误事件
    NoError = (AuboEvent_forceControl,
               AuboEvent_exitForceControl,
               AuboEvent_tcpParametersSucc,
               AuboEvent_powerChanged,
               AuboEvent_mountingPoseChanged,
               AuboEvent_robotStartupPhase,
               AuboEvent_robotStartupDoneResult,
               AuboEvent_robotShutdownDone,
               AuboEvent_setPowerOnDone,
               AuboEvent_releaseBrakeDone,
               AuboEvent_atTrackTargetPos,
               AuboEvent_robotControllerStateChaned,
               AuboEvent_robotControllerError,
               AuboEvent_algorithmException,
               AuboEvent_alreadyStopped,
               AuboEvent_alreadyRunning,
               AuboEvent_boardIoPoweron,
               AuboEvent_boardIoRunmode,
               AuboEvent_boardIoPause,
               AuboEvent_boardIoStop,
               AuboEvent_boardIoHalt,
               AuboEvent_boardIoRelease_alarm,
               AuboEvent_boardIoOrigin_pose,
               AuboEvent_boardIoAutorun,
               AuboEvent_safetyIoExternalEmergencyStope,
               AuboEvent_safetyIoExternalSafeguardStope,
               AuboEvent_safetyIoReduced_mode,
               AuboEvent_safetyIoSafeguard_reset,
               AuboEvent_safetyIo3PositionSwitch,
               AuboEvent_safetyIoOperationalMode,
               AuboEvent_safetyIoManualEmergencyStop,
               AuboEvent_safetyIoSystemStop,
               AuboEvent_alreadySuspended,
               AuboEvent_alreadyStopped,
               AuboEvent_alreadyRunning,
               AuboEvent_moveEnterStopState,
               AuboEvent_collisionLevelChange
               )

    UserPostEvent = (AuboEvent_robotControllerError,
                     AuboEvent_safetyIoExternalSafeguardStope,
                     AuboEvent_safetyIoSystemStop
                     )
    ClearErrorEvent = (AuboEvent_armCanbusError,
                       AuboEvent_remoteEmergencyStop,
                       AuboEvent_jointError,
                       AuboEvent_collision,
                       AuboEvent_collisionStatusChanged,
                       AuboEvent_encoderError,
                       AuboEvent_encoderLinesError,
                       AuboEvent_currentAlarm,
                       AuboEvent_softEmergency,
                       AuboEvent_exitSoftEmergency
                       )

    def __init__(self):
        pass


class AuboErrorType:
    AuboError_SUCC = 0  # 无错误
    AuboError_Base = 2000
    AuboError_RSHD_INIT_FAILED = AuboError_Base + 1  # 库初始化失败
    AuboError_RSHD_UNINIT = AuboError_Base + 2  # 库未初始化
    AuboError_NoLink = AuboError_Base + 3  # 无链接
    AuboError_Move = AuboError_Base + 4  # 机械臂移动错误
    AuboError_ControlError = AuboError_Base + AuboEventType.AuboEvent_robotControllerError
    AuboError_LOGIN_FAILED = AuboError_Base + 5  # 机械臂登录失败
    AuboError_NotLogin = AuboError_Base + 6  # 机械臂未登录
    AuboError_ERROR_ARGS = AuboError_Base + 7  # 参数错误

    def __init__(self):
        pass


# /********************************************************************************************************************/
# /*******************************************      Aubo Robot Controller      ****************************************/
# /********************************************************************************************************************/
class Auboi5RobotNew:
    # 客户端个数
    __client_count = 0

    def __init__(self, config):
        Auboi5RobotNew.__client_count += 1
        # Config
        self.config = config
        # State related
        self.rshd = -1
        self.connected = False
        self.last_error = None
        self.is_estop = False
        # Callback handle
        self.callback = None
        # Event Enabled flag
        self.event_enabled = False
        # Coordinate related
        self.coordinate = {}
        # Teach motion related
        # 2023.04.11 nyz add
        self.motion_queue = Queue()
        self.motion_process = multiprocessing.Process(target=self.teach_motion, args=(self.motion_queue,))
        self.motion_process.daemon = True
        self.motion_target = None
        self.move_state = False
        # 2023.04.11 nyz add end
        # Rotate motion related
        # self.rotate = None

    def __del__(self):
        Auboi5RobotNew.__client_count -= 1
        self.uninitialize()

    # 2023.11.14 nyz add
    def get_robot_info(self, model):
        return RobotInfo.__dict__[model]

    @staticmethod
    def initialize():
        """
            初始化机械臂控制库

            :return:
        """
        if libpyauboi5.initialize() != AuboErrorType.AuboError_SUCC:
            raise RobotError(RobotErrorType.RobotError_LibNotInit, "'libpyauboi5' initialize failed")

    @staticmethod
    def uninitialize():
        """
            反初始化机械臂控制库

            :return:
        """
        libpyauboi5.uninitialize()

    def create_context(self):
        """
            创建机械臂控制上下文句柄

            :return:
        """
        self.rshd = libpyauboi5.create_context()
        return self.rshd

    def get_context(self):
        """
            获取机械臂当前控制上下文

            :return:
        """
        return self.rshd

    def connect(self):
        """
            链接机械臂

            :return:
        """
        ip = '127.0.0.1'
        if "ip" in self.config.keys():
            ip = self.config["ip"]
        port = 8899
        if "port" in self.config.keys():
            port = self.config["port"]
        logger.info("connect ip={0}, port={1}".format(ip, port))
        if self.rshd >= 0:
            if not self.connected:
                if libpyauboi5.login(self.rshd, ip, port) == AuboErrorType.AuboError_SUCC:
                    self.connected = True
                    time.sleep(0.3)
                    return AuboErrorType.AuboError_SUCC
                    # self.rotate = RotateProcess(ip, port)
                    # self.rotate.ProcessStart()
                else:
                    raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                                     "Login failed with ip: %s, port: %s" % (ip, port))
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized")

    def disconnect(self):
        """
            断开机械臂链接

            :return:
        """
        if self.rshd >= 0 and self.connected:
            libpyauboi5.logout(self.rshd)
            self.connected = False
            time.sleep(0.5)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def robot_startup(self):
        """
            启动机械臂（使能上电，设置碰撞等级，末端工具，运动学参数等）

            :return:
        """
        collision = 6
        if "collision" in self.config.keys():
            collision = self.config["collision"]
        tool_dynamics = RobotDefaultParameters.tool_dynamics
        if "payload" in self.config.keys():
            tool_dynamics["payload"] = self.config["payload"]
        if "COM" in self.config.keys():
            tool_dynamics["position"] = self.config["COM"]

        # update by nyz 2024.2.1
        if self.rshd == -1:
            libpyauboi5.initialize()
            self.rshd = libpyauboi5.create_context()

        if not self.connected:
            ret = self.connect()
            if ret != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_ConnectFailed,
                                 "Robot connect error with code: %s. "
                                 "Please check the RobotControlBox and network, then try again later." % ret)
        # update by nyz 2024.2.1 end

        self.check_event()
        # 设置工具端电源为24V
        self.set_tool_power_type(RobotToolPowerType.OUT_24V)
        # 设置工具端IO_0和IO_1为输出
        self.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_0, RobotToolDigitalIoDir.IO_OUT)
        self.set_tool_io_type(RobotToolIoAddr.TOOL_DIGITAL_IO_1, RobotToolDigitalIoDir.IO_OUT)
        # 初始化全局配置文件
        self.init_profile()
        if self.rshd >= 0 and self.connected:
            libpyauboi5.robot_startup(self.rshd, collision, tool_dynamics)
            time.sleep(0.5)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def init_profile(self):
        """
            初始化机械臂控制全局属性

            :return:
        """
        if self.rshd >= 0 and self.connected:
            libpyauboi5.init_global_move_profile(self.rshd)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def robot_shutdown(self):
        """
            关闭机械臂（失能掉电等）

            :return:
        """
        if self.rshd >= 0 and self.connected:
            libpyauboi5.robot_shutdown(self.rshd)
            time.sleep(0.5)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    # 2024.05.22 sjhuang add
    def robot_stop(self):
        """
            停止当前机械臂运动

            :return:
        """
        self.move_pause()
        self.move_faststop()
        try:
            if self.motion_process is not None:
                self.motion_process.terminate()
        except Exception as err:
            print(repr(err))
        self.move_state = False

    def check_event(self):
        """
            检查机械臂是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error
        if self.rshd == -1 or not self.connected:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "no socket link")

    def reset_event(self):
        """
            重置机械臂异常

            :return:
        """
        if self.last_error is not None:
            self.last_error = None

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    def enable_robot_event(self):
        """
            使能事件回调

            :return:
        """
        if self.rshd >= 0 and self.connected:
            self.set_robot_event_callback(self.robot_event_callback)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def robot_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        # print("aubo callback event={0}".format(event))
        # 2023.04.11 nyz add end
        if event['type'] == AuboEventType.AuboEvent_softEmergency \
                or (event['type'] == 2403 and event['content'] == "Robot teachpendant emergency stop") \
                or (event['type'] == 2401 and event['content'] == "Robot extern emergency stop"):
            print("aubo callback event={0}".format(event))
            self.is_estop = True
        if event['type'] == AuboEventType.AuboEvent_exitSoftEmergency:
            print("aubo callback event={0}".format(event))
            self.is_estop = False
        if event['type'] == AuboEventType.AuboEvent_robotStartupDoneResult \
                and "RobotStartupDone." in event['content']:
            print("aubo callback event={0}".format(event))
            self.is_estop = False
        # update by nyz 2024.2.1
        if (event['type'] == 2600 and "power off" in event['content']) or event['code'] == 10007 or \
                event['code'] == 10003 or ("no socket link" in event['content']):
            self.disconnect()
        # update by nyz 2024.2.1 end

        if event['type'] == 39 and event['code'] == 0:
            return

        if event['type'] not in AuboEventType.NoError:
            message = "Event type{0} code={1} msg={2}".format(event['type'], event['code'], event['content'])
            self.last_error = RobotError(RobotErrorType.RobotError_Event, message)
            # 外部回调
            if callable(self.callback):
                self.callback({'type': RobotErrorType.RobotError_Event, 'content': message})

    def robot_register_callback(self, callback):
        """
            注册事件回调

            :return:
        """
        self.callback = callback

    def set_robot_event_callback(self, callback):
        """
            设置机械臂事件回调函数

            :return:
        """
        if self.rshd >= 0 and self.connected:
            libpyauboi5.set_robot_event_callback(self.rshd, callback)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    # ///////////////////////////////////////////////////////////
    # IO function declarations
    # ///////////////////////////////////////////////////////////
    def get_board_io_config(self, io_type=RobotIOType.User_DO):
        """
            获取面板IO配置

            :param io_type: IO类型

            :return:
                IO配置
                [{"id": ID
                 "name": "IO名字"
                 "addr": IO地址
                 "type": IO类型
                 "value": IO当前值},]
        """
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_board_io_config(self.rshd, io_type)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    # TODO 有方法缺失，需测试
    def set_io_status(self, io_name, io_value):
        if io_value != 0 and io_value != 1:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, "The io_value is wrong")

        type, io, no = io_name.split("_")
        index = int(no)
        name = self.get_do_name(type, io, index)
        if io != "O":
            raise RobotError(RobotErrorType.RobotError_ExecuteError, "The io_name is wrong")

        if "EndTool" in type:
            self.set_tool_io_status(name, io_value)
            time.sleep(1)
            value = self.get_tool_io_status(name)
        elif "ControlBox" in type:
            self.set_board_io_status(RobotIOType.User_DO, name, io_value)
            time.sleep(1)
            value = self.get_board_io_status(RobotIOType.User_DO, name)
        elif "Extend" in type:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, "Extend IO type is not supported by aubo")
        else:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, "The IO type is wrong")
        if int(value) != io_value:
            raise RobotError(RobotErrorType.RobotError_ExecuteError, "set_io_status is error")

    # TODO 有方法缺失，需测试
    # 2024.07.08 check class by nyz add
    def read_io_status(self, io_name):
        type, io, no = io_name.split("_")
        index = int(no)
        name = self.get_do_name(type, io, index)

        if self.rshd >= 0 and self.connected:
            if "EndTool" in type:
                return self.get_tool_io_status(name)
            elif "ControlBox" in type:
                return self.get_board_io_status(RobotIOType.User_DI, name)
            elif "Extend" in type:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Extend IO type is not supported by aubo")
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")
    # 2023.07.08 check class by nyz add end

    def get_do_name(self, type, io, index):
        if "ControlBox" in type:
            if io == "I":
                return "U_DI_" + str(index).zfill(2)
            else:
                return "U_DO_" + str(index).zfill(2)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "IO type not supported.")


    def get_board_io_status(self, io_type, io_name):
        """
            获取IO状态

            :param io_type: 类型
            :param io_name: 名称

            :return:
                IO状态 double数值(数字IO，返回0或1,模拟IO返回浮点数）
        """
        if self.rshd >= 0 and self.connected:
            board_io_status = libpyauboi5.get_board_io_status(self.rshd, io_type, io_name)
            if board_io_status is None:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Get board io status failed")
            else:
                return int(board_io_status)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def set_board_io_status(self, io_type, io_name, io_value):
        """
            设置IO状态

            :param io_type: 类型
            :param io_name: 名称
            :param io_value: 状态数值(数字IO，返回0或1,模拟IO返回浮点数）

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.set_board_io_status(self.rshd, io_type, io_name, io_value)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Set board io status failed")
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def set_tool_power_type(self, power_type=RobotToolPowerType.OUT_0V):
        """
            设置工具端电源类型

            :param power_type:  电源类型
                                RobotToolPowerType.OUT_0V
                                RobotToolPowerType.OUT_12V
                                RobotToolPowerType.OUT_24V

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.set_tool_power_type(self.rshd, power_type)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Set tool power type failed")
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def get_tool_power_type(self):
        """
            获取工具端电源类型

            :return:
                电源类型，包括如下：
                    RobotToolPowerType.OUT_0V
                    RobotToolPowerType.OUT_12V
                    RobotToolPowerType.OUT_24V
        """
        if self.rshd >= 0 and self.connected:
            tool_power_type = libpyauboi5.get_tool_power_type(self.rshd)
            if tool_power_type is None:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Get tool power type failed")
            else:
                return tool_power_type
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def set_tool_io_type(self, io_addr=RobotToolIoAddr.TOOL_DIGITAL_IO_0,
                         io_type=RobotToolDigitalIoDir.IO_OUT):
        """
            设置工具端数字IO类型

            :param io_addr: 工具端IO地址
            :param io_type: 工具端IO类型

            :return:
                IO类型，包括如下：
                    RobotToolDigitalIoDir.IO_IN
                    RobotToolDigitalIoDir.IO_OUT
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.set_tool_io_type(self.rshd, io_addr, io_type)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Set tool power type failed")
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def get_tool_power_voltage(self):
        """
            获取工具端电压数值

            :return:
                返回电压数值，单位（伏特）
        """
        if self.rshd >= 0 and self.connected:
            tool_power_voltage = libpyauboi5.get_tool_power_voltage(self.rshd)
            if tool_power_voltage is None:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Get tool power voltage failed")
            else:
                return tool_power_voltage
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def get_tool_io_status(self, io_name):
        """
            获取工具端IO状态

            :param io_name: IO名称

            :return: 返回工具端IO状态
        """
        if self.rshd >= 0 and self.connected:
            tool_io_status = libpyauboi5.get_tool_io_status(self.rshd, io_name)
            if tool_io_status is None:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Get tool io status failed")
            else:
                return tool_io_status
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def set_tool_io_status(self, io_name, io_status):
        """
            设置工具端IO状态

            :param io_name: 工具端IO名称
            :param io_status: 工具端IO状态，取值范围（0或1）

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.set_tool_do_status(self.rshd, io_name, io_status)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Set tool io status failed")
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    # ///////////////////////////////////////////////////////////
    # Motion function declarations
    # ///////////////////////////////////////////////////////////
    def set_joint_acc(self, maxacc):
        """
            设置关节运动加速度

            :param maxacc: 关节运动最大加速度

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            libpyauboi5.set_joint_maxacc(self.rshd, (maxacc, maxacc, maxacc, maxacc, maxacc, maxacc))
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def set_joint_vel(self, maxvel):
        """
            设置关节运动速度

            :param maxvel: 关节运动最大速度

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            libpyauboi5.set_joint_maxvelc(self.rshd, (maxvel, maxvel, maxvel, maxvel, maxvel, maxvel))
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def set_line_acc(self, maxacc):
        """
            设置末端直线运动加速度

            :param maxacc: 末端直线运动加速度

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            libpyauboi5.set_end_max_line_acc(self.rshd, maxacc)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def set_line_vel(self, maxvel):
        """
            设置末端直线运动速度

            :param maxvel: 末端直线运动速度

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            libpyauboi5.set_end_max_line_velc(self.rshd, maxvel)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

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
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_joint(self.rshd, tuple(joints), block)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Move joint error with code: %s" % result)
            # Motion blocking
            if block:
                while True:
                    time.sleep(0.1)
                    if self.get_robot_state() != RobotStatus.Running:
                        break
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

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
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_line(self.rshd, tuple(joints))
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Move line error with code: %s" % result)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def move_rotate(self, user_coord, rotate_axis, rotate_angle):
        """
            保持当前位置变换姿态做旋转运动

            :param user_coord: 用户坐标系
                user_coord = {'coord_type': 2,  # BaseCoordinate-0, EndCoordinate-1, WorldCoordinate-2
                    'calibrate_method': 0,
                    'calibrate_points':
                        {"point1": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                         "point2": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                         "point3": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)},
                    'tool_desc':
                        {"pos": (0.0, 0.0, 0.0),
                         "ori": (1.0, 0.0, 0.0, 0.0)}
                }
            :param rotate_axis: 转轴(x,y,z) 例如：(1,0,0)表示沿Y轴转动
            :param rotate_angle: 旋转角度 单位（rad）

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_rotate(self.rshd, user_coord, rotate_axis, rotate_angle)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Move rotate error with code: %s" % result)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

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
        if self.rshd >= 0:
            return libpyauboi5.forward_kin(self.rshd, tuple(joints))
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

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
        if self.rshd >= 0:
            result = libpyauboi5.inverse_kin(self.rshd, tuple(joints), tuple(pos), tuple(ori))
            if result is None:
                raise RobotError(RobotErrorType.RobotError_ExecuteError, "Inverse kin error")
            target = result['joint']
            if last_joints is not None:
                for i in range(len(joints)):
                    previews = joints[i] - last_joints[i]
                    offset = target[i] - joints[i]
                    if previews * offset < 0.0:
                        raise RobotError(RobotErrorType.RobotError_ExecuteError,
                                         "Inverse_kin error")
            return result
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def move_stop(self):
        """
            停止机械臂运动

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_stop(self.rshd)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Move stop error with code: %s" % result)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    # 2023.04.11 nyz add
    def move_faststop(self):
        """
            快速停止机械臂运动

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_stop(self.rshd)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Move faststop error with code: %s" % result)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")
    # 2023.04.11 nyz add end

    def move_pause(self):
        """
            暂停机械臂运动

            :return:
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_pause(self.rshd)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Move pause error with code: %s" % result)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def move_continue(self):
        """
            暂停后回复机械臂运动

            :return
        """
        self.check_event()
        if self.rshd >= 0 and self.connected:
            result = libpyauboi5.move_continue(self.rshd)
            if result != AuboErrorType.AuboError_SUCC:
                raise RobotError(RobotErrorType.RobotError_MoveError, "Move continue error with code: %s" % result)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    # 2023.04.11 nyz add
    def stop_motion(self):
        """
             停止示教运动

             :return:
        """
        self.move_pause()
        self.move_stop()
        if self.motion_process is not None:
            self.motion_process.terminate()
        self.move_state = False
        return True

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
        self.motion_target = {'joint': joints, 'pos': pos, 'ori': ori}
        self.motion_process = multiprocessing.Process(target=self.teach_motion, args=(self.motion_queue,))
        self.motion_process.daemon = True
        self.motion_queue.empty()
        self.motion_process.start()
        self.move_state = True
        self.motion_queue.put(move_type)

    def teach_motion(self, queue):
        """
            示教运动执行进程方法

            :param queue: 执行队列

            :return:
        """
        while True:
            msg = queue.get()
            if self.motion_target is not None:
                if msg == "MoveL":
                    self.move_line(self.motion_target['joint'], self.motion_target['pos'], self.motion_target['ori'])
                elif msg == "MoveJ":
                    self.move_joint(self.motion_target['joint'], self.motion_target['pos'], self.motion_target['ori'])
                elif msg == "MoveRotate":
                    self.move_joint(self.motion_target['joint'], self.motion_target['pos'], self.motion_target['ori'])

    def motion_process_is_alive(self):
        return self.move_state
    # 2023.04.11 nyz add end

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
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_current_waypoint(self.rshd)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def get_robot_state(self):
        """
            获取机械臂当前状态

            :return 机械臂当前状态
                    机械臂当前停止:RobotStatus.Stopped
                    机械臂当前运行:RobotStatus.Running
                    机械臂当前暂停:RobotStatus.Paused
                    机械臂当前暂停:RobotStatus.Error
        """
        if self.rshd >= 0 and self.connected:
            return libpyauboi5.get_robot_state(self.rshd)
        else:
            raise RobotError(RobotErrorType.RobotError_ConnectFailed, "RSHD uninitialized or not login")

    def get_max_value(self, direction, work_radius, vel):
        """
            计算机械臂XYZ平移最大值时的关节角度

            :param direction: 方向
            :param work_radius: 工作半径
            :param vel: 速度

            :return 最大值时关节角度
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
                # print("Forward kinematic: %s" % wp)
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
                        # print("Forward kinematic: %s" % wp)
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

# # 2023.06.13 nyz add
#     def toRxRyZero(self):
#         now_position = libpyauboi5.get_current_waypoint(self.rshd)
#         joints = now_position['joint']
#         pos = now_position['pos']
#         ori = now_position['ori']
#         rotation_matrix = OrientationMethod.quaternion_matrix([ori[1], ori[2], ori[3], ori[0]])
#         euler = OrientationMethod.euler_from_matrix(rotation_matrix)
#         if euler[0] < 45.0 and euler[0] > -45.0:
#             euler[0] = 0.0
#         elif euler[0] > 135.0 and euler[0] <= 180.0:
#             euler[0] = 180.0
#         elif euler[0] < -135.0 and euler[0] >= -180.0:
#             euler[0] = -180.0
#         else:
#             raise Exception("The current angle deviation is too large.")
#         if euler[1] < 45.0 and euler[1] > -45.0:
#             euler[1] = 0.0
#         elif euler[1] > 135.0 and euler[1] <= 180.0:
#             euler[1] = 180.0
#         elif euler[1] < -135.0 and euler[1] >= -180.0:
#             euler[1] = -180.0
#         else:
#             raise Exception("The current angle deviation is too large.")
#         rotation_matrix = OrientationMethod.euler_matrix(euler[0], euler[1], euler[2])
#         qt = OrientationMethod.quaternion_from_matrix(rotation_matrix)
#         ori = [qt[3], qt[0], qt[1], qt[2]]
#         ik_result = libpyauboi5.inverse_kin(self.rshd, joints, pos, ori)
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxvelc(self.rshd, (0.1, 0.1, 0.1, 0.1, 0.1, 0.1))
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxacc(self.rshd, (0.5, 0.5, 0.5, 0.5, 0.5, 0.5))
#         libpyauboi5.move_joint(self.rshd, tuple(ik_result['joint']), True)
#         return True
#
#     def adjustPoseLevel(self, source_rx, source_ry, target_rx, target_ry, jvel, jacc):
#         dx = target_rx - source_rx
#         dy = target_ry - source_ry
#         position = libpyauboi5.get_current_waypoint(self.rshd)
#         # 返回的路点信息格式
#         value = {'joint': None, 'pose': None, 'location': None}
#         joints = position['joint']
#         pos = position['pos']
#         ori = position['ori']
#         # 6关节 弧度转角度
#         value["joint"] = [math.degrees(joint) for joint in joints]
#         # 4原数转欧拉角 (以矩阵为中介)
#         rotation_matrix = OrientationMethod.quaternion_matrix(ori)
#         euler = OrientationMethod.euler_from_matrix(rotation_matrix)
#         logger.info("now euler ={0}".format(euler))
#         euler[0] = euler[0] - dx      # 电子水平仪安装方向和傲博的末端x坐标方向相反
#         euler[1] = euler[1] + dy
#         if euler[0] > 180.0:
#             euler[0] = euler[0] - 360.0
#         elif euler[0] < -180.0:
#             euler[0] = euler[0] + 360.0
#         logger.info("to euler ={0}".format(euler))
#         rotation_matrix = OrientationMethod.euler_matrix(euler[0], euler[1], euler[2])
#         qt = OrientationMethod.quaternion_from_matrix(rotation_matrix)
#         ori = [qt[3], qt[0], qt[1], qt[2]]
#         ik_result = libpyauboi5.inverse_kin(self.rshd, joints, pos, ori)
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxvelc(self.rshd, (0.1, 0.1, 0.1, 0.1, 0.1, 0.1))
#         # 设置关节最大加速度
#         libpyauboi5.set_joint_maxacc(self.rshd, (0.5, 0.5, 0.5, 0.5, 0.5, 0.5))
#         libpyauboi5.move_joint(self.rshd, tuple(ik_result['joint']), True)
#         return True
# # 2023.06.13 nyz add end


# 2023.04.11 nyz add
class RotateProcess:
    def __init__(self, ip, port):
        self.rotateQueue = Queue()
        self.stopQueue = Queue()
        self.ip = ip
        self.port = port
        self.rotateProcess = None
        self.stopProcess = None
        self.move_state = False

    def ProcessStart(self):
        self.rotateProcess = multiprocessing.Process(target=self.teachRotate, args=(self.rotateQueue,))
        self.rotateProcess.daemon = True
        self.rotateProcess.start()
        self.stopProcess = multiprocessing.Process(target=self.stopRotate, args=(self.stopQueue,))
        self.stopProcess.daemon = True
        self.stopProcess.start()

    def stopRotate(self, stopQueue):
        # 初始化机械臂控制库
        libpyauboi5.initialize()
        # 创建机械臂控制上下文句柄
        rshd = libpyauboi5.create_context()
        # 链接机械臂服务器
        if libpyauboi5.login(rshd, self.ip, self.port) != 0:
            logger.error("stopRotate process connect error. ")
            return False
        while True:
            msg = stopQueue.get()
            if msg == "stop":
                libpyauboi5.move_pause(rshd)
                libpyauboi5.move_faststop(rshd)

    def teachRotate(self, rotateQueue):
        # 初始化机械臂控制库
        libpyauboi5.initialize()
        # 创建机械臂控制上下文句柄
        rshd = libpyauboi5.create_context()
        # 链接机械臂服务器
        if libpyauboi5.login(rshd, self.ip, self.port) != 0:
            logger.error("stopRotate process connect error. ")
            return False

        user_coord = {
            'coord_type': 1,  # BaseCoordinate-0, EndCoordinate-1, WorldCoordinate-2
            'calibrate_method': 0,
            'calibrate_points': {
                "point1": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                "point2": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
                "point3": (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            },
            'tool_desc': {
                "pos": (0.0, 0.0, 0.0),
                "ori": (1.0, 0.0, 0.0, 0.0)
            }
        }
        libpyauboi5.set_end_max_angle_velc(rshd, 0.01)
        libpyauboi5.set_end_max_angle_acc(rshd, 0.1)

        while True:
            msg = rotateQueue.get()
            try:
                cmd = msg.split("_")
                if cmd[0] in ("rx", "ry", "rz"):
                    direction = (1, 0, 0) if cmd[0] == "rx" else ((0, 1, 0) if cmd[0] == "ry" else (0, 0, 1))
                    angle = float(cmd[1])
                    while True:
                        ret = libpyauboi5.move_rotate(rshd, user_coord, direction, angle)
                        if ret == 21010:
                            if angle > 0.1:
                                angle -= 0.1
                            elif angle < -0.1:
                                angle += 0.1
                            else:
                                break
                        else:
                            break
                elif cmd[0] == "velc":
                    v = 0.1 if (float(cmd[1]) * 0.1) > 0.1 else (float(cmd[1]) * 0.1)
                    libpyauboi5.set_end_max_angle_velc(rshd, v)
                    libpyauboi5.set_end_max_angle_acc(rshd, 0.1)
            except:
                pass

    def is_move(self):
        """
            是否运动中

            :return: 运动状态
        """
        return self.move_state

    def set_rotate(self, direction, angle):
        """
            转动姿态

            :param direction: 转动方向
            :param angle: 转动角度

            :return:
        """
        self.move_state = True
        self.rotateQueue.put(direction + "_" + str(angle))

    def set_vel(self, velc):
        """
            设置示教速度

            :param velc: 示教速度

            :return:
        """
        self.rotateQueue.put("velc_" + str(velc))

    def stop(self):
        """
            结束示教运动

            :return:
        """
        self.move_state = False
        self.stopQueue.put("stop")

    def get_max_angle(self, direction):
        """
            计算 机械臂当前最大变化角度

            :param direction: 方向

            :return: 最大变化角度
        """
        angle = 0.0
        if direction == "rx+" or direction == "rx-":
            angle = 0.3
        elif direction == "ry+" or direction == "ry-":
            angle = 0.5
        elif direction == "rz+" or direction == "rz-":
            angle = 0.8
        if direction == "rx+" or direction == "ry+" or direction == "rz+":
            return angle
        elif direction == "rx-" or direction == "ry-" or direction == "rz-":
            return -angle
        else:
            return 0

# 2023.04.11 nyz add end
