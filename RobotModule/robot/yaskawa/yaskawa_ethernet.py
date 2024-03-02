# -*- coding: utf-8 -*-
import time
import socket
import threading
import numbers

from defines import *
from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('Yaskawa')


# *********************************************************************************************************************#
#
# 驱动
#
# *********************************************************************************************************************#
def _initialized(func):
    """ prior decorator. """

    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], YASKAWA):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement.'
            raise AssertError(XIMAGING_ERROR_YASKAWA_INIT, error_message)

        _self = args[0]
        if not _self.is_initialized:
            error_message = "YASKAWA driver is not initialized."
            raise AssertError(XIMAGING_ERROR_YASKAWA_INIT, error_message)
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class YASKAWA(object):
    def __init__(self):
        self.__ip = None
        self.__port = None
        self.__timeout = None
        self.__ethernet = None

        self.__is_initialized = False

    @property
    def is_initialized(self):
        return self.__is_initialized

    def initialize(self, ip, port, timeout=5):
        if not self.__is_initialized:
            self.__ip = ip
            self.__port = port
            self.__timeout = timeout
            self.__ethernet = YASKAWAEthernet(self.__ip, self.__port, self.__timeout)
            self.__is_initialized = True

    def finalize(self):
        if self.__is_initialized:
            if self.__ethernet is not None:
                self.__ethernet.finalize()
                self.__ip = None
                self.__port = None
                self.__timeout = None

    @_initialized
    def RALARM(self):
        """
            错误报警代码读取

            :return: 应答 Data-1,Data-2,Data-3,Data-4, ・・・  ,Data-10
        """
        result = yaskawa.interact(COMMAND_RALARM, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if len(result_split) != LENGTH_RALARM:
            raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RALARM data length.")
        else:
            return [{"code": result_split[0], "data": result_split[1]},
                    {"code": result_split[2], "data": result_split[3]},
                    {"code": result_split[4], "data": result_split[5]},
                    {"code": result_split[6], "data": result_split[7]},
                    {"code": result_split[8], "data": result_split[9]}]

    @_initialized
    def RPOSJ(self):
        """
            关节坐标系的坐标位置读取

            :return: 关节数据 Data-1,Data-2,Data-3,Data-4, ・・・  ,Data-12（6轴以下机器人）
        """
        result = yaskawa.interact(COMMAND_RPOSJ, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if len(result_split) != LENGTH_RPOSJ:
            raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RPOSJ data length.")
        else:
            return [int(data.strip()) for data in result_split[:6]]

    @_initialized
    def RPOSC(self, coordinate, external):
        """
            指定坐标系的当前值读取

            并且可以知道外部轴的有・无

            :param coordinate: 坐标系
            :param external: 是否有外部轴
            :return: 坐标数据 Data-1,Data-2,Data-3,Data-4, ・・・  ,Data-14（6轴以下机器人）
        """
        if not isinstance(coordinate, int) or coordinate not in range(COORDINATE_BASE, COORDINATE_USER64 + 1):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'coordinate'")

        if not isinstance(external, int):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'external' must be type of integer")

        param = "%s,%s" % (coordinate, external)
        result = yaskawa.interact(COMMAND_RPOSC, param, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if external:
            if len(result_split) != LENGTH_RPOSC_WITH_EXTERNAL:
                raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RPOSC data length.")
            else:
                return {"coordinate": [float(data.strip()) for data in result_split[:6]],
                        "shape": int(result_split[6].strip()), "tool_number": int(result_split[7].strip()),
                        "external": [int(data.strip()) for data in result_split[8:]]}
        else:
            if len(result_split) != LENGTH_RPOSC:
                raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RPOSC data length.")
            else:
                return {"coordinate": [float(data.strip()) for data in result_split[:6]],
                        "shape": int(result_split[6].strip()), "tool_number": int(result_split[7].strip()),
                        "external": []}

    @_initialized
    def RSTATS(self):
        """
            模式状态，循环状态，动作状态，报警错误状态，伺服状态的读取

            :return: 位数据 Data-1,Data-2
        """
        result = yaskawa.interact(COMMAND_RSTATS, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if len(result_split) != LENGTH_RSTATS:
            raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RSTATS data length.")
        else:
            return [int(data.strip()) for data in result_split]

    @_initialized
    def RJSEQ(self):
        """
            读取当前的程序名，行编号，步编号

            :return: 当前程序数据 Data-1,Data-2,Data-3
        """
        result = yaskawa.interact(COMMAND_RJSEQ, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if len(result_split) != LENGTH_RJSEQ:
            raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RJSEQ data length.")
        else:
            return {"name": result_split[0].strip(),
                    "row_number": int(result_split[1].strip()),
                    "step_number": int(result_split[2].strip())}

    @_initialized
    def JWAIT(self):
        pass

    @_initialized
    def RGROUP(self):
        """
            通过CGROUP命令和CTASK命令设定的当前控制轴组 以及人物选择状态的读取

            :return: 相关信息 Data-1,Data-2,Data-3
        """
        result = yaskawa.interact(COMMAND_RGROUP, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if len(result_split) != LENGTH_RGROUP:
            raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RGROUP data length.")
        else:
            return [int(data.strip()) for data in result_split]

    @_initialized
    def RJDIR(self, job_name="*"):
        """
            读取程序全名或者母程序中附属的程序名称

            :param job_name: 程序名称，支持‘*‘号
            :return: 程序名称 Name-1,Name-2,・・・,Name-N
        """
        param = str(job_name)
        result = yaskawa.interact(COMMAND_RJDIR, param, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        return [data.strip() for data in result_split]

    @_initialized
    def RUFRAME(self, user_coordinate):
        """
            读取指定用户的坐标数据

            :param user_coordinate: 用户坐标系
            :return: 坐标数据 Data-1Data-2,・・・,Data-28
        """
        if not isinstance(user_coordinate, int) or user_coordinate not in range(COORDINATE_USER1, COORDINATE_USER64 + 1):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'user_coordinate'.")

        param = str(user_coordinate)
        result = yaskawa.interact(COMMAND_RUFRAME, param, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if len(result_split) != LENGTH_RUFRAME:
            raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected RUFRAME data length.")
        else:
            return {"ORG": [float(data.strip()) for data in result_split[:6]], "ORG_shape": int(result_split[6]),
                    "XX": [float(data.strip()) for data in result_split[7:13]], "XX_shape": int(result_split[13]),
                    "XY": [float(data.strip()) for data in result_split[14:20]], "XY_shape": int(result_split[20]),
                    "tool_number": int(result_split[21]),
                    "external": [int(data.strip()) for data in result_split[22:]]}

    @_initialized
    def SAVEV(self, variable_type, variable_number):
        """
            读取变量数据

            :param variable_type: 变量的种类
            :param variable_number: 变量编号
            :return: 程序名称 Name-1,Name-2,・・・,Name-N
        """
        if not isinstance(variable_type, int) \
                or variable_type not in range(VARIABLE_TYPE_BYTES, VARIABLE_TYPE_STRING + 1):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'variable_type'.")

        if not isinstance(variable_number, int):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'variable_number' must be type of integer.")

        param = "%s,%s" % (variable_type, variable_number)
        result = yaskawa.interact(COMMAND_SAVEV, param, with_return=True)
        result_split = result.split(self.__ethernet.DOT)
        if variable_type in [VARIABLE_TYPE_BYTES, VARIABLE_TYPE_INTEGER,
                             VARIABLE_TYPE_DOUBLE, VARIABLE_TYPE_REAL, VARIABLE_TYPE_STRING]:
            if len(result_split) != LENGTH_SAVEV:
                raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected SAVEV data length.")
            else:
                return result_split[0].strip()
        else:
            type = int(result_split[0].strip())
            if type:
                if len(result_split) != LENGTH_SAVEV_PULSE:
                    raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected SAVEV data length.")
                else:
                    return {"type": type, "data": [int(data.strip()) for data in result_split[1:7]],
                            "tool_number": int(result_split[7])}
            else:
                if len(result_split) != LENGTH_SAVEV_POSITION:
                    raise ExecuteError(XIMAGING_ERROR_YASKAWA_DATA_LENGTH, "Unexpected SAVEV data length.")
                else:
                    return {"type": type, "coordinate": int(result_split[1]),
                            "data": [float(data.strip()) for data in result_split[2:8]], "shape": int(result_split[8]),
                            "tool_number": int(result_split[9])}

    @_initialized
    def HOLD(self, action):
        """
            进行HOLD的ON/OFF操作

            :param action: HOLD动作
            :return:
        """
        if not isinstance(action, int) or action not in [HOLD_ON, HOLD_OFF]:
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'action'.")

        param = str(action)
        yaskawa.interact(COMMAND_HOLD, param)

    @_initialized
    def RESET(self):
        """
            对机械手的报警进行复位

            :return:
        """
        yaskawa.interact(COMMAND_RESET)

    @_initialized
    def CANCEL(self):
        """
            进行错误取消

            :return:
        """
        yaskawa.interact(COMMAND_RESET)

    @_initialized
    def MODE(self, mode):
        """
            选择模式

            :param mode: 模式
            :return:
        """
        if not isinstance(mode, int) or mode not in [MODE_TEACH, MODE_PLAY]:
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'mode'.")

        param = str(mode)
        yaskawa.interact(COMMAND_MODE, param)

    @_initialized
    def CYCLE(self, cycle_number):
        """
            选择循环

            :param cycle_number: 指定循环编号
            :return:
        """
        if not isinstance(cycle_number, int) or cycle_number not in [HOLD_OFF, HOLD_ON]:
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'cycle_number'.")

        param = str(cycle_number)
        yaskawa.interact(COMMAND_CYCLE, param)

    @_initialized
    def SVON(self, action):
        """
            进行伺服电源的ON/OFF

            通过此命令伺服ON的时候，请连接机器人专用端子台（MTX）的外部伺服ON（EXSVON）信号的29和 30

            :param action: 指定循环编号
            :return:
        """
        if not isinstance(action, int) or action not in [SERVO_OFF, SERVO_ON]:
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'action'.")

        param = str(action)
        yaskawa.interact(COMMAND_SVON, param)

    @_initialized
    def HLOCK(self, action):
        """
            设定示教编程器和 I/O的操作信号的联锁。联锁为ON时，仅可执行以下操作

            - 示教编程器的非常停止

            - Ｉ/O 的模式切换，外部启动，外部伺服ON，循环切换，I/O 禁止、PP/PANEL 禁止、主程序调出以外的输入信号。

            示教编程器在编辑中或者通过其他的功能访问文件时，不能使用HLOCK

            :param action: 设定联锁状态
            :return:
        """
        if not isinstance(action, int) or action not in [LOCK_OFF, LOCK_ON]:
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'action'.")

        param = str(action)
        yaskawa.interact(COMMAND_HLOCK, param)

    @_initialized
    def MDSP(self, message):
        """
            接受消息数据时，在YRC1000的示教编程器的远程画面下显示消息。若不是远程，强制切换到远程画面。显示MDSP命令的消息。

            :param message: 显示信息 （最大 30byte 字符串）
            :return:
        """
        if len(str(message)) > MDSP_MAX_LENGHT:
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "MDSP message too long")

        param = str(message)
        yaskawa.interact(COMMAND_MDSP, param)

    @_initialized
    def CGROUP(self, robot_group, axis_group):
        """
            主机控制功能是指改变各种操作命令的对象控制组的命令

            YRC1000可以操作多个机器人和工装轴。此时，RPOSJ 等命令的对象控制组在变更的时候可以使用

            电源接通时，指定了机器人1，基座轴1，工装轴1（有基座轴和工装轴时）

            :param robot_group: 指定机器人控制轴组
            :param axis_group: 指定工装轴控制轴组
            :return:
        """
        if not isinstance(robot_group, int) or robot_group not in range(ROBOT_GROUP7, ROBOT_GROUP8 + 1):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'cycle_number'.")

        if not isinstance(axis_group, int) or axis_group not in range(AXIS_GROUP1, AXIS_GROUP24 + 1):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'cycle_number'.")

        robot_group_value = 1 << robot_group
        axis_group_value = 1 << axis_group
        param = "%s,%s" % (robot_group_value, axis_group_value)
        yaskawa.interact(COMMAND_CGROUP, param)

    @_initialized
    def CTASK(self, data):
        """
            切换与主机控制功能有关的控制对象任务的功能。

            接通电源或者没有获得独立控制的许可时，请参照以下：

            - 电源接通时，作为对象任务的主任务变为选择的状态。

            - 没有获得独立控制许可的系统不能使用这个命令.

            :param data: 指定任务
            :return:
        """
        param = str(data)
        yaskawa.interact(COMMAND_CTASK, param)

    @_initialized
    def START(self, job_name):
        """
            开始程序。

            操作时指定程序名时，此程序能附带对应主程序，则从该程序的开头开始执行

            未指定程序名时，未设定的程序从当前行开始执行。

            :param job_name: 开始动作程序名称
            :return:
        """
        param = str(job_name)
        yaskawa.interact(COMMAND_START, param)

    @_initialized
    def MOVJ(self, vel_rate, coordinate, x, y, z, rx, ry, rz, shape, tool_number, external='0,0,0,0,0,0'):
        """
            向指定的坐标系位置进行关节动作。

            :param vel_rate: 动作速度（0.01 ～ 100.0％）
            :param coordinate: 动作速度的指定坐标系
            :param x: X 坐标值（单位mm、小数点第 3 位有効）
            :param y: Y 坐标值（单位mm、小数点第 3 位有効）
            :param z: Z 坐标值（单位mm、小数点第 3 位有効）
            :param rx: 手腕姿勢 Rx 坐标值（单位 °、小数点第 4 位有効）
            :param ry: 手腕姿勢 Ry 坐标值（单位 °、小数点第 4 位有効）
            :param rz: 手腕姿勢 Rz 坐标值（单位 °、小数点第 4 位有効）
            :param shape: 形态
            :param tool_number: 工具编号 （0 ～ 63）
            :param external: 外部轴
            :return:
        """
        if not isinstance(vel_rate, numbers.Number) or VEL_RATE_MIN > vel_rate < VEL_RATE_MAX:
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'vel_rate' out of range.")

        if not isinstance(coordinate, int) or coordinate not in range(COORDINATE_BASE, COORDINATE_USER64 + 1):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "Unrecognized 'coordinate'")

        if not isinstance(x, numbers.Number):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'x' must be type of number.")

        if not isinstance(y, numbers.Number):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'y' must be type of number.")

        if not isinstance(z, numbers.Number):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'z' must be type of number.")

        if not isinstance(rx, numbers.Number):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'rx' must be type of number.")

        if not isinstance(ry, numbers.Number):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'ry' must be type of number.")

        if not isinstance(rz, numbers.Number):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'rz' must be type of number.")

        if not isinstance(shape, int):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'shape' must be type of integer.")

        if not isinstance(tool_number, int):
            raise ParamError(XIMAGING_ERROR_YASKAWA_PARAM, "'tool_number' must be type of integer.")

        param = "%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s" \
                % (vel_rate, coordinate, x, y, z, rx, ry, rz, shape, tool_number, external)
        yaskawa.interact(COMMAND_MOVJ, param)






class IResponse(object):
    """
        返回消息类
    """
    def __init__(self, cmd, msg):
        self.cmd = cmd
        self.msg = msg

    def __str__(self):
        return "(cmd: %s, msg: %s)" % (self.cmd, self.msg)


class YASKAWAEthernet(object):
    """
        安川机器人通讯协议实现类
    """
    ####################################################################################################################
    # 定义
    QUEUE_SIZE = 128
    INDEX = 0

    CR = "\r"
    LF = "\n"

    SPLIT = ":"
    DOT = ","

    SUCCESS = "OK"
    FAILED = "NG"
    ERROR = "ERROR"

    IS_KEEP_ALIVE = False

    LOCK = threading.RLock()

    def __init__(self, ip, port, timeout=5.0):
        self.__IPADDR = ip
        self.__PORT = port
        self.__TIMEOUT = timeout

        self.__socket = None

        self.__buffer = ""
        self.__buffer_lock = False

    def interact(self, cmd, message=None, with_return=False):
        """
            指令交互

            :param cmd: 命令
            :param message: 命令相关参数
            :param with_return: 命令是否有返回值
            :return: 指令返回值
        """
        while self.__buffer_is_locked():
            time.sleep(0.01)

        self.__lock_buffer()
        self.__buffer = ""
        # 连接端口
        try:
            return_frame = ""
            # region 开始请求
            self.__socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.__socket.settimeout(self.__TIMEOUT)
            self.__socket.connect((self.__IPADDR, self.__PORT))
            # 发送Robot Access指令
            if self.IS_KEEP_ALIVE:
                self.__socket.send(self.__to_frame(COMM_TYPE_CONNECT,
                                                   COMMAND_ROBOT_ACCESS, DATA_ROBOT_ACCESS).encode("utf8"))
            else:
                self.__socket.send(
                    self.__to_frame(COMM_TYPE_CONNECT, COMMAND_ROBOT_ACCESS).encode("utf8"))
            response = self.__recv(COMM_TYPE_CONNECT, COMMAND_ROBOT_ACCESS)
            key_frame_split = response.msg.split(self.SPLIT)
            if len(key_frame_split) < 2:
                raise CommError(XIMAGING_ERROR_YASKAWA_INIT, "The format of '%s' is wrong" % response.msg)
            else:
                key_result = key_frame_split[0].strip()
                key_data = key_frame_split[1].strip()
                if key_result != self.SUCCESS or RESPONSE_ROBOT_ACCESS not in key_data:
                    raise CommError(XIMAGING_ERROR_YASKAWA_INIT,
                                    "Robot access failed with error: %s" % response.msg)
            # endregion

            # 发送指令
            self.__socket.send(self.__to_frame(COMM_TYPE_REQUEST, cmd, message).encode("utf8"))
            response = self.__recv(COMM_TYPE_REQUEST, cmd, message, with_return)
            key_frame_split = response.msg.split(self.SPLIT)
            if len(key_frame_split) < 2:
                raise CommError(XIMAGING_ERROR_YASKAWA_RECV, "The format of '%s' is wrong" % response.msg)
            else:
                key_result = key_frame_split[0].strip()
                key_cmd = key_frame_split[1].strip()
                if key_result != self.SUCCESS or cmd != key_cmd:
                    raise CommError(XIMAGING_ERROR_YASKAWA_RECV,
                                    "Command response failed with error: %s" % response.msg)

            if message is not None:
                # 发送参数
                self.__socket.send(self.__to_frame(COMM_TYPE_DATA, cmd, message).encode("utf8"))
                response = self.__recv(COMM_TYPE_DATA, cmd, message, with_return)
                if with_return:
                    key_frame_split = response.msg.split(self.SPLIT)
                    if len(key_frame_split) < 2:
                        return_frame = key_frame_split[0]
                    else:
                        key_result = key_frame_split[0].strip()
                        key_cmd = key_frame_split[1].strip()
                        if key_result != self.ERROR:
                            raise CommError(XIMAGING_ERROR_YASKAWA_RECV,
                                            "Command response failed with error: %s" % response.msg)
                        else:
                            raise CommError(XIMAGING_ERROR_YASKAWA_RECV, "Command error: %s" % key_cmd)
                else:
                    if RESPONSE_REQUEST_NO_RETURN != response.msg.strip():
                        key_frame_split = response.msg.split(self.SPLIT)
                        if len(key_frame_split) < 2:
                            raise CommError(XIMAGING_ERROR_YASKAWA_RECV,
                                            "The format of '%s' is wrong" % response.msg)
                        else:
                            key_result = key_frame_split[0].strip()
                            key_cmd = key_frame_split[1].strip()
                            if key_result != self.ERROR:
                                raise CommError(XIMAGING_ERROR_YASKAWA_RECV,
                                                "Command response failed with error: %s" % response.msg)
                            else:
                                raise CommError(XIMAGING_ERROR_YASKAWA_RECV,
                                                "Command response failed with error: %s" % key_cmd)
            else:
                if with_return:
                    response = self.__recv(COMM_TYPE_DATA, cmd, message, with_return)
                    key_frame_split = response.msg.split(self.SPLIT)
                    if len(key_frame_split) < 2:
                        return_frame = key_frame_split[0]
                    else:
                        key_result = key_frame_split[0].strip()
                        key_cmd = key_frame_split[1].strip()
                        if key_result != self.ERROR:
                            raise CommError(XIMAGING_ERROR_YASKAWA_RECV,
                                            "Command response failed with error: %s" % response.msg)
                        else:
                            raise CommError(XIMAGING_ERROR_YASKAWA_RECV,
                                            "Command response failed with error: %s" % key_cmd)
            return return_frame
        except BaseError as err:
            raise err
        except Exception as err:
            raise CommError(XIMAGING_ERROR_YASKAWA_SEND,
                            "Interact Yaskawa ethernet failed with error: %s" % repr(err))
        finally:
            self.finalize()
            self.__unlock_buffer()

    def finalize(self):
        """
            断开连接

            :return:
        """
        if self.__socket is not None:
            try:
                self.__socket.shutdown(2)
                self.__socket.close()
                self.__socket = None
                self.__buffer = ""
            except Exception as err:
                logger.info("Close socket, error report: %s." % repr(err))

    def __recv(self, comm_type, cmd, msg=None, with_return=False):
        """
            接收数据

            :param comm_type: 通讯类型
            :param cmd: 命令
            :param msg: 命令对应参数
            :param with_return: 是否有返回值
            :return: 返回接收到的数据
        """
        while True:
            try:
                msg = self.__socket.recv(2048)
                if msg == b'':
                    raise Exception("Receive empty msg.")
                else:
                    self.__buffer += msg.decode("utf8")
                    # print("recv: ", self.__buffer)
                    if self.__buffer != "":
                        if comm_type == COMM_TYPE_CONNECT or comm_type == COMM_TYPE_REQUEST:
                            first_tail = self.__buffer.find(self.CR + self.LF)
                            if first_tail != -1:
                                key_frame = self.__buffer[:first_tail]
                                self.__buffer = self.__buffer[first_tail + len(self.CR + self.LF):]
                                return IResponse(cmd, key_frame)
                        else:
                            first_tail = self.__buffer.find(self.CR)
                            if first_tail != -1:
                                if first_tail < (len(self.__buffer) - 1) and self.LF == self.__buffer[first_tail + 1]:
                                    first_tail = first_tail + 1
                                    key_frame = self.__buffer[:first_tail]
                                    self.__buffer = self.__buffer[first_tail + len(self.CR + self.LF):]
                                    return IResponse(cmd, key_frame)
                                else:
                                    key_frame = self.__buffer[:first_tail]
                                    self.__buffer = self.__buffer[first_tail + len(self.CR):]
                                    return IResponse(cmd, key_frame)
            except Exception as err:
                if 'timed out' in repr(err):
                    pass
                else:
                    raise CommError(XIMAGING_ERROR_YASKAWA_RECV, "Unknown error: %s" % repr(err))

    def __to_frame(self, comm_type, cmd, message=None):
        """
            生成消息帧

            :param comm_type: 通讯类型
            :param cmd: 命令
            :param message: 命令消息
            :return: 返回消息帧
        """
        try:
            if comm_type == COMM_TYPE_CONNECT:
                key_frame = "%s %s" % (comm_type, cmd)
                frame = key_frame + self.CR + self.LF
                if message is not None:
                    frame = "%s %s" % (frame, message)
            elif comm_type == COMM_TYPE_REQUEST:
                if message is not None:
                    length = len(message) + 1 # 算上尾部的CR
                else:
                    length = 0
                key_frame = "%s %s %s" % (comm_type, cmd, length)
                frame = key_frame + self.CR + self.LF
            elif comm_type == COMM_TYPE_DATA:
                frame = message + self.CR
            else:
                raise CommError(XIMAGING_ERROR_YASKAWA_COMM_TYPE, "Unrecognized communication type")
            # print(frame)
            return frame
        except BaseError as err:
            raise err
        except Exception as err:
            raise CommError(XIMAGING_ERROR_YASKAWA_FRAME, "Can not generate to frame with error: %s" % repr(err))

    def __lock_buffer(self):
        """
            加消息锁

            :return:
        """
        self.LOCK.acquire()
        self.__buffer_lock = True
        self.LOCK.release()

    def __unlock_buffer(self):
        """
            解消息锁

            :return:
        """
        self.LOCK.acquire()
        self.__buffer_lock = False
        self.LOCK.release()

    def __buffer_is_locked(self):
        """
            消息锁状态

            :return:
        """
        return self.__buffer_lock


if __name__ == "__main__":
    yaskawa = YASKAWAEthernet("192.168.6.50", 80)

    # start_time = time.monotonic()
    # print("COMMAND_RALARM: ", yaskawa.interact(COMMAND_RALARM, with_return=True))
    # print(time.monotonic() - start_time)
    #
    # start_time = time.monotonic()
    # print("COMMAND_RPOSJ: ", yaskawa.interact(COMMAND_RPOSJ, with_return=True))
    # print(time.monotonic() - start_time)
    #
    # start_time = time.monotonic()
    # print("COMMAND_RPOSC: ", yaskawa.interact(COMMAND_RPOSC, "0,0", with_return=True))
    # print(time.monotonic() - start_time)

    start_time = time.monotonic()
    print("COMMAND_HOLD: ", yaskawa.interact(COMMAND_HOLD, "0"))
    print(time.monotonic() - start_time)

    yaskawa.finalize()




