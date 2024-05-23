# -*- coding: utf-8 -*-
import json
import time
import socket
import threading
from ..defines import *
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('epson')

CMD_END_TXT = '\r\n'  # EPSON机械臂指令结束符号
CMD_SPLIT_TXT = "?"  # EPSON机械臂接受指令于参数的分隔符号
PARA_SPLIT_TXT = ","  # EPSON机械臂接受参数间的分隔符号
# 命令
CMD_KEEP = "keep"  # 心跳包指令
CMD_GET_CURRENT_WP = "getCurrentWP"  # 获取当前位姿信息
CMD_MOVE_L = "moveL"  # 直线运动
CMD_MOVE_J = "moveJ"  # 关节运动--坐标
CMD_MOVE_JA = "moveJA"  # 关节运动--角度
CMD_FORWARD_KIN = "forwardKin"  # 机器人正解运算
CMD_RESET = "reset"  # 机器人重置
CMD_CLOSE_ROBOT = "closeRobot"  # 关闭机器人
CMD_MOVE_L_SPEED = "setMoveLSpeed"  # 设置机器人直线运动速度
CMD_MOVE_L_ACC = "setMoveLAccel"  # 设置机器人直线运动加速度
CMD_MOVE_J_SPEED = "setMoveJSpeed"  # 设置机器人关节运动速度
CMD_MOVE_J_ACC = "setMoveJAccel"  # 设置机器人关节运动加速度
CMD_GET_ROBOT_STATE = "getRobotState"  # 获取机器人当前运动状态(空闲，繁忙，异常)
CMD_STOP_MOTION = "stopMotion"  # 机器人运动停止
CMD_INVERSE_KIN = "inverseKin"  # 机器人逆解运算

CMD_STATE_FINISH = "finish"  # 命令返回完成
CMD_STATE_ERROR = "error"  # 命令返回异常
CMD_STATE_BUSY = "busy"  # 命令返回当前正繁忙

TIME_OUT = 5  # 通信超时时间


class EpsonErrorType:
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
    EpsonError_STATE_ERROR = -20    # 机器人状态异常
    EpsonError_IO_ControlError = -100  # IO控制失败
    EpsonError_LOGIN_ERR = -101  # login失败
    EpsonError_STARTUP = -102  # STARTUP失败


class EpsonClient(threading.Thread):

    def __init__(self, ip, port, event_callback, task_timeout=5, is_heart=1, heart_timeout=10):
        super().__init__()
        self.setDaemon(True)
        self.__socket = None
        self.__heart = None
        self.__IPADDR = ip
        self.__PORT = int(port)
        self.__BUFSIZE = 2048
        self.__ISHEART = is_heart
        self.__DEFAULT_TIMEOUT = heart_timeout
        self.__TASK_TIMEOUT = task_timeout

        self.__buffer = ""
        self.__isAlive = False
        self.__callback = event_callback
        self.__recv_data = []
        self.__error_flag = 0

    @property
    def alive(self):
        return self.__isAlive

    def initialize(self):
        self.cmddata_initialize()
        if self.__socket is None:
            logger.info("Start to connect socket.")
            connect_times = 0
            while True:
                try:
                    self.__socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    self.__socket.connect((self.__IPADDR, self.__PORT))
                    self.__buffer = ""
                    if self.__ISHEART:
                        self.__socket.settimeout(self.__DEFAULT_TIMEOUT)
                        self.__heart = Heart(self)
                        logger.info("Heart init")
                    self.start()
                    break
                except Exception as err:
                    if "Connection refused" in str(err):
                        connect_times += 1
                        if connect_times > 10:
                            logger.error("Driver Service Connection refused.")
                            raise Exception("Driver Service Connection refused.")
                        continue
            logger.info("Socket connected.")

    def cmddata_initialize(self):
        self.__recv_data = []

    def reset_error(self):
        self.__error_flag = 0

    def __reconnect(self):
        self.cmddata_initialize()
        if self.__ISHEART:
            if self.__heart is not None:
                self.__heart.shutdown()
                self.__heart = None
        if self.__socket is not None:
            try:
                self.__socket.shutdown()
                self.__socket.close()
            except Exception as err:
                print(err)
            finally:
                self.__socket = None
        connect_times = 0
        while True:
            try:
                self.__socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.__socket.connect((self.__IPADDR, self.__PORT))
                self.__socket.settimeout(self.__DEFAULT_TIMEOUT)
                self.__buffer = ""
                if self.__ISHEART:
                    self.__heart = Heart(self)
                self.__isAlive = True
                break
            except Exception as err:
                if "Connection refused" in str(err):
                    if connect_times < 50:
                        connect_times += 1
                    if connect_times < 10:
                        logger.error("Driver Service Reconnection refused.")
                        # raise Exception("Driver Service Reconnection refused.")
                    time.sleep(1)
                    continue
        logger.info("Socket reconnected.")

    def finalize(self):
        if self.__ISHEART:
            if self.__heart is not None:
                self.__heart.shutdown()
        if self.__socket is not None:
            try:
                self.__socket.shutdown()
                self.__socket.close()
            except Exception as err:
                print(err)
            finally:
                self.__socket = None

    def shutdown(self):
        self.finalize()
        self.__isAlive = False
        self.join()

    def run(self):
        self.__isAlive = True
        while True:
            while self.__isAlive:
                if self.__socket is not None:
                    try:
                        msg = self.__socket.recv(self.__BUFSIZE)
                        msg_decode = msg.decode('utf-8')
                        if msg_decode == '':
                            break
                        else:
                            self.__buffer = self.__buffer + msg_decode
                            while self.__buffer != "":
                                end_txt_index = self.__buffer.find(CMD_END_TXT)
                                if end_txt_index < 0:
                                    break
                                else:
                                    data = self.__buffer[:end_txt_index]
                                    self.__buffer = self.__buffer[end_txt_index + len(CMD_END_TXT):]
                                    if len(str(data)) > 0:
                                        jdata = json.loads(data.replace("'", "\""), strict=False)
                                        if jdata["cmd"] == "keep":  # 心跳包
                                            pass
                                        else:
                                            self.recv_data(jdata)
                    except Exception as err:
                        logger.error("epsonClient error : {0}".format(str(err)))
                        self.__isAlive = False
                        time.sleep(1.0)
                else:
                    time.sleep(0.1)
            # 重连
            self.__reconnect()

    def sendData(self, cmd, parameter=""):
        """"
        * FUNCTION:    sendData
        * DESCRIPTION: 发送socket数据给EPSON机械臂服务程序
        * INPUTS:      cmd 命令字符串，parameter 命令参数,多参数用半角逗号分隔
        * NOTES:
        """
        if self.__socket is not None:
            if self.__isAlive:
                if parameter == "":
                    self.__socket.send((cmd + CMD_END_TXT).encode('utf-8'))
                elif isinstance(parameter, int):
                    self.__socket.send((cmd + CMD_SPLIT_TXT + str(parameter) + CMD_END_TXT).encode('utf-8'))
                elif isinstance(parameter, tuple) or isinstance(parameter, list):
                    sendData = cmd + CMD_SPLIT_TXT
                    for index, item in enumerate(parameter, start=0):
                        if index < 1:
                            sendData = sendData + str(item)
                        else:
                            sendData = sendData + PARA_SPLIT_TXT + str(item)
                    self.__socket.send((sendData + CMD_END_TXT).encode('utf-8'))
                else:
                    self.__socket.send((cmd + CMD_SPLIT_TXT + str(parameter) + CMD_END_TXT).encode('utf-8'))
            else:
                raise Exception("Client is not connect.")
        else:
            raise Exception("Client is not initialized.")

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
            logger.error("收到的指令异常 cmd:{0} error:返回的指令名称不正确 recvData-> {1}"
                         .format(cmd, json.dumps(data, ensure_ascii=False)))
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
            logger.error("收到的指令异常 cmd:{0} unknown error: recvData-> {1}"
                         .format(cmd, json.dumps(data, ensure_ascii=False)))
            return EpsonErrorType.EpsonError_CMD_ERROR

    def robot_event_callback(self, sts, msg):
        self.__callback(sts, msg)

    def recv_data(self, jdata):
        """"
         * FUNCTION:    数据接收方法
         * DESCRIPTION: 接受EPSON机械臂数据的线程方法
         * NOTES:
         """
        if jdata["cmd"] == "warning":  # 机器人主动上传的异常信息
            self.robot_event_callback(jdata["state"], jdata["msg"])
            if jdata["state"] == 'error':
                self.__error_flag = 1
        else:
            have_flag = False
            for i in range(len(self.__recv_data)):
                if self.__recv_data[i]["cmd"] == jdata["cmd"]:
                    self.__recv_data[i] = jdata
                    have_flag = True
                    break
            if not have_flag:
                self.__recv_data.append(jdata)

    def clear_recv_data(self, cmd):
        for i in range(len(self.__recv_data)):
            if self.__recv_data[i]["cmd"] == cmd:
                self.__recv_data.pop(i)
                return

    def get_recv_data(self, cmd):
        for item in self.__recv_data:
            if item["cmd"] == cmd:
                return item
        return None

    def execute(self, cmd, parameter="", issync=True, time_out=TIME_OUT):
        self.clear_recv_data(cmd)
        self.sendData(cmd, parameter)
        if issync == True:
            st_time = time.time()
            while True:
                if self.__error_flag < 0:
                    raise RobotError(EpsonErrorType.EpsonError_STATE_ERROR, -20, "robot state error")
                data = self.get_recv_data(cmd)
                if data is not None and len(data) > 0:
                    # 数据check
                    self.clear_recv_data(cmd)
                    ret = self.check_recv_data(data, cmd)
                    if ret == EpsonErrorType.EpsonError_ROBOT_BUSY:
                        raise RobotError(EpsonErrorType.EpsonError_Move, ret, "robot busy now")
                    elif ret != EpsonErrorType.EpsonError_SUCC:
                        raise RobotError(EpsonErrorType.EpsonError_Move, ret, "robot state error")
                    else:
                        if "msg" in data:
                            return data["msg"]
                        else:
                            return EpsonErrorType.EpsonError_SUCC
                if (time.time() - st_time) > time_out:
                    raise RobotError(EpsonErrorType.EpsonError_COMMUNICATION_ERR, EpsonErrorType.EpsonError_COMMUNICATION_ERR, "robot communication timeout")
                time.sleep(0.1)
        else:
            return EpsonErrorType.EpsonError_SUCC



class Heart(threading.Thread):
    def __init__(self, interface, timeout=3):
        super().__init__()
        self.setDaemon(True)
        self.__interface = interface
        self.__timeout = timeout
        self.__isRunning = False
        self.start()

    def run(self):
        logger.info("Client starts sending heartbeat.")
        self.__isRunning = True
        while self.__isRunning:
            try:
                self.__interface.sendData(CMD_KEEP)
            except Exception as err:
                logger.error("send heartbeat error: {0}".format(str(err)))
            time.sleep(self.__timeout)
        logger.info("Heartbeat stopped.")

    def shutdown(self):
        logger.info("Client stops sending heartbeat.")
        self.__isRunning = False
        self.join()
