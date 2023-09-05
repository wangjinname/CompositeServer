import json
import time
import socket
import threading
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


class EpsonClient(threading.Thread):

    def __init__(self, ip, port, recv_queue, task_timeout=5, is_heart=1, heart_timeout=10):
        super().__init__()
        self.setDaemon(True)
        self.lock = threading.Lock()

        self.__socket = None
        self.__heart = None
        self.__recv_queue = recv_queue
        self.__IPADDR = ip
        self.__PORT = int(port)
        self.__BUFSIZE = 2048
        self.__ISHEART = is_heart
        self.__DEFAULT_TIMEOUT = heart_timeout
        self.__TASK_TIMEOUT = task_timeout

        self.__buffer = ""
        self.__isAlive = False

    @property
    def alive(self):
        return self.__isAlive

    def initialize(self):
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

    def __reconnect(self):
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
                                        jdata = json.loads(data.replace("'", "\""))
                                        if jdata["cmd"] == "keep":  # 心跳包
                                            pass
                                        else:
                                            self.__recv_queue.put(jdata)
                    except Exception as err:
                        logger.error("epsonClient error : {0}".format(str(err)))
                        self.__isAlive = False
                        time.sleep(1.0)
                        # if str(err) == "timed out":
                        #     pass
                        # else:
                        #     self.finalize()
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
                    logger.info("send data {0}".format(sendData))
                else:
                    self.__socket.send((cmd + CMD_SPLIT_TXT + str(parameter) + CMD_END_TXT).encode('utf-8'))
            else:
                raise Exception("Client is not connect.")
        else:
            raise Exception("Client is not initialized.")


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
