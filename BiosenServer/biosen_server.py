# -*- coding: utf-8 -*-
import socket
import threading
import time
import re

from .manager.clientmanager import ClientManager
from .manager.taskmanager import TaskManager
from .utils.configureloader import ConfigureLoader
from Utils.defines import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('BiosenServer')


class Converter(object):
    __buffer_lock = False
    __debug_buffer_lock = False

    def __init__(self, server="socket"):
        """
            消息解析器-用于分包和从消息中提取任务

            :param server: 注册的服务类别
        """
        self.__server = server

        self.__buffer = ""
        self.__task_manager = TaskManager(self.__server)
        self.__task_manager.start()

    def add_message(self, addr, msg):
        """
            添加消息，生成任务

            :param addr: 客户端地址
            :param msg: 从TCP接收到的消息字符串
            :return:
        """
        while self.__buffer_is_locked():
            time.sleep(0.001)

        self.__buffer = self.__buffer + msg
        self.__generate_task_message(addr)

    def __generate_task_message(self, addr):
        """
            消息分包，添加到任务对接

            :param addr: 客户端地址

            :return:
        """
        self.__lock_buffer()
        try:
            while not self.__buffer == "":
                # 查找包头
                if self.__buffer.startswith(BASE_START):
                    # 查找包尾
                    first_tail = self.__buffer.find(TERMINATOR)
                    if first_tail == -1:
                        break
                    else:
                        # 分包
                        msg = self.__buffer[:first_tail]
                        self.__buffer = self.__buffer[first_tail + len(TERMINATOR):]
                        # 添加到任务队列
                        # if msg.count(BASE_START) == msg.count(BASE_STOP):
                        self.__task_manager.add_task_message(addr, msg)
                else:
                    # 剔除包头前异常数据
                    first_header = self.__buffer.find(BASE_START)
                    if first_header == -1:
                        self.__buffer = ""
                    else:
                        self.__buffer = self.__buffer[first_header:]
        except Exception as err:
            print(repr(err))
        finally:
            self.__unlock_buffer()

    def __lock_buffer(self):
        """
            加消息锁

            :return:
        """
        self.__buffer_lock = True

    def __unlock_buffer(self):
        """
            解消息锁

            :return:
        """
        self.__buffer_lock = False

    def __buffer_is_locked(self):
        """
            消息锁状态

            :return:
        """
        return self.__buffer_lock

    def shutdown(self):
        """
            关闭消息解析器

            :return:
        """
        self.__unlock_buffer()
        self.__task_manager.shutdown()


class BiosenServerSingleton(type):
    """
        Biosen 驱动服务单例类
    """
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(BiosenServerSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class BiosenServer(threading.Thread, metaclass=BiosenServerSingleton):
    def __init__(self):
        """
            Biosen 驱动服务
        """
        super().__init__()
        self.setDaemon(True)
        # 句柄
        self.__sock = None
        self.__converter = None
        self.__clientmanager = ClientManager()
        # 加载配置
        configureloader = ConfigureLoader()
        self.__IPADDR = configureloader.get_config("NETWORK", "ip")
        self.__PORT = int(configureloader.get_config("NETWORK", "port"))
        self.__BUFSIZE = int(configureloader.get_config("NETWORK", "buffer"))
        self.__DEFAULT_TIMEOUT = int(configureloader.get_config("NETWORK", "timeout"))
        self.__MAX_CLIENT = 1
        try:
            self.__MAX_CLIENT = int(configureloader.get_config("NETWORK", "max_client"))
        except Exception as err:
            logger.warning("Server can not get max_client configuration, default 1 client")

        # 状态标志
        self.__isTriggered = False
        self.__isAlive = False
        self.__isEnable = False

    @property
    def isEnable(self):
        return self.__isEnable

    @property
    def isAlive(self):
        return self.__isAlive

    # 2023.07.10 sjhuang add
    @property
    def clients(self):
        return self.__clientmanager.clients()

    def run(self):
        """
            服务线程

            :return:
        """
        self.__isAlive = True
        # 准备Socket地址
        if self.__prepare_for_socket():
            # 主循环
            while self.__isAlive:
                # 关闭使能触发
                if self.__isTriggered:
                    time.sleep(0.5)
                    self.__isEnable = False
                    continue

                # 初始化Socket
                self.__isEnable = True
                if self.__initialize_socket():
                    # 等待客户端连接
                    self.__wait_for_client()
        logger.info("Server Finalized")

    def __prepare_for_socket(self):
        """
            自动获取当前设备的Socket地址

            :return:
        """
        logger.info("Get host ip: %s, port: %s" % (self.__IPADDR, self.__PORT))
        return True

    def __initialize_socket(self):
        """
            初始化Socket

            :return:
        """
        # 创建Socket句柄
        is_busy = False
        self.__sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        while self.__isAlive:
            if self.__isTriggered:
                return False

            try:
                self.__sock.bind((self.__IPADDR, self.__PORT))
                is_busy = False
                break
            except Exception as err:
                if not is_busy:
                    logger.warning("IP is busy now, error report: %s" % repr(err))
                    is_busy = True
                time.sleep(1)
        # 开始监听
        self.__sock.listen(self.__MAX_CLIENT)
        logger.info("Initialize Server with ip: %s, port: %s, Max client %s"
                    % (self.__IPADDR, str(self.__PORT), self.__MAX_CLIENT))
        return True

    def __wait_for_client(self):
        """
            客户端接入

            :return:
        """
        # 初始化消息解释器
        self.__converter = Converter()
        while not self.__isTriggered:
            try:
                if len(self.__clientmanager.clients()) < self.__MAX_CLIENT:
                    logger.info("Server is ready to accept client.")
                # 等待客户端连接
                c_sock, c_addr = self.__sock.accept()
                if c_sock is not None:
                    if len(self.__clientmanager.clients()) >= self.__MAX_CLIENT:
                        logger.warning("Client ip: %s, port: %s attempts to login. "
                                       "Shutdown already" % (c_addr[0], str(c_addr[1])))
                        print(self.__clientmanager.clients())
                        # c_sock.shutdown(2)
                        c_sock.close()
                        continue

                    # c_sock.settimeout(self.__DEFAULT_TIMEOUT)
                    c_sock.setblocking(False)
                    c_sock.settimeout(0.0)
                    self.__clientmanager.login(c_sock, c_addr)
                    self.__clientmanager.bufsize = self.__BUFSIZE
                    logger.info("Client login with ip: %s, port: %s" % (c_addr[0], str(c_addr[1])))
                    print(self.__clientmanager.clients())
                    t = threading.Thread(target=self.__recv, args=(c_addr,))
                    t.setDaemon(True)
                    t.start()
                    print("socket client thread start ip: %s, port: %s" % (c_addr[0], str(c_addr[1])))
            except Exception as err:
                logger.warning("Server catch an unknown error: %s." % repr(err))
        self.__converter.shutdown()
        logger.info("Server is disabled.")
        return True

    def __recv(self, addr):
        # 消息接受
        start = time.monotonic()
        while self.__clientmanager.isLogin(addr):
            try:
                msg = self.__clientmanager.recv(addr)
                msg = msg.decode('utf-8')
                if msg == '':
                    logger.info("ip: %s, port: %s, Receive empty msg" % (addr[0], str(addr[1])))
                    self.__clientmanager.shutdown(addr)
                else:
                    start = time.monotonic()
                    self.__converter.add_message(addr, msg)
            except BlockingIOError as err:
                if time.monotonic() - start > self.__DEFAULT_TIMEOUT:
                    # 忽略 or 踢出客户端
                    # pass
                    self.__clientmanager.shutdown(addr)
                    logger.warning("ip: %s, port: %s, timed out." % (addr[0], str(addr[1])))
                else:
                    time.sleep(0.05)
            except Exception as err:
                # 非超时异常
                if str(err) != 'timed out':
                    self.__clientmanager.shutdown(addr)
                    logger.warning("ip: %s, port: %s, Catch an error: %s."
                                   % (addr[0], str(addr[1]), repr(err)))
                # 超时异常
                else:
                    # 忽略 or 踢出客户端
                    # pass
                    self.__clientmanager.shutdown(addr)
                    logger.warning("ip: %s, port: %s, Catch an error: %s."
                                   % (addr[0], str(addr[1]), repr(err)))
        print(self.__clientmanager.clients())
        logger.info("Client ip: %s, port: %s is logout." % (addr[0], str(addr[1])))

    def __finalize_socket(self):
        """
            结束Socket服务器

            :return:
        """
        if self.__clientmanager.isLogin():
            self.__clientmanager.shutdown()
        if self.__sock is not None:
            try:
                # self.__sock.shutdown(2)
                self.__sock.close()
                self.__sock = None
            except Exception as err:
                logger.warning("Close socket, error report: %s" % repr(err))

    def enable(self):
        """
            使能Biosen服务

            :return:
        """
        self.__isTriggered = False

    def disable(self):
        """
            失能Biosen服务

            :return:
        """
        logger.info("Disable socket")
        self.__isTriggered = True
        self.__finalize_socket()
        logger.info("Disable socket successfully")

    def stop(self):
        """
            停止Biosen服务

            :return:
        """
        if not self.__isTriggered:
            self.disable()

        self.__isAlive = False
        self.join()

    @staticmethod
    def biosen_config():
        """
            获取Biosen服务设置

            :return:
        """
        configureloader = ConfigureLoader()
        return {"equipment_id": configureloader.get_config("DEVICE", "equipment_id"),
                "http_uri": configureloader.get_config("DEVICE", "http_uri")}

    @staticmethod
    def update_biosen_config(equipment_id=None, url=None):
        """
            更新Biosen服务设置

            :param equipment_id: 设备ID
            :param url: 中控后端数据推送地址
            :return:
        """
        configureloader = ConfigureLoader()
        if equipment_id is not None:
            if "id" in str(equipment_id).lower():
                configureloader.set_config("DEVICE", "equipment_id", equipment_id)
        if url is not None:
            configureloader.set_config("DEVICE", "http_uri", url)


class BiosenDebugSingleton(type):
    """
        Biosen 驱动调试服务单例类
    """
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(BiosenDebugSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class BiosenDebug(threading.Thread, metaclass=BiosenServerSingleton):
    def __init__(self):
        """
            Biosen 驱动调试服务
        """
        super().__init__()
        self.setDaemon(True)
        # 句柄
        self.__sock = None
        self.__converter = None
        self.__clientmanager = ClientManager()
        # 加载配置
        configureloader = ConfigureLoader()
        self.__IPADDR = configureloader.get_config("DEBUG", "ip")
        self.__PORT = int(configureloader.get_config("DEBUG", "port"))
        self.__BUFSIZE = int(configureloader.get_config("DEBUG", "buffer"))
        self.__DEFAULT_TIMEOUT = int(configureloader.get_config("DEBUG", "timeout"))
        self.__MAX_CLIENT = 1
        try:
            self.__MAX_CLIENT = int(configureloader.get_config("DEBUG", "max_client"))
        except Exception as err:
            logger.warning("Debug Server can not get max_client configuration, default 1 client")

        # 状态标志
        self.__isTriggered = False
        self.__isAlive = False
        self.__isEnable = False

    @property
    def isEnable(self):
        return self.__isEnable

    @property
    def isAlive(self):
        return self.__isAlive

    # 2023.07.10 sjhuang add
    @property
    def clients(self):
        return self.__clientmanager.clients(server="debug")

    def run(self):
        """
            调试服务线程

            :return:
        """
        self.__isAlive = True
        # 准备Socket地址
        if self.__prepare_for_socket():
            # 主循环
            while self.__isAlive:
                # 关闭使能触发
                if self.__isTriggered:
                    time.sleep(0.5)
                    self.__isEnable = False
                    continue

                # 初始化Socket
                self.__isEnable = True
                if self.__initialize_socket():
                    # 等待客户端连接
                    self.__wait_for_client()
        logger.info("Debug Server Finalized")

    def __prepare_for_socket(self):
        """
            自动获取当前设备的Socket地址

            :return:
        """
        logger.info("Get Debug Server host ip: %s, port: %s" % (self.__IPADDR, self.__PORT))
        return True

    def __initialize_socket(self):
        """
            初始化Socket

            :return:
        """
        # 创建Socket句柄
        is_busy = False
        self.__sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        while self.__isAlive:
            if self.__isTriggered:
                return False

            try:
                self.__sock.bind((self.__IPADDR, self.__PORT))
                is_busy = False
                break
            except Exception as err:
                if not is_busy:
                    logger.warning("Debug Server IP is busy now, error report: %s" % repr(err))
                    is_busy = True
                time.sleep(1)
        # 开始监听
        self.__sock.listen(self.__MAX_CLIENT)
        logger.info("Initialize Debug Server with ip: %s, port: %s, Max client %s"
                    % (self.__IPADDR, str(self.__PORT), self.__MAX_CLIENT))
        return True

    def __wait_for_client(self):
        """
            客户端接入

            :return:
        """
        # 初始化消息解释器
        self.__converter = Converter(server="debug")
        while not self.__isTriggered:
            try:
                if len(self.__clientmanager.clients(server="debug")) < self.__MAX_CLIENT:
                    logger.info("Debug Server is ready to accept client.")
                # 等待客户端连接
                c_sock, c_addr = self.__sock.accept()
                if c_sock is not None:
                    if len(self.__clientmanager.clients(server="debug")) >= self.__MAX_CLIENT:
                        logger.warning("Debug Client ip: %s, port: %s attempts to login. "
                                       "Shutdown already" % (c_addr[0], str(c_addr[1])))
                        print(self.__clientmanager.clients(server="debug"))
                        # c_sock.shutdown(2)
                        c_sock.close()
                        continue

                    # c_sock.settimeout(self.__DEFAULT_TIMEOUT)
                    c_sock.setblocking(False)
                    c_sock.settimeout(0.0)
                    self.__clientmanager.login(c_sock, c_addr, server="debug")
                    self.__clientmanager.debug_bufsize = self.__BUFSIZE
                    logger.info("Debug Client login with ip: %s, port: %s" % (c_addr[0], str(c_addr[1])))
                    print(self.__clientmanager.clients(server="debug"))
                    t = threading.Thread(target=self.__recv, args=(c_addr,))
                    t.setDaemon(True)
                    t.start()
            except Exception as err:
                logger.warning("Debug Server catch an unknown error: %s." % repr(err))
        self.__converter.shutdown()
        logger.info("Debug Server is disabled.")
        return True

    def __recv(self, addr):
        # 消息接受
        start = time.monotonic()
        while self.__clientmanager.debug_isLogin(addr):
            try:
                msg = self.__clientmanager.recv(addr, server="debug")
                msg = msg.decode('utf-8')
                if msg == '':
                    logger.info("ip: %s, port: %s, Debug Server Receive empty msg" % (addr[0], str(addr[1])))
                    self.__clientmanager.shutdown(addr, server="debug")
                else:
                    start = time.monotonic()
                    self.__converter.add_message(addr, msg)
            except BlockingIOError as err:
                if time.monotonic() - start > self.__DEFAULT_TIMEOUT:
                    # 忽略 or 踢出客户端
                    # pass
                    self.__clientmanager.shutdown(addr, server="debug")
                    logger.warning("ip: %s, port: %s, Debug Server timed out." % (addr[0], str(addr[1])))
                else:
                    time.sleep(0.05)
            except Exception as err:
                # 非超时异常
                if str(err) != 'timed out':
                    self.__clientmanager.shutdown(addr, server="debug")
                    logger.warning("ip: %s, port: %s, Debug Server Catch an error: %s."
                                   % (addr[0], str(addr[1]), repr(err)))
                # 超时异常
                else:
                    # 忽略 or 踢出客户端
                    # pass
                    self.__clientmanager.shutdown(addr, server="debug")
                    logger.warning("ip: %s, port: %s, Debug Server Catch an error: %s."
                                   % (addr[0], str(addr[1]), repr(err)))
        print(self.__clientmanager.clients(server="debug"))
        logger.info("Debug Client ip: %s, port: %s is logout." % (addr[0], str(addr[1])))

    def __finalize_socket(self):
        """
            结束Socket服务器

            :return:
        """
        if self.__clientmanager.debug_isLogin():
            self.__clientmanager.shutdown(server="debug")
        if self.__sock is not None:
            try:
                # self.__sock.shutdown(2)
                self.__sock.close()
                self.__sock = None
            except Exception as err:
                logger.warning("Debug Server Close socket, error report: %s" % repr(err))

    def enable(self):
        """
            使能Biosen Debug服务

            :return:
        """
        self.__isTriggered = False

    def disable(self):
        """
            失能Biosen Debug服务

            :return:
        """
        logger.info("Debug Server Disable socket")
        self.__isTriggered = True
        self.__finalize_socket()
        logger.info("Debug Server Disable socket successfully")

    def stop(self):
        """
            停止Biosen Debug服务

            :return:
        """
        if not self.__isTriggered:
            self.disable()

        self.__isAlive = False
        self.join()
