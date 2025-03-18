# -*- coding: utf-8 -*-
import time
import socket

from ..utils.configureloader import ConfigureLoader
from XimagingApp.views.utils.network import Network

from Utils.defines import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('BiosenServer.clientmanager')


# Get equipment info from config file
configureloader = ConfigureLoader()
# Get IP and Port
EQUIP_PORT = int(configureloader.get_config("NETWORK", "port"))
try:
    EQUIP_IP = configureloader.get_config("NETWORK", "ip")
    if EQUIP_IP == "0.0.0.0":
        EQUIP_IP = ""
        netcards = Network.netcards()
        if netcards is not None:
            for key in netcards.keys():
                info = netcards[key]['info']
                dhcp = info['dhcp4']
                if not dhcp:
                    addresses = info['addresses'][0]
                    ip, mask = addresses.split('/')
                    if ip not in EQUIP_IP:
                        if EQUIP_IP == "":
                            EQUIP_IP += "%s" % ip
                        else:
                            EQUIP_IP += ";%s" % ip
                else:
                    ip = '127.0.0.1'
                    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                    try:
                        s.connect(('8.8.8.8', 80))
                        ip = s.getsockname()[0]
                    finally:
                        s.close()
                    if ip not in EQUIP_IP:
                        if EQUIP_IP == "":
                            EQUIP_IP += "%s" % ip
                        else:
                            EQUIP_IP += ";%s" % ip
except Exception as err:
    logger.warning("Get Network setting failed: %s" % repr(err))
    EQUIP_IP = ""

# Get base config
EQUIPMENT_ID = configureloader.get_config("DEVICE", "equipment_id")
HTTP_URI = configureloader.get_config("DEVICE", "http_uri")
POST_TIMEOUT = float(configureloader.get_config("DEVICE", "post_timeout"))

# Get equipment_name
EQUIP_NAME = ""
if configureloader.check_config("DEVICE", "equipment_name"):
    EQUIP_NAME = configureloader.get_config("DEVICE", "equipment_name")
# Get equipment_manufacturer
EQUIP_MANUFACTURER = ""
if configureloader.check_config("DEVICE", "equipment_manufacturer"):
    EQUIP_MANUFACTURER = configureloader.get_config("DEVICE", "equipment_manufacturer")
# Get equipment_model
EQUIP_MODEL = ""
if configureloader.check_config("DEVICE", "equipment_model"):
    EQUIP_MODEL = configureloader.get_config("DEVICE", "equipment_model")
# Get equipment_type
EQUIP_TYPE = ""
if configureloader.check_config("DEVICE", "equipment_type"):
    EQUIP_TYPE = configureloader.get_config("DEVICE", "equipment_type")

# Get error_uri
ERROR_URI = ""
if configureloader.check_config("DEVICE", "error_uri"):
    ERROR_URI = configureloader.get_config("DEVICE", "error_uri")


class ClientManagerSingleton(type):
    """
    Biosen驱动配置加载器单例类
    """
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(ClientManagerSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class ClientManager(object, metaclass=ClientManagerSingleton):
    def __init__(self):
        """
            客户端管理器
        """
        global configureloader
        # Biosen驱动服务句柄
        self.__socket = dict()
        self.__addr = dict()
        # Biosen驱动服务读取配置
        self.__bufsize = int(configureloader.get_config("NETWORK", "buffer"))
        self.__isLogin = False

        # Biosen驱动调试服务句柄
        self.__debug = dict()
        self.__debug_addr = dict()
        # Biosen驱动调试服务读取配置
        self.__debug_bufsize = int(configureloader.get_config("DEBUG", "buffer"))
        self.__debug_isLogin = False

    @property
    def bufsize(self):
        return self.__bufsize

    @bufsize.setter
    def bufsize(self, value):
        if isinstance(value, int):
            self.__bufsize = value

    @property
    def debug_bufsize(self):
        return self.__debug_bufsize

    @debug_bufsize.setter
    def debug_bufsize(self, value):
        if isinstance(value, int):
            self.__debug_bufsize = value

    def clients(self, server="socket"):
        if server == "socket":
            socket_client = list()
            if self.__socket is not None:
                for index in self.__socket.keys():
                    socket_client.append({'ip': self.__addr[index][0], 'port': self.__addr[index][1]})
            return socket_client
        else:
            debug_client = list()
            if self.__debug is not None:
                for index in self.__socket.keys():
                    debug_client.append({'ip': self.__debug_addr[index][0], 'port': self.__debug_addr[index][1]})
            return debug_client

    def is_login(self, addr=None):
        if addr is None:
            return self.__isLogin
        else:
            index = "%s:%s" % (str(addr[0]), str(addr[1]))
            return index in self.__socket.keys()

    def debug_is_login(self, addr=None):
        if addr is None:
            return self.__debug_isLogin
        else:
            index = "%s:%s" % (str(addr[0]), str(addr[1]))
            return index in self.__debug.keys()

    def login(self, handle, addr, server="socket"):
        """
            客户端登录

            :param handle: 客户端Socket句柄
            :param addr: 客户端地址
            :param server: 注册的服务类别
            :return:
        """
        if server == "socket":
            index = "%s:%s" % (str(addr[0]), str(addr[1]))
            self.__socket[index] = handle
            self.__addr[index] = addr
            self.__isLogin = True
        else:
            index = "%s:%s" % (str(addr[0]), str(addr[1]))
            self.__debug[index] = handle
            self.__debug_addr[index] = addr
            self.__debug_isLogin = True

    def logout(self, addr=None, server="socket"):
        """
            客户端登出

            :param addr: 客户端地址
            :param server: 注册的服务类别
            :return:
        """
        if server == "socket":
            if addr is not None:
                index = "%s:%s" % (str(addr[0]), str(addr[1]))
                if index in self.__socket.keys():
                    self.__socket.pop(index)
                    self.__addr.pop(index)
                if not self.__socket:
                    self.__isLogin = False
            else:
                self.__socket = dict()
                self.__addr = dict()
                self.__isLogin = False
        else:
            if addr is not None:
                index = "%s:%s" % (str(addr[0]), str(addr[1]))
                if index in self.__debug.keys():
                    self.__debug.pop(index)
                    self.__debug_addr.pop(index)
                if not self.__debug:
                    self.__debug_isLogin = False
            else:
                self.__debug = dict()
                self.__debug_addr = dict()
                self.__debug_isLogin = False

    def shutdown(self, addr=None, server="socket"):
        """
            关闭客户端连接

            :param addr: 客户端地址
            :param server: 注册的服务类别
            :return:
        """
        if server == "socket":
            if addr is None:
                for index in self.__socket.keys():
                    try:
                        self.__socket[index].shutdown(2)
                        self.__socket[index].close()
                        logger.info("Client: %s shutdown" % index)
                    except Exception as e:
                        logger.warning("Client shutdown error: %s" % repr(e))
                self.logout(server)
            else:
                index = "%s:%s" % (str(addr[0]), str(addr[1]))
                try:
                    if index in self.__socket.keys():
                        handle = self.__socket[index]
                        handle.shutdown(2)
                        handle.close()
                except Exception as e:
                    logger.warning("%s Client shutdown error: %s" % (index, repr(e)))
                self.logout(addr, server)
        else:
            if addr is None:
                for index in self.__debug.keys():
                    try:
                        self.__debug[index].shutdown(2)
                        self.__debug[index].close()
                        logger.info("Client: %s shutdown" % index)
                    except Exception as e:
                        logger.warning("Client shutdown error: %s" % repr(e))
                self.logout(server)
            else:
                index = "%s:%s" % (str(addr[0]), str(addr[1]))
                try:
                    if index in self.__debug.keys():
                        handle = self.__debug[index]
                        handle.shutdown(2)
                        handle.close()
                except Exception as e:
                    logger.warning("%s Client shutdown error: %s" % (index, repr(e)))
                self.logout(addr, server)

    def send(self, addr, data, server="socket"):
        """
            发送消息

            :param addr: 客户端地址
            :param data: 消息字符串
            :param server: 注册的服务类别
            :return:
        """
        index = "%s:%s" % (str(addr[0]), str(addr[1]))
        if isinstance(data, str):
            data = (data + TERMINATOR).encode('utf-8')
        while True:
            try:
                if server == "socket":
                    if index in self.__socket.keys():
                        handle = self.__socket[index]
                        handle.send(data)
                        break
                    else:
                        is_sent = False
                        for index in self.__socket.keys():
                            if str(addr[0]) in index:
                                handle = self.__socket[index]
                                handle.send(data)
                                is_sent = True
                        if not is_sent:
                            raise Exception("Not login.")
                        else:
                            break
                else:
                    if index in self.__debug.keys():
                        handle = self.__debug[index]
                        handle.send(data)
                        break
                    else:
                        is_sent = False
                        for index in self.__debug.keys():
                            if str(addr[0]) in index:
                                handle = self.__debug[index]
                                handle.send(data)
                                is_sent = True
                        if not is_sent:
                            raise Exception("Not login.")
                        else:
                            break
            except Exception as e:
                if "Not login" in str(e):
                    time.sleep(1)
                    continue

    def recv(self, addr, server="socket"):
        """
            接收消息

            :param addr: 客户端地址
            :param server: 注册的服务类别
            :return: 接收到的消息字符串
        """
        index = "%s:%s" % (str(addr[0]), str(addr[1]))
        if server == "socket":
            data = ''
            if index in self.__socket.keys():
                handle = self.__socket[index]
                data = handle.recv(self.__bufsize)
            return data
        else:
            data = ''
            if index in self.__debug.keys():
                handle = self.__debug[index]
                data = handle.recv(self.__debug_bufsize)
            return data
