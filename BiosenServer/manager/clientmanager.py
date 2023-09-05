import time
from ..utils.configureloader import ConfigureLoader
from Utils.defines import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('BiosenServer.clientmanager')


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
        configureloader = ConfigureLoader()
        # Biosen驱动服务句柄
        self.__socket = None
        self.__addr = None
        # Biosen驱动服务读取配置
        self.__bufsize = int(configureloader.get_config("NETWORK", "buffer"))
        self.__isLogin = False
        # Biosen驱动调试服务句柄
        self.__debug = None
        self.__debug_addr = None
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
    def isLogin(self):
        return self.__isLogin

    @property
    def debug_bufsize(self):
        return self.__debug_bufsize

    @debug_bufsize.setter
    def debug_bufsize(self, value):
        if isinstance(value, int):
            self.__debug_bufsize = value

    @property
    def debug_isLogin(self):
        return self.__debug_isLogin

    # 2023.07.10 sjhuang add
    def clients(self, server="socket"):
        if server == "socket":
            socket_client = dict()
            if self.__socket is not None:
                socket_client = {'ip': self.__addr[0], 'port': self.__addr[1]}
            return socket_client
        else:
            debug_client = dict()
            if self.__debug is not None:
                debug_client = {'ip': self.__debug_addr[0], 'port': self.__debug_addr[1]}
            return debug_client

    def login(self, socket, addr, server="socket"):
        """
            客户端登录

            :param socket: 客户端Socket句柄
            :param addr: 客户端地址
            :param server: 注册的服务类别
            :return:
        """
        if server == "socket":
            self.__socket = socket
            self.__addr = addr
            self.__isLogin = True
        else:
            self.__debug = socket
            self.__debug_addr = addr
            self.__debug_isLogin = True

    def logout(self, server="socket"):
        """
            客户端登出

            :param server: 注册的服务类别
            :return:
        """
        if server == "socket":
            self.__socket = None
            self.__addr = None
            self.__isLogin = False
        else:
            self.__debug = None
            self.__debug_addr = None
            self.__debug_isLogin = False

    def shutdown(self, server="socket"):
        """
            关闭客户端连接

            :param server: 注册的服务类别
            :return:
        """
        if server == "socket":
            try:
                if self.__isLogin:
                    self.__socket.shutdown(2)
                    self.__socket.close()
            except Exception as e:
                logger.warning("Logout client, error report: %s" % str(e))
            self.logout(server)

        else:
            try:
                if self.__debug_isLogin:
                    self.__debug.shutdown(2)
                    self.__debug.close()
            except Exception as e:
                logger.warning("Logout client, error report: %s" % str(e))
            self.logout(server)

    def send(self, data, server="socket"):
        """
            发送消息

            :param data: 消息字符串
            :param server: 注册的服务类别
            :return:
        """
        while True:
            try:
                if server == "socket":
                    if self.__isLogin:
                        if isinstance(data, str):
                            data = (data + TERMINATOR).encode('utf-8')
                        self.__socket.send(data)
                        break
                    else:
                        raise Exception("Not login.")
                else:
                    if self.__debug_isLogin:
                        if isinstance(data, str):
                            data = (data + TERMINATOR).encode('utf-8')
                        self.__debug.send(data)
                        break
                    else:
                        raise Exception("Not login.")
            except Exception as e:
                if "Not login" in str(e):
                    time.sleep(0.1)
                    continue

    def recv(self, server="socket"):
        """
            接收消息

            :param server: 注册的服务类别
            :return: 接收到的消息字符串
        """
        if server == "socket":
            data = ''
            if self.__isLogin:
                data = self.__socket.recv(self.__bufsize)
            return data
        else:
            data = ''
            if self.__debug_isLogin:
                data = self.__debug.recv(self.__debug_bufsize)
            return data
