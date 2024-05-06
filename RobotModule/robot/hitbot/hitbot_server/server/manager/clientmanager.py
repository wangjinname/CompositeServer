# -*- coding: utf-8 -*-
from ..utils.configureloader import ConfigureLoader
from ..utils.logger import LoggerManager

logger = LoggerManager().getLogger('hitbot_client')

BASE_START = "{"
BASE_STOP = "}"
TERMINATOR = "#!HxSEP!#"


class ClientManager(object):
    def __init__(self):
        self.__config = ConfigureLoader()

        self.__socket = None
        self.__addr = None

        self.__bufsize = int(self.__config.get_config("NETWORK", "buffer"))
        self.__isLogin = False

    def login(self, socket, addr):
        self.__socket = socket
        self.__addr = addr
        self.__isLogin = True

    def logout(self):
        self.__socket = None
        self.__addr = None
        self.__isLogin = False

    def shutdown(self):
        try:
            if self.__isLogin:
                self.__socket.shutdown(2)
                self.__socket.close()
        except Exception as e:
            logger.warning("Logout client, error report: %s" % str(e))

        self.logout()

    def send(self, data):
        if self.__isLogin:
            if isinstance(data, str):
                data = (data + TERMINATOR).encode()
            self.__socket.send(data)
        else:
            pass

    def recv(self):
        data = ''
        if self.__isLogin:
            data = self.__socket.recv(self.__bufsize)
        return data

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


clientmanager = ClientManager()
