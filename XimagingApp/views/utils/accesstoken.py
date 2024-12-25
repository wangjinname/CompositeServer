# -*- coding: utf-8 -*-
import random
import base64
import string

from Utils.error import *


class TokenSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(TokenSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class AccessToken(metaclass=TokenSingleton):
    def __init__(self):
        # private attribute
        self.__access_token = ""
        self.__universal_token = "bmVvY29ib3QjTmVvU2VydmVyI1VU"

        self.__controller = None
        self.__viewers = []

    @property
    def Viewers(self):
        return self.__viewers

    @property
    def Controller(self):
        return self.__controller

    def generate(self, robot="XXXX", mode="XXXX", serial="XXXX", forced=0, viewer=False):
        if not isinstance(robot, str):
            raise ExecuteError(XIMAGING_ERROR_TOKEN, "'robot' must be type of string")
        if not isinstance(mode, str):
            raise ExecuteError(XIMAGING_ERROR_TOKEN, "'mode' must be type of string")
        if not isinstance(serial, str):
            raise ExecuteError(XIMAGING_ERROR_TOKEN, "'serial' must be type of string")
        if not isinstance(forced, int):
            raise ExecuteError(XIMAGING_ERROR_TOKEN, "'forced' must be type of integer")

        random_payload = random.sample(string.ascii_letters + string.digits, 8)
        payload = "%s#%s#%s#%s" % (str(robot), str(mode), str(serial), random_payload)
        token = base64.b64encode(payload.encode("utf-8")).decode("utf-8")
        if not forced:
            # 取消默认获取控制权
            # if self.__controller is None or viewer:
            #     self.__controller = token
            # else:
            #     self.__viewers.append(token)
            self.__viewers.append(token)
        else:
            self.__controller = token
            self.__viewers = []
        return token

    def consume(self, token):
        if self.__controller == token:
            self.__controller = None
        if token in self.__viewers:
            self.__viewers.remove(token)

    def seize(self, token, forced=0):
        if not isinstance(forced, int):
            raise ExecuteError(XIMAGING_ERROR_TOKEN, "'forced' must be type of integer")

        if forced:
            if token in self.__viewers:
                self.__viewers.remove(token)
                self.__controller = token
                return True
            else:
                return False
        if self.__controller is None and token in self.__viewers:
            self.__viewers.remove(token)
            self.__controller = token
            return True
        else:
            return False

    def loose(self, token):
        if self.__controller == token and token not in self.__viewers:
            self.__viewers.append(token)
            self.__controller = None
            return True
        else:
            return False

    def isController(self, token):
        if token == self.__controller or token == self.__universal_token:
            return True
        return False

    def isViewer(self, token):
        if token in self.__viewers and token != self.__controller and token != self.__universal_token:
            return True
        return False

    def isAccessible(self, token):
        if token in self.__viewers or token == self.__controller or token == self.__universal_token:
            return True
        return False

