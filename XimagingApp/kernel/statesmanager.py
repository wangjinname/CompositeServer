# -*- coding: utf-8 -*-
from .utils.defines import *


class StatesManagerSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(StatesManagerSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class StatesManager(metaclass=StatesManagerSingleton):
    def __init__(self):
        self.__robot_states = EQUIP_STATUS_FROZEN

    def set_robot_states(self, states):
        if states == EQUIP_STATUS_BUSY:
            if self.__robot_states == EQUIP_STATUS_READY:
                self.__robot_states = EQUIP_STATUS_BUSY
            else:
                raise BaseError(XIMAGING_ERROR_EXECUTE, self.get_states_txt(), TS_RETRY_OR_ABORT, status=self.__robot_states)
        elif states == EQUIP_STATUS_READY:
            self.__robot_states = EQUIP_STATUS_READY
        elif states == EQUIP_STATUS_TEACHING_READY:
            if self.__robot_states == EQUIP_STATUS_BUSY:
                raise BaseError(XIMAGING_ERROR_EXECUTE, self.get_states_txt(), TS_RETRY_OR_ABORT, status=self.__robot_states)
            else:
                self.__robot_states = EQUIP_STATUS_TEACHING_READY
        elif states == EQUIP_STATUS_TEACHING_BUSY:
            if self.__robot_states == EQUIP_STATUS_TEACHING_READY or EQUIP_STATUS_READY:
                self.__robot_states = EQUIP_STATUS_TEACHING_BUSY
            else:
                raise BaseError(XIMAGING_ERROR_EXECUTE, self.get_states_txt(), TS_RETRY_OR_ABORT, status=self.__robot_states)
        else:
            raise BaseError(XIMAGING_ERROR_EXECUTE, "invalid states.", TS_ABORT, status=self.__robot_states)

    def force_set_robot_states(self, states):
        self.__robot_states = states

    def get_states_txt(self):
        if self.__robot_states == EQUIP_STATUS_FROZEN:
            return "robot states: frozen "
        elif self.__robot_states == EQUIP_STATUS_READY:
            return "robot states: ready "
        elif self.__robot_states == EQUIP_STATUS_BUSY:
            return "robot states: busy "
        elif self.__robot_states == EQUIP_STATUS_TEACHING_READY:
            return "robot states: teaching ready "
        elif self.__robot_states == EQUIP_STATUS_TEACHING_BUSY:
            return "robot states: teaching busy "
        elif self.__robot_states == EQUIP_STATUS_ERROR:
            return "robot states: error "

    def read_robot_states(self):
        return self.__robot_states
