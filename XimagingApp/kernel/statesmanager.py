# -*- coding: utf-8 -*-
import datetime

from .utils.defines import *


class StatusManagerSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(StatusManagerSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class StatusManager(metaclass=StatusManagerSingleton):
    def __init__(self):
        self.__robot_status = EQUIP_STATUS_READY
        self.__status_start_time = datetime.datetime.now()

    def set_robot_status(self, status):
        if status == EQUIP_STATUS_BUSY:
            if self.__robot_status == EQUIP_STATUS_READY:
                self.__robot_status = EQUIP_STATUS_BUSY
                self.__status_start_time = datetime.datetime.now()
            else:
                if self.__robot_status == EQUIP_STATUS_BUSY:
                    raise BaseError(XIMAGING_ERROR_STATUS, TS_RETRY_OR_ABORT,
                                    "The robot is busy, please try again later.", status=self.__robot_status)
                elif self.__robot_status == EQUIP_STATUS_TEACHING_READY \
                        or self.__robot_status == EQUIP_STATUS_TEACHING_BUSY:
                    raise BaseError(XIMAGING_ERROR_EXECUTE, TS_RETRY_OR_ABORT,
                                    "Please exit teaching status then try again.", status=self.__robot_status)
                else:
                    raise BaseError(XIMAGING_ERROR_EXECUTE, TS_RETRY_OR_ABORT,
                                    self.get_status_txt(), status=self.__robot_status)
        elif status == EQUIP_STATUS_READY:
            if self.__robot_status != EQUIP_STATUS_READY:
                self.__robot_status = EQUIP_STATUS_READY
                self.__status_start_time = datetime.datetime.now()
        elif status == EQUIP_STATUS_TEACHING_READY:
            if self.__robot_status == EQUIP_STATUS_BUSY:
                raise BaseError(XIMAGING_ERROR_STATUS, TS_RETRY_OR_ABORT,
                                "The robot is busy, please try again later.", status=self.__robot_status)
            else:
                if self.__robot_status != EQUIP_STATUS_TEACHING_READY:
                    self.__robot_status = EQUIP_STATUS_TEACHING_READY
                    self.__status_start_time = datetime.datetime.now()
        elif status == EQUIP_STATUS_TEACHING_BUSY:
            if self.__robot_status == EQUIP_STATUS_TEACHING_READY or EQUIP_STATUS_READY:
                self.__robot_status = EQUIP_STATUS_TEACHING_BUSY
                self.__status_start_time = datetime.datetime.now()
            else:
                raise BaseError(XIMAGING_ERROR_EXECUTE, TS_RETRY_OR_ABORT,
                                self.get_status_txt(), status=self.__robot_status)
        else:
            raise BaseError(XIMAGING_ERROR_EXECUTE, TS_ABORT, "invalid status.", status=self.__robot_status)

    def force_set_robot_status(self, status):
        self.__robot_status = status

    def get_status_start_time(self):
        return self.__status_start_time

    def get_status_txt(self):
        if self.__robot_status == EQUIP_STATUS_FROZEN:
            return "frozen"
        elif self.__robot_status == EQUIP_STATUS_READY:
            return "ready"
        elif self.__robot_status == EQUIP_STATUS_BUSY:
            return "busy"
        elif self.__robot_status == EQUIP_STATUS_TEACHING_READY:
            return "teaching_ready"
        elif self.__robot_status == EQUIP_STATUS_TEACHING_BUSY:
            return "teaching_busy"
        elif self.__robot_status == EQUIP_STATUS_ERROR:
            return "error"

    def read_robot_status(self):
        return self.__robot_status
