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
        # 自动充电flag 业务需要而设置的临时关闭自动回充的flag （true 充电中 不可接受其他指令，false 可以接受其他指令）
        self.__auto_charge_flg = False

    def set_charge_flag(self, flag):
        self.__auto_charge_flg = flag
        self.__status_start_time = datetime.datetime.now()
        print("set_charge_flag : {0}".format(self.__auto_charge_flg))

    def get_charge_flag(self):
        return self.__auto_charge_flg

    def set_robot_status(self, status):
        print("set_robot_status : {0}".format(status))
        try:
            if status == EQUIP_STATUS_BUSY:
                if self.__robot_status == EQUIP_STATUS_READY:
                    self.__robot_status = EQUIP_STATUS_BUSY
                    self.__status_start_time = datetime.datetime.now()
                else:
                    if self.__robot_status == EQUIP_STATUS_BUSY:
                        if self.__auto_charge_flg:
                            raise BaseError("set status error", XIMAGING_ERROR_STATUS,
                                            "The robot is charging.", status=self.__robot_status)
                        else:
                            raise BaseError("set status error", XIMAGING_ERROR_STATUS,
                                            "The robot is busy, please try again later.", status=self.__robot_status)
                    elif self.__robot_status == EQUIP_STATUS_TEACHING_READY \
                            or self.__robot_status == EQUIP_STATUS_TEACHING_BUSY:
                        raise BaseError("set status error", XIMAGING_ERROR_TEACHING_STATUS,
                                        "Please exit teaching status then try again.", status=self.__robot_status)
                    elif self.__robot_status == EQUIP_STATUS_ERROR:
                        raise BaseError("ROBOT ERROR", XIMAGING_ERROR_STATUS,
                                        "robot status error. Please handle the error and reset robot.", status=self.__robot_status)
                    else:
                        raise BaseError("set status error", XIMAGING_ERROR_EXECUTE,
                                        self.get_status_txt(), status=self.__robot_status)
            elif status == EQUIP_STATUS_READY:
                if self.__robot_status != EQUIP_STATUS_READY and self.__robot_status != EQUIP_STATUS_ERROR:
                    self.__robot_status = EQUIP_STATUS_READY
                    self.__status_start_time = datetime.datetime.now()
            elif status == EQUIP_STATUS_TEACHING_READY:
                if self.__robot_status == EQUIP_STATUS_BUSY:
                    if self.__auto_charge_flg:
                        raise BaseError("set status error", XIMAGING_ERROR_STATUS,
                                        "The robot is charging.", status=self.__robot_status)
                    else:
                        raise BaseError("set status error", XIMAGING_ERROR_STATUS,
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
            elif status == EQUIP_STATUS_ERROR:
                self.__robot_status = EQUIP_STATUS_ERROR
                self.__status_start_time = datetime.datetime.now()
            else:
                raise BaseError(XIMAGING_ERROR_EXECUTE, TS_ABORT, "invalid status.", status=self.__robot_status)
        except BaseError as err:
            raise err
        finally:
            print("now status is {0}".format(self.__robot_status))

    def force_set_robot_status(self, status):
        self.__robot_status = status

    def get_status_start_time(self):
        return self.__status_start_time

    def set_status_start_time_now(self, time):
        self.__status_start_time = datetime.datetime.now()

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
