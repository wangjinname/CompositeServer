# -*- coding: utf-8 -*-
# Location
from OmniLibs.driver.motors.defines import RD_POSITION, RD_CURRENT, RD_VELOCITY, \
    RI_FAULT_STATUS, RI_BUFFER_STATUS, RI_EVENT_STATUS, RI_IO_SIGNAL


# /********************************************************************************************************************/
# /************************************************      Callback      ************************************************/
# /********************************************************************************************************************/
class CallbackSingleton(type):
    _instances = {}

    def __call__(cls, *args, **kwargs):
        if cls not in cls._instances:
            cls._instances[cls] = super(CallbackSingleton, cls).__call__(*args, **kwargs)
        return cls._instances[cls]


class Callback(object, metaclass=CallbackSingleton):
    def __init__(self):
        # Cache
        self.__position = dict()
        self.__velocity = dict()
        self.__current = dict()
        self.__pvtbuffer = dict()
        # Is register or not
        self.register = False

    def put(self, axis_id, type, value):
        """
            Put data into cache

            :param axis_id: Joint id
            :param type: Data type
            :param value: Value of data type

            :return:
        """
        if type == RD_POSITION:
            self.__position[axis_id] = value
        elif type == RD_VELOCITY:
            self.__velocity[axis_id] = value
        elif type == RD_CURRENT:
            self.__current[axis_id] = value
        elif type == RI_BUFFER_STATUS:
            self.__pvtbuffer[axis_id] = value

    def get(self, axis_id, type):
        """
            Get data from cache

            :param axis_id: Joint id
            :param type: Data type

            :return: Value of data type
        """
        if type == RD_POSITION:
            return self.__position[axis_id]
        elif type == RD_VELOCITY:
            return self.__velocity[axis_id]
        elif type == RD_CURRENT:
            return self.__current[axis_id]
        elif type == RI_BUFFER_STATUS:
            return self.__pvtbuffer[axis_id]
        else:
            raise Exception('Can not find value matching type.')
