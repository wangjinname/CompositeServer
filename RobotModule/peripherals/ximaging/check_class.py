# Utils
from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('Check')


# /********************************************************************************************************************/
# /**********************************************      Check module      **********************************************/
# /********************************************************************************************************************/
def _check_event(func):
    """
        事件检查修饰器
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], Check):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            raise AssertError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        _self.check_event()
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class Check(object):
    def __init__(self):
        self.__init = False
        self.__model = None
        self.__address = None
        self.__map = None
        self.__robot = None
        # 错误记录
        self.last_error = None
        # 回调方法
        self.callback_model = None
        self.callback = None

    def is_initialize(self):
        return self.__init

    def initialize(self, model, address):
        if not self.__init:
            self.__model = model
            self.__address = address
            if self.__model == "RobotIO":
                self.__init = True
            else:
                raise Exception("Unrecognized Check model.")

    def load_map_robot(self, check_map, robot):
        self.__map = check_map
        self.__robot = robot

    @_check_event
    def do_check(self, key_name, value):
        if self.__model == "RobotIO":
            if self.__robot is not None:
                io_name = self.__get_map_value(key_name)
                get_value = self.__robot.read_io_status(io_name)
        else:
            raise Exception("Unrecognized Check model.")
        if get_value == int(value):
            return True
        else:
            raise Exception("Check IO value failed.")

    def __get_map_value(self, key_name):
        value = self.__map[key_name]
        return value

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240820
    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

    # Add by sjhuang 20240718
    def peripheral_reset(self):
        """
            外围设备事件重置

            :return:
        """
        pass

    def enable_peripheral_event(self):
        """
            使能事件回调

            :return:
        """
        pass

    def peripheral_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

            :return:
        """
        pass

    def peripheral_register_callback(self, model, callback):
        """
            注册事件回调

            :param model: 外围设备名称
            :param callback: 回调方法句柄

            :return:
        """
        self.callback_model = model
        self.callback = callback
    # Add by sjhuang 20240718 end
