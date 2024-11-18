import threading
import time
import modbus_tk.modbus_tcp as mt
import modbus_tk.defines as md

from RobotModule.peripherals.defines import PeripheralError
from Utils.error import *

### PLC 实际没有实现报错功能 暂时无法监听 ###
# class Listener(threading.Thread):
#     def __init__(self, count, tcp_master, error_adr, event_call_back):
#         super(Listener, self).__init__()
#         self.setDaemon(True)
#         self.__count = int(count)
#         self.__tcp_master = tcp_master
#         self.__error_adr = error_adr
#         self.__error_data = None
#         self.__is_active = False
#         self.__event_call_back = event_call_back
#
#     @property
#     def is_active(self):
#         """
#             监听器激活状态
#
#             :return: 激活状态
#         """
#         return self.__is_active
#
#     def run(self):
#         """
#             监听主循环
#
#             :return:
#         """
#         self.__is_active = True
#         while self.__is_active:
#             try:
#                 error_data = self.__tcp_master.execute(1, md.READ_HOLDING_REGISTERS, self.__error_adr, 2)
#                 print("sucker stack error_data : {0}".format(error_data))
#                 if error_data != 0:
#                     print("SuckerStack error data : {0}".format(error_data))
#                     error_index = self.get_error_index(error_data)
#                     print("SuckerStack index {0} PLC error".format(error_index))
#                     callback_event = {
#                         'type': XIMAGING_ERROR_SUCKERSTACK_EVENT,
#                         'content': "SuckerStack index {0} PLC error".format(error_index)
#                     }
#                     self.__event_call_back(callback_event)
#                 time.sleep(1)
#             except Exception:
#                 time.sleep(1)
#
#     def get_error_index(self, error):
#         error_index = -1
#         check_data_st = 1
#         for i in range(self.__count):
#             check_data = check_data_st << i
#             if error & check_data == check_data:
#                 return i+1
#         return error_index


DEFAULT_SUCKER_COUNT = 1
DEFAULT_OPT_START = 2601
DEFAULT_OPT_END = 2701
# DEFAULT_ERROR_ADR = 43788
# DEFAULT_ERROR_RESET = 43794
STATE_TRUE = 1
STATE_FALSE = 0


class SuckerStack(object):
    def __init__(self, address, count=DEFAULT_SUCKER_COUNT):
        self.__count = DEFAULT_SUCKER_COUNT
        if count is not None:
            self.__count = count
        self.__opt_start = DEFAULT_OPT_START
        self.__opt_end = DEFAULT_OPT_END
        # self.__error_adr = DEFAULT_ERROR_ADR
        # self.__reset_error = DEFAULT_ERROR_RESET
        self.__is_initialized = False
        self.__ip = address["ip"]
        self.__port = address["port"]
        self.__master = mt.TcpMaster(self.__ip, int(self.__port))
        # self.__listener = Listener(self.__count, self.__master, self.__error_adr, self.peripheral_event_callback)
        # 回调方法
        self.callback_model = None
        self.callback = None
        self.last_error = None

    @property
    def is_initialize(self):
        return self.__is_initialized

    def initialize(self, opt_start=DEFAULT_OPT_START,
                   opt_end=DEFAULT_OPT_END,
                   # error_adr=DEFAULT_ERROR_ADR, reset_error=DEFAULT_ERROR_RESET
                   ):
        if opt_start is not None:
            self.__opt_start = opt_start
        if opt_end is not None:
            self.__opt_end = opt_end
        # if error_adr is not None:
        #     self.__error_adr = error_adr
        # if error_adr is not None:
        #     self.__error_adr = error_adr
        # if reset_error is not None:
        #     self.__reset_error = reset_error

        try:
            self.__master.set_timeout(5.0)
            # self.__listener.start()
            self.__is_initialized = True
        except Exception as err:
            error_message = "Failed to initialize SuckerStack with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_SUCKERSTACK_INITIALIZE, error_message)

    def suck(self, index):
        """
            指定吸盘吸气

            :return:
        """
        opt_start_address = self.__opt_start + (index * 2)
        opt_end_address = self.__opt_end + (index * 2)
        print("suck opt address:{0}".format(opt_start_address))
        print("suck finish address:{0}".format(opt_end_address))
        self.__master.execute(1, md.WRITE_SINGLE_COIL, opt_start_address, output_value=1)
        time.sleep(0.2)
        st_time = time.time()
        while True:
            if (time.time() - st_time) > 10:
                raise ExecuteError(XIMAGING_ERROR_SUCKERSTACK_OPT_SUCK, "SuckerStack action-suck execution timeout.")
            opt_sts = self.__master.execute(1, md.READ_COILS, opt_end_address, 1)
            if opt_sts[0] == STATE_TRUE:
                return

    def blow(self, index):
        """
            指定吸盘吹气

            :return:
        """
        opt_start_address = self.__opt_start + 1 + (index * 2)
        opt_end_address = self.__opt_end + 1 + (index * 2)
        print("blow opt address:{0}".format(opt_start_address))
        print("blow finish address:{0}".format(opt_end_address))
        self.__master.execute(1, md.WRITE_SINGLE_COIL, opt_start_address, output_value=1)
        time.sleep(0.2)
        st_time = time.time()
        while True:
            if (time.time() - st_time) > 10:
                raise ExecuteError(XIMAGING_ERROR_SUCKERSTACK_OPT_BLOW, "SuckerStack action-blow execution timeout.")
            opt_sts = self.__master.execute(1, md.READ_COILS, opt_end_address, 1)
            if opt_sts[0] == STATE_TRUE:
                return

    def peripheral_register_callback(self, model, callback):
        """
            注册事件回调

            :param model: 外围设备名称
            :param callback: 回调方法句柄

            :return:
        """
        self.callback_model = model
        self.callback = callback

    def peripheral_event_callback(self, event):
        callback_event = {
            'type': event["type"],
            'model': "",
            'content': event["content"]
        }
        self.last_error = PeripheralError(callback_event['type'], callback_event['content'])
        # 外部回调
        if callable(self.callback):
            self.callback(callback_event)

    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

    def reset(self):
        self.last_error = None

