# -*- coding: utf-8 -*-
# Thirdparty
import time

from pymodbus.client.sync import ModbusSerialClient as ModbusClient

# Utils
from OmniLibs.utils.error import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /***********************************************      Safety IO      ************************************************/
# /********************************************************************************************************************/
# Constants used for working mode
OFFLINE = 0
ONLINE = 1

# Constants used for output register address
IO_OUTPUT1 = 0x00
IO_OUTPUT2 = 0x01
IO_OUTPUT3 = 0x02
IO_OUTPUT4 = 0x03

IO_OUTPUT5 = 0x04
IO_OUTPUT6 = 0x05
IO_OUTPUT7 = 0x06
IO_OUTPUT8 = 0x07

# Constants used for output register address
IO_INPUT1 = 0x00
IO_INPUT2 = 0x01
IO_INPUT3 = 0x02
IO_INPUT4 = 0x03

IO_INPUT5 = 0x04
IO_INPUT6 = 0x05
IO_INPUT7 = 0x06
IO_INPUT8 = 0x07


MAX_ATTEMPT = 3


def _initialized(func):
    """ prior decorator.

    """

    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], SafetyIO):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement.'
            raise Exception(error_message)

        _self = args[0]
        if not _self.isInitialized:
            error_message = "SafetyIO is not initialized."
            raise Exception(error_message)
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class SafetyIO(object):
    def __init__(self, connection, mode=ONLINE):
        # Connection params
        self.__connection = connection
        # Working mode
        self.__mode = mode
        # Communication handle
        self.__comm = None
        # Flag
        self.__is_initialized = False

    @property
    def isInitialized(self):
        return self.__is_initialized

    def initialize(self):
        port = self.__connection['port']
        baudrate = self.__connection['baudrate']
        bytesize = self.__connection['bytesize']
        parity = self.__connection['parity']
        stopbits = self.__connection['stopbits']
        timeout = self.__connection['timeout']
        if not self.__is_initialized:
            self.__comm = ModbusClient(port=port, baudrate=baudrate,
                                       databits=bytesize, parity=parity, stopbits=stopbits,
                                       errorcheck="crc", method="RTU", timeout=timeout)
            connected = self.__comm.connect()
            if not connected:
                error_message = "Open channel failed with %s" % self.__connection
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
            time.sleep(0.1)
            self.__is_initialized = True

    def finalize(self):
        self.__is_initialized = False
        if self.__comm is not None:
            self.__comm.close()

    @_initialized
    def read_input_byid(self, input_address, prediction=None):
        """
            Read input by ID

            :param input_address: Address of input
            :param prediction: Input state prediction

            :return:
        """
        if self.__mode != OFFLINE:
            response = self.__comm.read_discrete_inputs(address=input_address, count=1,
                                                        unit=self.__connection['id'])
            if response.isError():
                raise Exception(response.message)
            return response.bits[0]
        else:
            if prediction is not None:
                return prediction
            else:
                return 0

    @_initialized
    def read_input(self, address_start, address_end, prediction=None):
        """
            Read input

            :param address_start: Start index of input address
            :param address_end: End index of input address
            :param prediction: Input state prediction

            :return:
        """
        if self.__mode != OFFLINE:
            count = address_end - address_start + 1
            response = self.__comm.read_discrete_inputs(address=address_start, count=count,
                                                        unit=self.__connection['id'])
            if response.isError():
                raise Exception(response.message)
            return [response.bits[i] for i in range(count)]
        else:
            if prediction is not None:
                return prediction
            else:
                return [0 for _ in range(int(address_end - address_start))]

    @_initialized
    def set_output_byid(self, output_address, value):
        """
            Set output by ID

            :param output_address: Address of output
            :param value: Output value

            :return:
        """
        if self.__mode != OFFLINE:
            response = self.__comm.write_coil(address=output_address, value=value,
                                              unit=self.__connection['id'])
            if response.isError():
                raise Exception(response.message)

    @_initialized
    def set_output(self, output_addresses, values):
        """
            Set output

            :param output_addresses: Addresses of output
            :param values: Output values

            :return:
        """
        if self.__mode != OFFLINE:
            response = self.__comm.write_coils(address=output_addresses, value=values,
                                               unit=self.__connection['id'])
            if response.isError():
                raise Exception(response.message)

    @_initialized
    def update_input(self):
        state = {}
        input_maps = self.__connection['input_maps']
        for input_key in input_maps:
            input_map = input_maps[input_key]
            try:
                input_state = self.read_input_byid(input_map['address'], input_map['trigger'])
                if input_state == input_map['trigger']:
                    state[input_key] = input_state
            except Exception as err:
                logger.warning("Read Safety IO %s status with error: %s" % (input_key, err))
                # 当急停状态读取出现异常，立即响应为急停
                if input_key == 'emergency':
                    state[input_key] = input_map['trigger']
        return state
