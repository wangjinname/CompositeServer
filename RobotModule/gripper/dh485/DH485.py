# -*- coding: utf-8 -*-
# Thirdparty
import time
from pymodbus.client.sync import ModbusSerialClient as ModbusClient

# Location
from .defines import *

# Utils
from SitePackages import ModbusQueuer

from Utils.error import *
from Utils.tools import write_int, read_int
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('DH485')


# /********************************************************************************************************************/
# /**********************************************      DH485 module      **********************************************/
# /********************************************************************************************************************/
class DH485:
    def __init__(self, bus, config, connections):
        self.__slave_id = config['id']
        self.__config = config
        self.__bus = bus
        self.__connections = connections
        self.__connection = None
        # Modbus queuer
        self.__mq = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, **kwargs):
        """
            Initialize DH gripper, re-calibrate gripper and rotary zero position.

            :param kwargs:
                mode: Initialize mode, match different gripper module.
                enable: Working mode.

            :return:
        """
        mode = REINITIALIZE
        if "mode" in kwargs.keys():
            mode = kwargs["mode"]

        enable = ONLINE
        if "enable" in kwargs.keys():
            enable = kwargs["enable"]

        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'mode' param must be type of integer")

        if not isinstance(enable, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'enable' param must be type of integer")

        if self.__bus:
            self.__connection = self.__connections[self.__bus]
        else:
            port = self.__config['port']
            baudrate = self.__config['baudrate']
            # bytesize
            if 'bytesize' in self.__config.keys():
                bytesize = self.__config['bytesize']
            else:
                bytesize = 8
            # parity
            if 'parity' in self.__config.keys():
                parity = self.__config['parity']
            else:
                parity = 'N'
            # stopbits
            if 'stopbits' in self.__config.keys():
                stopbits = self.__config['stopbits']
            else:
                stopbits = 1
            timeout = self.__config['timeout']
            # Create modbus client
            if self.__connection is None:
                self.__connection = ModbusClient(port=port, baudrate=baudrate,
                                                 databits=bytesize, parity=parity, stopbits=stopbits,
                                                 errorcheck="crc", method="RTU", timeout=timeout)
                connected = self.__connection.connect()
                if not connected:
                    error_message = "Open channel failed with %s" % self.__config
                    raise AssertError(XIMAGING_ERROR_DH485_EXEC, error_message)
                time.sleep(0.5)

        # Modbus queuer
        self.__mq = ModbusQueuer(self.__slave_id, self.__connection)
        # Initialized Modbus queuer
        self.__mq.initialize()

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_INITIALIZE, "value": write_int(mode, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Initialize with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to initialize with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

        start = time.monotonic()
        while True:
            if self.get_gripper_initialize_status() == GRIPPER_INITIALIZING:
                logger.warning("DH485 Initializing")
                break
            if time.monotonic() - start > 3.0:
                logger.warning("DH485 Initialization status is not changed")
                break
            time.sleep(0.1)

        while True:
            error_status = self.get_error_status()
            if error_status:
                error_message = "DH485 initialization falied with error: %s" % error_status
                raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)
            if self.get_gripper_initialize_status() == GRIPPER_INITIALIZED:
                break
            time.sleep(0.1)

    def finalize(self):
        """
            Finalize DH gripper, close communication connection.

            :return:
        """
        # Finalze Modbus Queuer
        self.__mq.shutdown()

        if self.__bus is None:
            self.__connection.close()

    def set_gripper_force(self, force=100):
        """
            Set gripper force, gripper will stop until force match this value in motion.
            Default 100%.

            :param force: Force value (20%-100%)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param must be type of integer")

        if force < GRIPPER_FORCE_MIN or force > GRIPPER_FORCE_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param must be type of integer")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_GRIPPER_FORCE, "value": write_int(force, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set gripper force with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set gripper force with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def set_gripper_position(self, position, block=True):
        """
            Set gripper position, position unit is 1/1000(‰),
            transform to actual position base actual position range.

            :param position: Position value (0‰-1000‰)
            :param block: Is blocked motion

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param must be type of integer")

        if position < GRIPPER_POSITION_MIN or position > GRIPPER_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param is out of range")

        current_position = self.get_gripper_position()
        if current_position != position:
            attempt = 0
            while True:
                try:
                    message = {"cmd": "write_register", "address": ADDRESS_SET_GRIPPER_POSITION,
                               "value": write_int(position, 16)}
                    self.__mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper position with error %s , %s attempt" % (str(err), attempt))
                        continue
                    else:
                        error_message = "Failed to set gripper position with error: %s" % str(err)
                        raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

            # Make sure motion started
            time.sleep(0.5)

            if block:
                while True:
                    error_status = self.get_error_status()
                    if error_status:
                        error_message = "DH485 initialization falied with error: %s" % error_status
                        raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)
                    status = self.get_gripper_status()
                    if status != GRIPING:
                        break
                    time.sleep(0.01)

    def set_gripper_velocity(self, velocity):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_POSITION_MIN or velocity > GRIPPER_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param is out of range")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_GRIPPER_VELOCITY,
                           "value": write_int(velocity, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set gripper velocity with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set gripper velocity with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def get_gripper_initialize_status(self):
        """
            Get gripper initialize status, check gripper is initialized or not.

            :return: Initialize status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_GRIPPER_INITIALIZE_STATUS,
                           "count": 1}
                response = self.__mq.transmit(message)
                print(read_int(response.registers[0], 8))
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper initialize with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper initialize status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0‰-1000‰)
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_GRIPPER_POSITION, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 16)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper position with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper position with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_GRIPPER_STATUS, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_error_status(self):
        """
            Get error status. Get error code message from gripper.

            :return: Error status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_ERROR_STATUS, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get error status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get error status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)
