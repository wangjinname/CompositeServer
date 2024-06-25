# -*- coding: utf-8 -*-
# Thirdparty
import time
from pymodbus.client.sync import ModbusSerialClient as ModbusClient

# Location
from .defines import *
from RobotModule.gripper.defines import *

# Utils
from SitePackages.modbus_queuer.modbus_queuer import ModbusQueuer

from Utils.error import *
from Utils.tools import write_int, read_int
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('DH485')


# /********************************************************************************************************************/
# /***************************************      Jodell EPG 485 module EOAT      ***************************************/
# /********************************************************************************************************************/
class JodellEPGCAN(object):
    def __init__(self, bus, config, connections):
        self.__slave_id = config['id']
        self.__config = config
        self.__bus = bus
        self.__connections = connections
        self.__connection = None
        # Modbus queuer
        self.__mq = None
        # Cache
        self.__velocity = VELOCITY_MAX
        self.__torque = TORQUE_MAX

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, **kwargs):
        """
            Initialize Jodell EPG gripper.

            :param kwargs:
                mode: Initialize mode, match different gripper module.
                enable: Working mode.

            :return:
        """
        mode = CONTROL_REGISTER_ACT_ENABLE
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
                message = {"cmd": "write_register", "address": ADDRESS_CONTROL_REGISTER, "value": write_int(mode, 8)}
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

        while True:
            gripper_status = self.get_gripper_initialize_status()
            if gripper_status & STATUS_REGISTER_STA_ACTIVATING == STATUS_REGISTER_STA_ACTIVATING \
                    and gripper_status & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED:
                break
            time.sleep(0.1)

    def unload(self):
        """
            Finalize Jodell EPG gripper, close communication connection.

            :return:
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_CONTROL_REGISTER,
                           "value": write_int(CONTROL_REGISTER_ACT_DISABLE, 8)}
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

        # Finalze Modbus Queuer
        self.__mq.shutdown()

        if self.__bus is None:
            self.__connection.close()

    def set_gripper_force(self, force=TORQUE_MAX):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value (1-255)

            :return:
        """
        if isinstance(force, float):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param must be type of integer")

        if force < TORQUE_MIN or force > TORQUE_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param must be type of integer")

        self.__torque = force

    def set_gripper_position(self, position=POSITION_MAX, block=True):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value (0-255)
            :param block: Is blocked motion

            :return:
        """
        if isinstance(position, float):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param must be type of integer")

        if position < POSITION_MIN or position > POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param is out of range")

        current_position = self.get_gripper_position()
        if current_position != position:
            attempt = 0
            while True:
                try:
                    value = self.__velocity | (self.__torque << 8)
                    message = {"cmd": "write_register", "address": ADDRESS_VELOCITY_AND_TORQUE_REGISTER,
                               "value": write_int(value, 8)}
                    self.__mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper velocity and torque with error %s , "
                                       "%s attempt" % (str(err), attempt))
                        continue
                    else:
                        error_message = "Failed to set gripper velocity and torque with error: %s" % str(err)
                        raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

            attempt = 0
            while True:
                try:
                    value = abs(position - POSITION_MAX) << 8
                    message = {"cmd": "write_register", "address": ADDRESS_POSITION_REGISTER,
                               "value": write_int(value, 8)}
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

            attempt = 0
            while True:
                try:
                    value = CONTROL_REGISTER_ACT_ENABLE | CONTROL_REGISTER_GTO_TARGET
                    message = {"cmd": "write_register", "address": ADDRESS_CONTROL_REGISTER,
                               "value": write_int(value, 8)}
                    self.__mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper position trigger with error %s , %s attempt" % (str(err), attempt))
                        continue
                    else:
                        error_message = "Failed to set gripper position trigger with error: %s" % str(err)
                        raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

            # Make sure motion started
            time.sleep(0.2)

            if block:
                while True:
                    status = self.get_gripper_status()
                    if status != STATUS_REGISTER_OBJ_TARGETING:
                        break
                    time.sleep(0.01)

    def set_gripper_velocity(self, velocity=VELOCITY_MAX):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1-255)

            :return:
        """
        if isinstance(velocity, float):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param is out of range")

        self.__velocity = velocity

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
                message = {"cmd": "read_holding_registers", "address": ADDRESS_STATUS_REGISTER,
                           "count": 1}
                response = self.__mq.transmit(message)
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

            :return: Gripper position (0-255)
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_ERROR_AND_POSITION_REGISTER, "count": 1}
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
                message = {"cmd": "read_holding_registers", "address": ADDRESS_STATUS_REGISTER, "count": 1}
                response = self.__mq.transmit(message)
                status = read_int(response.registers[0], 8) & STATUS_REGISTER_OBJ_UNCATCHED
                if status == STATUS_REGISTER_OBJ_TARGETING:
                    return STATUS_GRIPING
                elif status == STATUS_REGISTER_OBJ_OPEN_CATCHED or status == STATUS_REGISTER_OBJ_CLOSE_CATCHED:
                    return STATUS_GRIP_CATCH
                else:
                    return STATUS_GRIP_NO_CATCH
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)
