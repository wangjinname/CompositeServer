# -*- coding: utf-8 -*-
# Thirdparty
import math
import time
import numpy
from pymodbus.client.sync import ModbusSerialClient as ModbusClient

# Location
from .defines import *
from ..defines import *

# Utils
from Utils.error import *
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('JodellEPG')


# /********************************************************************************************************************/
# /*******************************************      Jodell EPG module      ********************************************/
# /********************************************************************************************************************/
class JodellEPG(object):
    def __init__(self, bus, config, connections):
        self.__slave_id = config['id']
        self.__config = config
        self.__bus = bus
        self.__connections = connections
        self.__connection = None
        # Variables
        self.__velocity = VELOCITY_MAX
        self.__torque = TORQUE_MAX

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, enable=ONLINE):
        """
            Initialize Jodell EPG gripper.

            :return:
        """
        if self.__bus:
            self.__connection = connections[self.__bus]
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
                    raise AssertError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)
                time.sleep(0.5)

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_CONTROL_REGISTER,
                                                            value=CONTROL_REGISTER_ACT_ENABLE,
                                                            unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Initialize, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to initialize with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

        while True:
            gripper_status = self.get_gripper_initialize_status()
            if gripper_status & STATUS_REGISTER_ACT_ENABLE == STATUS_REGISTER_ACT_ENABLE \
                    and gripper_status & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED:
                break
            time.sleep(0.1)

    def finalize(self):
        """
            Finalize Jodell EPG gripper, close communication connection.

            :return:
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_CONTROL_REGISTER,
                                                            value=CONTROL_REGISTER_ACT_DISABLE,
                                                            unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Initialize, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to initialize with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

        if self.__bus is None:
            self.__connection.close()

    def set_gripper_force(self, force=TORQUE_MAX):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value (1-255)

            :return:
        """
        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'force' param must be type of integer")

        if force < TORQUE_MIN or force > TORQUE_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'force' param must be in range [%s: %s]"
                             % (TORQUE_MIN, TORQUE_MAX))

        self.__torque = force

    def set_gripper_position(self, position=POSITION_MAX, block=True):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value (0-255)
            :param block: Is blocked motion

            :return:
        """
        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'position' param must be type of integer")

        if position < POSITION_MIN or position > POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'position' param must be in range [%s: %s]"
                             % (POSITION_MIN, POSITION_MAX))

        try:
            current_position = self.get_gripper_position()
            if current_position != position:
                attempt = 0
                while True:
                    value = self.__velocity | (self.__torque << 8)
                    response = self.__connection.write_register(address=ADDRESS_VELOCITY_AND_TORQUE_REGISTER,
                                                                value=value, unit=self.__slave_id)
                    if response.isError():
                        if response.fcode == 3 and attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning("Set gripper position, %s attempt" % attempt)
                            continue
                        else:
                            raise Exception(response.message)
                    break

                attempt = 0
                while True:
                    value = abs(position - POSITION_MAX) << 8
                    response = self.__connection.write_register(address=ADDRESS_POSITION_REGISTER,
                                                                value=value, unit=self.__slave_id)
                    if response.isError():
                        if response.fcode == 3 and attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning("Set gripper position, %s attempt" % attempt)
                            continue
                        else:
                            raise Exception(response.message)
                    break

                attempt = 0
                while True:
                    value = CONTROL_REGISTER_ACT_ENABLE | CONTROL_REGISTER_GTO_TARGET
                    response = self.__connection.write_register(address=ADDRESS_CONTROL_REGISTER,
                                                                value=value, unit=self.__slave_id)
                    if response.isError():
                        if response.fcode == 3 and attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning("Set gripper position, %s attempt" % attempt)
                            continue
                        else:
                            raise Exception(response.message)
                    break

                # Make sure motion started
                time.sleep(0.2)
        except Exception as err:
            error_message = "Failed to set gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

        if block:
            while True:
                status = self.get_gripper_status()
                if status != STATUS_GRIPING:
                    break
                time.sleep(0.05)

    def set_gripper_velocity(self, velocity=VELOCITY_MAX):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1-255)

            :return:
        """
        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'velocity' param must be in range [%s: %s]"
                             % (VELOCITY_MIN, VELOCITY_MAX))

        self.__velocity = velocity

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def get_gripper_initialize_status(self):
        """
            Get gripper initialize status, check gripper is initialized or not.

            :return: Initialize status
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_input_registers(address=ADDRESS_STATUS_REGISTER,
                                                                  count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get gripper initialize status, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return response.registers[0]
        except Exception as err:
            error_message = "Failed to get gripper initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0-255)
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_input_registers(address=ADDRESS_ERROR_AND_POSITION_REGISTER,
                                                                  count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get gripper position, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return response.registers[0] >> 8
        except Exception as err:
            error_message = "Failed to get gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_input_registers(address=ADDRESS_STATUS_REGISTER,
                                                                  count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get gripper status, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                status = response.registers[0] & STATUS_REGISTER_OBJ_UNCATCHED
                if status == STATUS_REGISTER_OBJ_TARGETING:
                    return STATUS_GRIPING
                elif status == STATUS_REGISTER_OBJ_OPEN_CATCHED \
                        or status == STATUS_REGISTER_OBJ_CLOSE_CATCHED:
                    return STATUS_GRIP_CATCH
                else:
                    return STATUS_GRIP_NO_CATCH
        except Exception as err:
            error_message = "Failed to get gripper status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)
