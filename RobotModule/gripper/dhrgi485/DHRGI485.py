# -*- coding: utf-8 -*-
# Thirdparty
import math
import time
import numpy
from pymodbus.client.sync import ModbusSerialClient as ModbusClient

# Location
from .defines import *

# Utils
from Utils.error import *
from Utils.tools import write_int, read_int
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('DHRGI485')


# /********************************************************************************************************************/
# /**********************************************      DH485 module      **********************************************/
# /********************************************************************************************************************/
class DHRGI485:
    def __init__(self, bus, config, connections):
        self.__slave_id = config['id']
        self.__config = config
        self.__bus = bus
        self.__connections = connections
        self.__connection = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, mode=REINITIALIZE, enable=ONLINE):
        """
            Initialize DH gripper, re-calibrate gripper and rotary zero position.

            :param mode: Initialize mode, match different gripper module
            :param enable: Working mode.

            :return:
        """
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

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_INITIALIZE,
                                                            value=write_int(mode, 8), unit=self.__slave_id)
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
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

        while True:
            if self.get_gripper_initialize_status() == GRIPPER_INITIALIZED \
                    and self.get_rotary_initialize_status() == ROTARY_INITIALIZED:
                break
            time.sleep(0.1)

    def finalize(self):
        """
            Finalize DH gripper, close communication connection.

            :return:
        """
        if self.__bus is None:
            self.__connection.close()

    def set_gripper_force(self, force=100):
        """
            Set gripper force, gripper will stop until force match this value in motion.
            Default 100%.

            :param force: Force value (20%-100%)

            :return:
        """
        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param must be type of integer")

        if force < GRIPPER_FORCE_MIN or force > GRIPPER_FORCE_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param must be type of integer")

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_GRIPPER_FORCE,
                                                            value=write_int(force, 8), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper force, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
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
        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param must be type of integer")

        if position < GRIPPER_POSITION_MIN or position > GRIPPER_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param is out of range")

        error_times = 0
        while error_times < 10:
            try:
                current_position = self.get_gripper_position()
                if current_position != position:
                    attempt = 0
                    while True:
                        response = self.__connection.write_register(address=ADDRESS_SET_GRIPPER_POSITION,
                                                                    value=write_int(position, 16), unit=self.__slave_id)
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
                    time.sleep(0.5)

                if block:
                    while True:
                        status = self.get_gripper_status()
                        if status != GRIPING:
                            break
                        time.sleep(0.01)
                return
            except Exception as err:
                logger.warning("Failed to set gripper position with error: %s retry" % str(err))
                error_times += 1
                if error_times > 9:
                    error_message = "Failed to set gripper position with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)
                time.sleep(0.01)

    def set_gripper_velocity(self, velocity):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_POSITION_MIN or velocity > GRIPPER_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param is out of range")

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_GRIPPER_VELOCITY,
                                                            value=write_int(velocity, 8), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper velocity, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to set gripper velocity with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def set_rotary_position(self, position, block=True):
        """
            Set rotary position, position unit is degree(°).
            Base rotary positon value is set to adress position low (0x0105),
            rotary position count is set to address position high (0x0106).
            Position range is [-160 * 32768, 160 * 32768]

            :param position: Position value
            :param block: Is blocked motion

            :return:
        """
        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param must be type of integer")

        if position < ROTARY_POSITION_MIN or position > ROTARY_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param is out of range")

        try:
            attempt = 0
            position_count = int(position / 32767) if position >= 0 else int(position / 32768)
            position_base = int(position % 32767) if position >= 0 else int(position % 32768 - 32768)
            # Set position high
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_ROTARY_POSITION_HIGH,
                                                            value=write_int(position_count, 16), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set rotary position high, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
            # Set position low
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_ROTARY_POSITION_LOW,
                                                            value=write_int(position_base, 16), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set rotary position low, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break

            # Make sure motion started
            time.sleep(0.1)

            if block:
                while True:
                    status = self.get_rotary_status()
                    if status != ROTARY_RUNNING:
                        break
                    time.sleep(0.01)
        except Exception as err:
            error_message = "Failed to set rotary position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def set_rotary_velocity(self, velocity):
        """
            Set rotary velocity, rotary will move base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < ROTARY_VELOCITY_MIN or velocity > ROTARY_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'velocity' param is out of range")

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_ROTARY_VELOCITY,
                                                            value=write_int(velocity, 8), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set rotary velocity, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to set rotary velocity with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def set_rotary_force(self, force):
        """
            Set rotary force, rotary will rotate with this force until blocked.

            :param force: Force value (20%-100%)

            :return:
        """
        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param must be type of integer")

        if force < ROTARY_FORCE_MIN or force > ROTARY_FORCE_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'force' param is out of range")

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_ROTARY_FORCE,
                                                            value=write_int(force, 8), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set rotary force, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to set rotary force with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def set_rotary_relative_position(self, position):
        """
            Set rotary relative position, position unit is degree(°).
            Rotary position high will auto clear when rotary positon over range.

            :param position: Relative position value

            :return:
        """
        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param must be type of integer")

        if position < ROTARY_RELATIVE_POSITION_MIN or position > ROTARY_RELATIVE_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'position' param is out of range")

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_ROTARY_RELATIVE_POSITION,
                                                            value=write_int(position, 16), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set rotary relative position, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to set rotary relative position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def rotary_stop(self):
        """
            Rotary stop.
            The stop process is a planned stop with a maximum duration of 0.5 seconds.

            :return:
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_ROTARY_STOP,
                                                            value=ROTARY_STOP, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Rotary stop, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to stop rotary with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def set_rotary_block_mode(self, mode):
        """
            Set rotary block mode. Rotary is rotated continue or not when rotary is blocked.
            Default rotated continue.

            :param mode: Rotary block mode

            :return:
        """
        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'mode' param must be type of integer")

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_SET_ROTARY_BLOCK_MODE,
                                                            value=write_int(mode, 8), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set rotary block mode, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to set rotary block mode with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def reset_rotary_position(self, mode=ROTARY_RESET_POSITION):
        """
            Reset rotary position whthin one circle.
            Position set to 0~360 while positon is over zero before reset.
            Position set to -360~0 while positon is below zero before reset.

            :param mode: Reset rotary position mode

            :return:
        """
        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DH485_ILLPARAM, "'mode' param must be type of integer")

        try:
            attempt = 0
            while True:
                response = self.__connection.write_register(address=ADDRESS_RESET_ROTARY_POSITION,
                                                            value=write_int(mode, 8), unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Reset rotary position, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                break
        except Exception as err:
            error_message = "Failed to reset rotary position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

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
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_GRIPPER_INITIALIZE_STATUS,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get gripper initialize status, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return read_int(response.registers[0], 8)
        except Exception as err:
            error_message = "Failed to get gripper initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0‰-1000‰)
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_GRIPPER_POSITION,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get gripper position, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return read_int(response.registers[0], 16)
        except Exception as err:
            error_message = "Failed to get gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_GRIPPER_STATUS,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get gripper status, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return read_int(response.registers[0], 8)
        except Exception as err:
            error_message = "Failed to get gripper status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_rotary_position(self):
        """
            Get rotary position.
            Base rotary positon value is read from adress position low (0x0208),
            rotary position count is read from address position high (0x0209).
            Rotary position = rotary low + rotary high * 32768

            :return: Rotary position (-32768~32767)
        """
        position_base = 0
        position_count = 0
        try:
            # Get position low
            attempt = 0
            while True:
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_ROTARY_POSITION_LOW,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get rotary position low, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                position_base = read_int(response.registers[0], 16)
                break
            # Get positon high
            attempt = 0
            while True:
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_ROTARY_POSITION_HIGH,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get rotary position high, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                position_count = read_int(response.registers[0], 16)
                break
            return position_base + position_count * 32768
        except Exception as err:
            error_message = "Failed to get rotary position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_error_status(self):
        """
            Get error status. Get error code message from gripper.

            :return: Error status
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_ERROR_STATUS,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get error status, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return read_int(response.registers[0], 8)
        except Exception as err:
            error_message = "Failed to get error status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_rotary_initialize_status(self):
        """
            Get rotary initialize status, check rotary is initialized or not.

            :return: Rotary initialize status
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_ROTARY_INITIALIZE_STATUS,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get rotary initialize status, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return read_int(response.registers[0], 8)
        except Exception as err:
            error_message = "Failed to get rotary initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)

    def get_rotary_status(self):
        """
            Get rotary status, check rotary is rotating or not.

            :return: Rotary status
        """
        try:
            attempt = 0
            while True:
                response = self.__connection.read_holding_registers(address=ADDRESS_GET_ROTARY_STATUS,
                                                                    count=1, unit=self.__slave_id)
                if response.isError():
                    if response.fcode == 3 and attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Get rotary status, %s attempt" % attempt)
                        continue
                    else:
                        raise Exception(response.message)
                return read_int(response.registers[0], 8)
        except Exception as err:
            error_message = "Failed to get rotary status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)


if __name__ == "__main__":
    series = 0
    cfg = {"id": 0x0A, "port": "COM28", "baudrate": 115200, "bytesize": 8,
           "parity": 'N', "stopbits": 1, "timeout": 3}
    dh485 = DHRGI485(series, cfg, None)
    dh485.initialize()
    while True:
        gripper_status = dh485.get_gripper_initialize_status()
        if gripper_status == GRIPPER_INITIALIZED:
            break
        time.sleep(0.1)

    dh485.set_gripper_velocity(5)
    # dh485.set_gripper_position(0)
    # time.sleep(0.1)
    # while True:
    #     status = dh485.get_gripper_status()
    #     if status != GRIPING:
    #         break
    #

    # 2400
    # 2750
    # 800

    dh485.set_gripper_position(800)
    time.sleep(0.1)
    while True:
        stat = dh485.get_gripper_status()
        if stat != GRIPING:
            break

    # dh485.set_rotary_position(3600)
    # time.sleep(0.1)
    # while True:
    #     status = dh485.get_rotary_status()
    #     if status != ROTARY_RUNNING:
    #         break
    #
    # print(dh485.get_rotary_position())
    #
    # dh485.set_rotary_position(-3600)
    # time.sleep(0.1)
    # while True:
    #     status = dh485.get_rotary_status()
    #     if status != ROTARY_RUNNING:
    #         break
    #
    # print(dh485.get_rotary_position())

    dh485.unload()
