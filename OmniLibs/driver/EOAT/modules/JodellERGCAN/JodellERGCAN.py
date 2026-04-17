# -*- coding: utf-8 -*-
# Thirdparty
import time
import threading
import queue
import uuid
import copy
from pymodbus.framer.rtu_framer import ModbusRtuFramer
from pymodbus.factory import ClientDecoder
from pymodbus.register_read_message import ReadInputRegistersRequest
from pymodbus.register_read_message import ReadHoldingRegistersRequest
from pymodbus.register_write_message import WriteSingleRegisterRequest

# Location
from OmniLibs.driver.EOAT.modules.JodellERGCAN.defines import *

# Utils
from OmniLibs.utils.tools import HEXS2INT, write_int
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages import can
from SitePackages import CANBusCustom


# /********************************************************************************************************************/
# /***************************************      Jodell ERG CAN module EOAT      ***************************************/
# /********************************************************************************************************************/
from Utils.error import XIMAGING_ERROR_JODELLEPG_EXEC


class JodellERGCAN(object):
    def __init__(self, bus, config, connections, parameters):
        self.__slave_id = config['id']
        self.__bus = bus
        self.__config = config
        self.__parameters = parameters
        if connections is not None:
            self.__connection = connections[bus]['bus']
            self.__notifier = connections[bus]['notifier']
        else:
            channel = config['channel_name']
            interface = config['interface']
            bitrate = config['baud_rate']
            # Create CAN client
            self.__connection = can.interface.Bus(channel=channel, interface=interface, bitrate=bitrate)
            self.__notifier = can.Notifier(self.__connection, [])
            time.sleep(0.5)
        self.__can_id = config['can_id']
        self.__can_custom = CANBusCustom(self.__can_id, self.__connection, self.__notifier)
        self.__can_custom.initialize()
        # Modbus RTU framer
        self.__framer = ModbusRtuFramer(ClientDecoder())
        # Variables
        self.__velocity = VELOCITY_MAX
        self.__torque = TORQUE_MAX
        self.__rotary_torque = TORQUE_MAX
        self.__rotary_velocity = VELOCITY_MAX

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize Jodell ERG gripper.

            :return:
        """
        try:
            value = CONTROL_REGISTER_ACT_DISABLE
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_P_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            time.sleep(1)
            value = CONTROL_REGISTER_ACT_ENABLE
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_P_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            time.sleep(1)

            value = CONTROL_REGISTER_ACT_DISABLE
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_R_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            time.sleep(1)
            value = CONTROL_REGISTER_ACT_ENABLE
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_R_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            time.sleep(1)
        except Exception as err:
            error_message = "Failed to initialize JodellERGCAN with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def unload(self):
        """
            Finalize Jodell ERG gripper, close communication connection.

            :return:
        """
        try:
            value = CONTROL_REGISTER_ACT_DISABLE
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_P_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))

            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_R_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to initialize with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

        if self.__bus is None:
            self.__can_custom.shutdown()
            # Shutdown CAN bus
            if self.__notifier is not None:
                self.__notifier.stop()
            if self.__connection is not None:
                self.__connection.shutdown()

    def set_gripper_force(self, force=TORQUE_MAX):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value (1-255)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'force' param must be type of integer")

        if force < TORQUE_MIN or force > TORQUE_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'force' param must be in range [%s: %s]"
                             % (TORQUE_MIN, TORQUE_MAX))

        self.__torque = force

    def set_gripper_position(self, position=POSITION_MAX):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value (0-255)

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'position' param must be type of integer")

        if position < POSITION_MIN or position > POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'position' param must be in range [%s: %s]"
                             % (POSITION_MIN, POSITION_MAX))
        try:
            value = (self.__velocity << 8) | abs(position - POSITION_MAX)
            request = WriteSingleRegisterRequest(address=ADDRESS_POSITION_REGISTER,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))

            value = CONTROL_REGISTER_ACT_ENABLE | CONTROL_REGISTER_GTO_TARGET
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_P_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def set_gripper_velocity(self, velocity=VELOCITY_MAX):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1-255)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'velocity' param must be in range [%s: %s]"
                             % (VELOCITY_MIN, VELOCITY_MAX))

        self.__velocity = velocity

    def set_rotary_position(self, position):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value (0-255)

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'position' param must be type of integer")

        if position < ROTARY_MIN or position > ROTARY_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'position' param must be in range [%s: %s]"
                             % (ROTARY_MIN, ROTARY_MAX))

        current_position = self.get_rotary_position()
        if current_position != position:
            attempt = 0
            while True:
                try:
                    value = (self.__rotary_torque << 8) | self.__rotary_velocity
                    request = WriteSingleRegisterRequest(address=ADDRESS_ROTATE_VELOCITY_REGISTER, value=value, unit=self.__slave_id)
                    data = self.__framer.buildPacket(request).hex().upper()
                    self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))

                    value = write_int(position, 16)
                    request = WriteSingleRegisterRequest(address=ADDRESS_ROTATE_REGISTER, value=value, unit=self.__slave_id)
                    data = self.__framer.buildPacket(request).hex().upper()
                    self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))

                    value = (0 << 8) | CONTROL_REGISTER_ACT_ENABLE
                    request = WriteSingleRegisterRequest(address=ADDRESS_ROTATE_ACT, value=value, unit=self.__slave_id)
                    data = self.__framer.buildPacket(request).hex().upper()
                    self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper rotary with error %s , "
                                       "%s attempt" % (str(err), attempt))
                        continue
                    else:
                        error_message = "Failed to set gripper rotary with error: %s" % str(err)
                        raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def set_rotary_velocity(self, velocity):
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param is out of range")

        self.__rotary_velocity = velocity

    def set_rotary_force(self, force):
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'rotary_force' param must be type of integer")

        if force < TORQUE_MIN or force > TORQUE_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'rotary_force' param is out of range")

        self.__rotary_torque = force

    def get_rotary_position(self):
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_ROTARY_ABSOLUTE_POSITION_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            return response
        except Exception as err:
            error_message = "Failed to get gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def rotary_stop(self):
        pass

    def reset_rotary_position(self):
        self.set_rotary_position(0)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def get_gripper_initialize_status(self):
        """
            Get gripper initialize status, check gripper is initialized or not.

            :return: Initialize status
        """
        try:
            request_p = self.get_position_initialize_status()
            request_r = self.get_rotary_initialize_status()
            if (request_p & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED) and \
                    (request_r & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED):
            # if request_r & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED:
                return 0x01
            else:
                return 0x20
        except Exception as err:
            error_message = "Failed to get gripper initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0-255)
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_POSITION_AND_VELOCITY_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            position = POSITION_MAX - response
            return position
        except Exception as err:
            error_message = "Failed to get gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_POSITION_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            if (response & 0x20 == 0x20) and (response < 0x40):
                return 0x00
            elif ((response & 0x40 == 0x40) or (response & 0x60 == 0x60)) and (response < 0x80):
                return 0x80
            elif (response & 0x80 == 0x80) or (response & 0xA0 == 0xA0):
                return 0x40
            elif response < 0x20:
                return 0x00
            else:
                raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, "Gripper error.")
        except Exception as err:
            error_message = "Failed to get gripper status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def get_rotary_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_ROTATE_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            if (response & 0x20 == 0x20) and (response < 0x40):
                return 0x00
            elif ((response & 0x40 == 0x40) or (response & 0x60 == 0x60)) and (response < 0x80):
                return 0x02
            elif (response & 0x80 == 0x80) or (response & 0xA0 == 0xA0):
                return 0x01
            elif response < 0x20:
                return 0x00
            else:
                raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, "Gripper error.")
        except Exception as err:
            error_message = "Failed to get gripper rotary status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def get_position_initialize_status(self):
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_POSITION_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            return response
        except Exception as err:
            error_message = "Failed to get position initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_rotary_initialize_status(self):
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_ROTATE_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            return response
        except Exception as err:
            error_message = "Failed to get rotary initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_error_status(self):
        """
            Get error status. Get error code message from gripper.

            :return: Error status
        """
        return False
