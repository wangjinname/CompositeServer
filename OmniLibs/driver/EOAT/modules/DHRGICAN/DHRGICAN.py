# -*- coding: utf-8 -*-
# Thirdparty
import time
import threading
import queue
import uuid
import copy
import math
from pymodbus.framer.rtu_framer import ModbusRtuFramer
from pymodbus.factory import ClientDecoder
from pymodbus.register_read_message import ReadHoldingRegistersRequest, ReadHoldingRegistersResponse
from pymodbus.register_write_message import WriteSingleRegisterRequest

# Location
from OmniLibs.driver.EOAT.modules.DHRGICAN.defines import *

# Utils
from OmniLibs.utils.tools import HEXS2INT, write_int, read_int
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages import can


# /********************************************************************************************************************/
# /*******************************************      DH CAN module EOAT      *******************************************/
# /********************************************************************************************************************/
class ICANBusMessage(object):
    """
        Base define of Custom CAN Message
    """
    def __init__(self, uid=None, message=None):
        # Unique
        self.uuid = uid
        # Message Content
        self.message = message
        # Is empty messgae or not
        self.empty = False
        if self.uuid is None and self.message is None:
            self.empty = True


class Listener(can.Listener):
    def __init__(self, cob_id, parent):
        super(Listener, self).__init__()
        self.__cob_id = cob_id
        self.__parent = parent
        self.__dpool = {}
        self.__exception = None

    @property
    def dpool(self):
        """
            Data pool of CAN received
        """
        return self.__dpool

    @property
    def exception(self):
        """
            Exception of Listener
        """
        return self.__exception

    def __call__(self, msg: can.Message):
        """
            Call back necessary

            :return:
        """
        self.on_message_received(msg)

    def on_message_received(self, msg):
        """
            CAN message listener

            :return:
        """
        if self.__cob_id == msg.arbitration_id:
            self.__dpool[msg.arbitration_id] = msg

    def on_error(self, exc):
        """
            This method is called to handle any exception in the receive thread.

            :param exc: The exception causing the thread to stop

            :return:
        """
        self.__exception = exc


class CANBusCustom(threading.Thread):
    # Transmit timed out
    TIMEOUT = 0.5

    def __init__(self, aid, bus: can.interface.BusABC, notifier: can.Notifier):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Arbitration Id
        self.__send_cob_id = aid
        self.__recv_cob_id = aid
        # CAN messgae listener
        self.__listener = None
        # CAN bus handle
        self.__bus = bus
        # CAN bus notifier
        self.__notifier = notifier
        # Transmit queue
        self.__send_queue = queue.Queue()
        self.__recv_pool = dict()
        # Flag
        self.__is_active = False

    @property
    def bus(self):
        return self.__bus

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def run(self) -> None:
        """
            Main loop

            :return:
        """
        self.__is_active = True
        while self.__is_active:
            # Get message from queue
            msg = self.__send_queue.get()
            assert isinstance(msg, ICANBusMessage)
            # Check data valid
            if msg.empty:
                self.__is_active = False
                break
            else:
                try:
                    # print(msg.uuid, msg.message)
                    # Send message and check return
                    self.__bus.send(msg.message, timeout=self.TIMEOUT)
                    # Wait for receiving message
                    timeout = time.monotonic() + self.TIMEOUT
                    while True:
                        if time.monotonic() > timeout:
                            raise Exception("timed out")
                        if self.__recv_cob_id in self.__listener.dpool:
                            if self.__listener.dpool[self.__recv_cob_id].timestamp >= msg.message.timestamp:
                                self.__recv_pool[msg.uuid] = self.__listener.dpool[self.__recv_cob_id]
                                self.__listener.dpool.pop(self.__recv_cob_id)
                                break
                        time.sleep(0.005)
                except Exception as err:
                    self.__recv_pool[msg.uuid] = err

    def initialize(self):
        """
            Initialize ZeroErr custom.
            Register notifier and start thread.

            :return:
        """
        # CAN messgae listener
        self.__listener = Listener(self.__recv_cob_id, self)
        # Add notifier
        self.__notifier.add_listener(self.__listener)
        # Start thread
        self.start()

    def shutdown(self):
        """
            Finalize ZeroErr custom.
            Clear queue and shutdown communication bus.

            :return:
        """
        # Clear transmit queue and pool
        self.__send_queue.empty()
        self.__recv_pool.clear()
        # Stop thread
        empty_msg = ICANBusMessage()
        self.__send_queue.put(empty_msg)
        # # Stop notifier
        # if self.__notifier is not None:
        #     self.__notifier.stop()
        # # Shutdown CAN bus
        # if self.__bus is not None:
        #     self.__bus.shutdown()
        # Wait for thread stop
        self.join()

    def transmit(self, raw, num):
        """
            Transmit message.

            :param raw: Raw data message
            :param num: Raw data message byte length

            :return: Transmit result
        """
        # Check listener status
        if self.__listener.exception is not None:
            raise self.__listener.exception
        # Generate Data
        raw_value = list()
        for i in range(num):
            raw_value.append(int(raw[i * 2:i * 2 + 2], base=16))
        data = raw_value
        # Generate CAN bus message
        transmit_uuid = uuid.uuid1()
        transmit_msg = can.Message(timestamp=time.monotonic(),
                                   arbitration_id=self.__send_cob_id,
                                   data=data, is_extended_id=False)
        message = ICANBusMessage(transmit_uuid, transmit_msg)
        # Put into send queue
        self.__send_queue.put(message)
        # Check return
        while self.__is_active:
            if transmit_uuid in self.__recv_pool:
                # Receive and pop data
                recv = copy.deepcopy(self.__recv_pool[transmit_uuid])
                self.__recv_pool.pop(transmit_uuid)
                # Receive data is CAN message
                if isinstance(recv, can.Message):
                    return recv.data.hex().upper()
                # Receive data is Exception
                elif isinstance(recv, Exception):
                    raise recv
                else:
                    raise Exception("Unexpected return")
            time.sleep(0.005)


class DHRGICAN:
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

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, mode=REINITIALIZE):
        """
            Initialize DH gripper, re-calibrate gripper and rotary zero position.

            :param mode: Initialize mode, match different gripper module

            :return:
        """
        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'mode' param must be type of integer")

        try:
            value = write_int(mode, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_INITIALIZE, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to initialize with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def unload(self):
        """
            Finalize DH gripper, close communication connection.

            :return:
        """
        if self.__bus is None:
            self.__can_custom.shutdown()
            # Shutdown CAN bus
            if self.__notifier is not None:
                self.__notifier.stop()
            if self.__connection is not None:
                self.__connection.shutdown()

    def set_gripper_force(self, force=GRIPPER_FORCE_MAX):
        """
            Set gripper force, gripper will stop until force match this value in motion.
            Default 100%.

            :param force: Force value (20%-100%)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'force' param must be type of integer")

        if force < GRIPPER_FORCE_MIN or force > GRIPPER_FORCE_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'force' param must be type of integer")

        try:
            value = write_int(force, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_GRIPPER_FORCE, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set gripper force with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_gripper_position(self, position):
        """
            Set gripper position, position unit is 1/1000(‰),
            transform to actual position base actual position range.

            :param position: Position value (0‰-1000‰)

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'position' param must be type of integer")

        if position < GRIPPER_POSITION_MIN or position > GRIPPER_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'position' param is out of range")

        try:
            value = write_int(position, 16)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_GRIPPER_POSITION,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_gripper_velocity(self, velocity):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_POSITION_MIN or velocity > GRIPPER_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param is out of range")

        try:
            value = write_int(velocity, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_GRIPPER_VELOCITY,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set gripper velocity with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_rotary_position(self, position):
        """
            Set rotary position, position unit is degree(°).
            Base rotary positon value is set to adress position low (0x0105),
            rotary position count is set to address position high (0x0106).
            Position range is [-160 * 32768, 160 * 32768]

            :param position: Position value

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'position' param must be type of integer")

        if position < ROTARY_POSITION_MIN or position > ROTARY_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'position' param is out of range")

        try:
            # Set position high
            position_count = int(position / 32767) if position >= 0 else int(position / 32768)
            value = write_int(position_count, 16)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_ROTARY_POSITION_HIGH,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            # Set position low
            position_base = int(position % 32767) if position >= 0 else int(position % 32768 - 32768)
            value = write_int(position_base, 16)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_ROTARY_POSITION_LOW,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set gripper velocity with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_rotary_velocity(self, velocity):
        """
            Set rotary velocity, rotary will move base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < ROTARY_VELOCITY_MIN or velocity > ROTARY_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param is out of range")

        try:
            value = write_int(velocity, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_ROTARY_VELOCITY, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set rotary velocity with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_rotary_force(self, force):
        """
            Set rotary force, rotary will rotate with this force until blocked.

            :param force: Force value (20%-100%)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'force' param must be type of integer")

        if force < ROTARY_FORCE_MIN or force > ROTARY_FORCE_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'force' param is out of range")

        try:
            value = write_int(force, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_ROTARY_FORCE, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set rotary force with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_rotary_relative_position(self, position):
        """
            Set rotary relative position, position unit is degree(°).
            Rotary position high will auto clear when rotary positon over range.

            :param position: Relative position value

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'position' param must be type of integer")

        if position < ROTARY_RELATIVE_POSITION_MIN or position > ROTARY_RELATIVE_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'position' param is out of range")

        try:
            value = write_int(position, 16)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_ROTARY_RELATIVE_POSITION,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set rotary relative position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def rotary_stop(self):
        """
            Rotary stop.
            The stop process is a planned stop with a maximum duration of 0.5 seconds.

            :return:
        """
        try:
            value = ROTARY_STOP
            request = WriteSingleRegisterRequest(address=ADDRESS_ROTARY_STOP,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to stop rotary with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_rotary_block_mode(self, mode):
        """
            Set rotary block mode. Rotary is rotated continue or not when rotary is blocked.
            Default rotated continue.

            :param mode: Rotary block mode

            :return:
        """
        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'mode' param must be type of integer")

        try:
            value = write_int(mode, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_ROTARY_BLOCK_MODE,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set rotary block mode with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def reset_rotary_position(self, mode):
        """
            Reset rotary position whthin one circle.
            Position set to 0~360 while positon is over zero before reset.
            Position set to -360~0 while positon is below zero before reset.

            :param mode: Reset rotary position mode

            :return:
        """
        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'mode' param must be type of integer")

        try:
            value = write_int(mode, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_RESET_ROTARY_POSITION,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to reset rotary position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def get_gripper_initialize_status(self):
        """
            Get gripper initialize status, check gripper is initialized or not.

            :return: Initialize status
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_GRIPPER_INITIALIZE_STATUS,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            return HEXS2INT(response[6:10], byte_num=2, unsigned=False)
        except Exception as err:
            error_message = "Failed to get gripper initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0‰-1000‰)
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_GRIPPER_POSITION,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            return HEXS2INT(response[6:10], byte_num=2, unsigned=False)
        except Exception as err:
            error_message = "Failed to get gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_GRIPPER_STATUS,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            return HEXS2INT(response[6:10], byte_num=2, unsigned=False)
        except Exception as err:
            error_message = "Failed to get gripper status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_rotary_position(self):
        """
            Get rotary position.
            Base rotary positon value is read from adress position low (0x0208),
            rotary position count is read from address position high (0x0209).
            Rotary position = rotary low + rotary high * 32768

            :return: Rotary position (-32768~32767)
        """
        try:
            # Get positon low
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_ROTARY_POSITION_LOW,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            position_base = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            # Get positon high
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_ROTARY_POSITION_HIGH,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            position_count = HEXS2INT(response[6:10], byte_num=2, unsigned=False)
            return position_base + position_count * 32768
        except Exception as err:
            error_message = "Failed to get rotary position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_error_status(self):
        """
            Get error status. Get error code message from gripper.

            :return: Error status
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_ERROR_STATUS,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            return HEXS2INT(response[6:10], byte_num=2, unsigned=False)
        except Exception as err:
            error_message = "Failed to get error status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_rotary_initialize_status(self):
        """
            Get rotary initialize status, check rotary is initialized or not.

            :return: Rotary initialize status
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_ROTARY_INITIALIZE_STATUS,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            return HEXS2INT(response[6:10], byte_num=2, unsigned=False)
        except Exception as err:
            error_message = "Failed to get rotary initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def get_rotary_status(self):
        """
            Get rotary status, check rotary is rotating or not.

            :return: Rotary status
        """
        try:
            request = ReadHoldingRegistersRequest(address=ADDRESS_GET_ROTARY_STATUS,
                                                  count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            return HEXS2INT(response[6:10], byte_num=2, unsigned=False)
        except Exception as err:
            error_message = "Failed to get rotary status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_gripper_init_velocity(self, velocity):
        """
            Set gripper initialization velocity, gripper will initialize base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_VELOCITY_MIN or velocity > GRIPPER_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param is out of range")

        try:
            value = write_int(velocity, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_GRIPPER_INIT_VELOCITY,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set gripper init velocity with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)

    def set_rotary_init_velocity(self, velocity):
        """
            Set rotary initialization velocity, Rotary will initialize base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_VELOCITY_MIN or velocity > GRIPPER_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHCAN_ILLPARAM, "'velocity' param is out of range")

        try:
            value = write_int(velocity, 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_SET_ROTARY_INIT_VELOCITY,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to set rotary init velocity with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DHCAN_EXEC, error_message)


if __name__ == "__main__":
    import datetime

    cfg = {"id": 0x01, "can_id": 0x0A, "channel_name": "PCAN_USBBUS1",
           "interface": "pcan", "baud_rate": 1000000}
    params = None
    dhcan = DHRGICAN(None, cfg, None, params)
    dhcan.set_rotary_init_velocity(5)
    dhcan.initialize()
    while True:
        gripper_status = dhcan.get_gripper_initialize_status()
        rotary_status = dhcan.get_rotary_initialize_status()
        if gripper_status == GRIPPER_INITIALIZED and rotary_status == ROTARY_INITIALIZED:
            break
        time.sleep(0.1)

    dhcan.set_rotary_velocity(5)
    dhcan.set_gripper_position(0)
    time.sleep(0.1)
    while True:
        status = dhcan.get_gripper_status()
        if status != GRIPING:
            break
        time.sleep(0.1)
    print(dhcan.get_gripper_position())

    dhcan.set_gripper_position(1000)
    time.sleep(0.1)
    while True:
        status = dhcan.get_gripper_status()
        if status != GRIPING:
            break
        time.sleep(0.1)
    print(dhcan.get_gripper_position())

    dhcan.set_rotary_position(360)
    time.sleep(0.1)
    while True:
        status = dhcan.get_rotary_status()
        if status != ROTARY_RUNNING:
            break
        time.sleep(0.1)

    print(dhcan.get_rotary_position())

    dhcan.set_rotary_position(-360)
    time.sleep(0.1)
    while True:
        status = dhcan.get_rotary_status()
        if status != ROTARY_RUNNING:
            break
        time.sleep(0.1)

    print(dhcan.get_rotary_position())
    time.sleep(1)
    dhcan.unload()
