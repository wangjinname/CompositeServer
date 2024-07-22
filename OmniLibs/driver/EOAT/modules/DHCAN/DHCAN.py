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
from OmniLibs.driver.EOAT.modules.DHCAN.defines import *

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


class DHCAN:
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


if __name__ == "__main__":
    cfg = {"id": 0x01, "can_id": 0x0A, "channel_name": "PCAN_USBBUS1",
           "interface": "pcan", "baud_rate": 1000000}
    params = None
    dhcan = DHCAN(None, cfg, None, params)
    dhcan.initialize()
    while True:
        gripper_status = dhcan.get_gripper_initialize_status()
        if gripper_status == GRIPPER_INITIALIZED:
            break
        time.sleep(0.1)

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

    time.sleep(1)
    dhcan.unload()
