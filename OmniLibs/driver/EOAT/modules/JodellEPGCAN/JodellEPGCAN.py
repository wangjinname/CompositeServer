# Thirdparty
import time
import threading
import queue
import uuid
import copy
import math
from pymodbus.framer.rtu_framer import ModbusRtuFramer
from pymodbus.factory import ClientDecoder
from pymodbus.register_read_message import ReadInputRegistersRequest
from pymodbus.register_write_message import WriteSingleRegisterRequest

# Location
from OmniLibs.driver.EOAT.modules.JodellEPGCAN.defines import *

# Utils
from OmniLibs.utils.tools import HEXS2INT
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages import can


# /********************************************************************************************************************/
# /***************************************      Jodell EPG CAN module EOAT      ***************************************/
# /********************************************************************************************************************/
class ICANBusMessage(object):
    """
        Base define of Custom CAN Message
    """
    def __init__(self, uuid=None, message=None):
        # Unique
        self.uuid = uuid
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
        response = None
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


class JodellEPGCAN(object):
    def __init__(self, bus, config, connections):
        self.__slave_id = config['id']
        self.__bus = bus
        if bus is not None:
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

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize Jodell EPG gripper.

            :return:
        """
        try:
            value = CONTROL_REGISTER_ACT_ENABLE
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_REGISTER, value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
        except Exception as err:
            error_message = "Failed to initialize with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def unload(self):
        """
            Finalize Jodell EPG gripper, close communication connection.

            :return:
        """
        try:
            value = CONTROL_REGISTER_ACT_DISABLE
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_REGISTER, value=value, unit=self.__slave_id)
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
        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'position' param must be type of integer")

        if position < POSITION_MIN or position > POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'position' param must be in range [%s: %s]"
                             % (POSITION_MIN, POSITION_MAX))

        try:
            value = self.__velocity | (self.__torque << 8)
            request = WriteSingleRegisterRequest(address=ADDRESS_VELOCITY_AND_TORQUE_REGISTER,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))

            value = abs(position - POSITION_MAX) << 8
            request = WriteSingleRegisterRequest(address=ADDRESS_POSITION_REGISTER,
                                                 value=value, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))

            value = CONTROL_REGISTER_ACT_ENABLE | CONTROL_REGISTER_GTO_TARGET
            request = WriteSingleRegisterRequest(address=ADDRESS_CONTROL_REGISTER, value=value, unit=self.__slave_id)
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
        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPGCAN_ILLPARAM, "'velocity' param must be in range [%s: %s]"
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
            request = ReadInputRegistersRequest(address=ADDRESS_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10])
            return response
        except Exception as err:
            error_message = "Failed to get gripper initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPGCAN_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0-255)
        """
        try:
            request = ReadInputRegistersRequest(address=ADDRESS_ERROR_AND_POSITION_REGISTER,
                                                count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10])
            return response >> 8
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
            request = ReadInputRegistersRequest(address=ADDRESS_STATUS_REGISTER, count=1, unit=self.__slave_id)
            data = self.__framer.buildPacket(request).hex().upper()
            response = self.__can_custom.transmit(data, request.calculateRtuFrameSize(data))
            response = HEXS2INT(response[6:10])
            return response & STATUS_REGISTER_OBJ_UNCATCHED
        except Exception as err:
            error_message = "Failed to get gripper status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_DH485_EXEC, error_message)


if __name__ == "__main__":
    # bus = can.interface.Bus(channel="PCAN_USBBUS1", interface='pcan', bitrate=1000000)
    # # CAN bus notifier
    # notifier = can.Notifier(bus, [])
    # jodell = CANBusCustom(0x10, bus, notifier)
    # jodell.initialize()
    #
    # time.sleep(1)
    #
    # # framer = ModbusRtuFramer(ClientDecoder())
    # # request = WriteSingleRegisterRequest(address=0x03E8, value=0x0001, unit=0x09)
    # # data = framer.buildPacket(request).hex().upper()
    # # print(jodell.transmit(data, request.calculateRtuFrameSize(data)))
    #
    # framer = ModbusRtuFramer(ClientDecoder())
    # request = ReadInputRegistersRequest(address=ADDRESS_STATUS_REGISTER, count=1, unit=0x09)
    # data = framer.buildPacket(request).hex().upper()
    # print(data, request.calculateRtuFrameSize(data))
    # response = jodell.transmit(data, request.calculateRtuFrameSize(data))
    # result = HEXS2INT(response[6:10])
    # print(result)
    #
    # time.sleep(1)
    # jodell.shutdown()

    config = {"id": 0x09, "can_id": 0x10, "channel_name": "PCAN_USBBUS1", "interface": "pcan", "baud_rate": 1000000}
    jodell = JodellEPGCAN(None, config, None)
    jodell.initialize()
    while True:
        gripper_status = jodell.get_gripper_initialize_status()
        if gripper_status == CONTROL_REGISTER_ACT_ENABLE:
            break
        time.sleep(0.1)

    for i in range(20):
        jodell.set_gripper_position(POSITION_MIN)
        time.sleep(0.1)
        while True:
            status = jodell.get_gripper_status()
            if status != STATUS_REGISTER_OBJ_TARGETING:
                break
            time.sleep(0.1)
        jodell.set_gripper_position(POSITION_MAX)
        time.sleep(0.1)
        while True:
            status = jodell.get_gripper_status()
            if status != STATUS_REGISTER_OBJ_TARGETING:
                break
            time.sleep(0.1)

    # series = 0
    # config = {"id": 0x0A, "port": "COM26", "baudrate": 115200, "bytesize": 8,
    #           "parity": 'N', "stopbits": 1, "timeout": 3}
    # dh485 = DH485(series, config, None)
    # dh485.initialize()
    # while True:
    #     gripper_status = dh485.get_gripper_initialize_status()
    #     rotary_status = dh485.get_rotary_initialize_status()
    #     if gripper_status == GRIPPER_INITIALIZED and rotary_status == ROTARY_INITIALIZED:
    #         break
    #     time.sleep(0.1)
    #
    # # dh485.set_gripper_position(0)
    # # time.sleep(0.1)
    # # while True:
    # #     status = dh485.get_gripper_status()
    # #     if status != GRIPING:
    # #         break
    # #
    # # dh485.set_gripper_position(1000)
    # # time.sleep(0.1)
    # # while True:
    # #     status = dh485.get_gripper_status()
    # #     if status != GRIPING:
    # #         break
    #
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
    #
    # dh485.unload()
