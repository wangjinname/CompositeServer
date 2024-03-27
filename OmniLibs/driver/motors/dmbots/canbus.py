# -*- coding: utf-8 -*-
import time
import threading
import queue
import copy

# Local Thirdparty
from SitePackages import can


# /********************************************************************************************************************/
# /************************************************      CAN BUS      *************************************************/
# /********************************************************************************************************************/
class DriverStatus(object):
    DISABLE = 0x00
    ENABLE = 0x01
    OVER_VOLTAGE = 0x08
    UNDER_VOLTAGE = 0x09
    OVER_CURRENT = 0x0A
    MOS_OVER_TEMPERATURE = 0x0B
    MOTOR_COIL_OVER_TEMPERATURE = 0x0C
    COMUNICATION_LOSS = 0x0D
    OVER_LOAD = 0x0E

    ErrorStatus = [
        OVER_VOLTAGE,
        UNDER_VOLTAGE,
        OVER_CURRENT,
        MOS_OVER_TEMPERATURE,
        MOTOR_COIL_OVER_TEMPERATURE,
        COMUNICATION_LOSS,
        OVER_LOAD,
    ]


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
    TIMEOUT = 5
    # Max Transmit count
    MAX_COUNT = 65536

    def __init__(self, aid, bus: can.interface.BusABC, notifier: can.Notifier):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Arbitration Id
        self.__send_cob_id = 0x100 + aid
        self.__recv_cob_id = 0x000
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
        # uuid count
        self.__count = 0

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
            # assert isinstance(msg, ICANBusMessage)
            # Check data valid
            if msg.empty:
                self.__is_active = False
                break
            else:
                try:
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

    def transmit(self, data):
        """
            Transmit message.
            Write or read value base Object dictionary.

            :param data: Message data

            :return: Value of object dictionary
        """
        # Check listener status
        if self.__listener.exception is not None:
            raise self.__listener.exception
        # Generate CAN bus message
        transmit_uuid = self.get_uuid()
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
                    recv = recv.data.hex().upper()
                    raw_recv = list()
                    for i in range(0, len(recv), 2):
                        raw_recv.append(int(recv[i: i + 2], base=16))
                    return raw_recv
                # Receive data is Exception
                elif isinstance(recv, Exception):
                    raise recv
                else:
                    raise Exception("Unexpected return")
            time.sleep(0.005)

    def get_uuid(self):
        self.__count += 1
        self.__count %= self.MAX_COUNT
        return self.__count


if __name__ == "__main__":
    # tbus = can.interface.Bus(channel="PCAN_USBBUS1", interface='pcan', bitrate=1000000)
    # # CAN bus notifier
    # tnotifier = can.Notifier(tbus, [])
    #
    # dmbots = CANBusCustom(0x01, tbus, tnotifier)
    # dmbots.initialize()
    # print(dmbots.transmit([0x00, 0x00, 0xA0, 0x40, 0x00, 0x00, 0x80, 0x3F]))
    # time.sleep(1)
    # dmbots.shutdown()

    # data = [0x11, 0x81, 0x10, 0x7F, 0xF7, 0xFF, 0x1B, 0x18]
    # status = data[0] & 0x10 >> 4
    # position = uint_to_float((data[1] << 8) + data[2], -600, 600, 16)
    # velocity = uint_to_float((data[3] << 4) + ((data[4] & 0xF0) >> 4), -600, 600, 12)
    # torque = uint_to_float(((data[4] & 0x0F) << 8) + data[5], -600, 600, 12)
    # print(status, position, velocity, torque)

    # import math

    from OmniLibs.utils.tools import write_multi_float

    print(write_multi_float(90, 4, True))
