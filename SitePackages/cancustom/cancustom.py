# -*- coding: utf-8 -*-
#
#  ~~~~~~~~~~~~
#
#  Custom-defined protocol using CAN bus
#
#  ~~~~~~~~~~~~
#
#  ------------------------------------------------------------------
#  Author : Nate Huang
#  Last change: 2024-07-24
#
#  Language: Python 3.x
#  ------------------------------------------------------------------
#
import time
import threading
import queue
import uuid
import copy

# Local Thirdparty
from SitePackages import can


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
    """
        Custom-defined protocol for singal CAN message
    """
    # Transmit timed out
    TIMEOUT = 0.5
    # Transmit max retry times
    MAX_TIMES = 3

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
                    times = 0
                    while True:
                        # Send message and check return
                        self.__bus.send(msg.message, timeout=self.TIMEOUT)
                        # Wait for receiving message
                        try:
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
                            break
                        except Exception as err:
                            print(str(err))
                            times += 1
                            if str(err) == "timed out" and times < self.MAX_TIMES:
                                continue
                            else:
                                raise err
                except Exception as err:
                    self.__recv_pool[msg.uuid] = err

    def initialize(self):
        """
            Initialize CAN custom.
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
            Finalize CAN custom.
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


class MultiCANBusCustom(threading.Thread):
    """
        Custom-defined protocol for Multiple CAN message
    """
    # Transmit timed out
    TIMEOUT = 0.5
    # Respone interval
    INTERVAL = 0.5
    # Transmit max retry times
    MAX_TIMES = 3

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
                    times = 0
                    while True:
                        # Send message and check return
                        timestamp = time.monotonic()
                        if len(msg.message) > 8:
                            # Split message package
                            for i in range(int(len(msg.message) / 8) + 1):
                                istart = i * 8
                                if istart + 8 > len(msg.message):
                                    iend = len(msg.message)
                                else:
                                    iend = istart + 8
                                sub_msg = msg.message[istart: iend]
                                timestamp = time.monotonic()
                                transmit_sub_msg = can.Message(timestamp=timestamp,
                                                               arbitration_id=self.__send_cob_id,
                                                               data=sub_msg, is_extended_id=False)
                                self.__bus.send(transmit_sub_msg, timeout=self.TIMEOUT)
                        else:
                            timestamp = time.monotonic()
                            transmit_msg = can.Message(timestamp=timestamp,
                                                       arbitration_id=self.__send_cob_id,
                                                       data=msg.message, is_extended_id=False)
                            self.__bus.send(transmit_msg, timeout=self.TIMEOUT)

                        try:
                            # Wait for receiving message
                            timeout = time.monotonic() + self.TIMEOUT
                            interval = time.monotonic()
                            # Response
                            recv = ""
                            is_recv = False
                            while True:
                                if not is_recv and time.monotonic() > timeout:
                                    raise Exception("timed out")
                                if self.__recv_cob_id in self.__listener.dpool:
                                    if self.__listener.dpool[self.__recv_cob_id].timestamp >= timestamp:
                                        recv_message = self.__listener.dpool[self.__recv_cob_id]
                                        if isinstance(recv_message, can.Message):
                                            recv += recv_message.data.hex().upper()
                                        self.__listener.dpool.pop(self.__recv_cob_id)
                                        interval = time.monotonic()
                                        is_recv = True
                                if is_recv:
                                    if time.monotonic() - interval > self.INTERVAL:
                                        self.__recv_pool[msg.uuid] = recv
                                        break
                                time.sleep(0.005)
                            break
                        except Exception as err:
                            print(str(err))
                            times += 1
                            if str(err) == "timed out" and times < self.MAX_TIMES:
                                continue
                            else:
                                raise err
                except Exception as err:
                    self.__recv_pool[msg.uuid] = err

    def initialize(self):
        """
            Initialize CAN custom.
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
            Finalize CAN custom.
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
        transmit_msg = data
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
