# -*- coding: utf-8 -*-
#
#  ~~~~~~~~~~~~
#
#  Thread safety Modbus queue
#
#  ~~~~~~~~~~~~
#
#  ------------------------------------------------------------------
#  Author : Nate Huang
#  Last change: 2024-06-11
#
#  Language: Python 3.x
#  ------------------------------------------------------------------
#
import threading
import copy
import time
import queue


class IModbusMessage(object):
    """
        Base define of Modbus Message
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


class ModbusQueuer(threading.Thread):
    """
        Thread of Modbus command queue
    """
    # Max Transmit count
    MAX_COUNT = 65536

    def __init__(self, axis_id, connection):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Slave id
        self.__axis_id = axis_id
        # Connection handle
        self.__connection = connection
        # Transmit queue
        self.__send_queue = queue.Queue()
        self.__recv_pool = dict()
        # Flag
        self.__is_active = False
        # uuid count
        self.__count = 0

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
            # Check data valid
            if msg.empty:
                self.__is_active = False
                break
            else:
                try:
                    # Split Message
                    cmd = msg.message["cmd"]
                    # Read Holding Registers
                    if cmd == "read_holding_registers":
                        address = msg.message["address"]
                        count = msg.message["count"]
                        response = self.__connection.read_holding_registers(address=address, count=count,
                                                                            unit=self.__axis_id, timeout=0.5)
                        if response.isError():
                            raise Exception(response.message)
                        self.__recv_pool[msg.uuid] = response
                    # Write Register
                    elif cmd == "write_register":
                        address = msg.message["address"]
                        value = msg.message["value"]
                        response = self.__connection.write_register(address=address, value=value,
                                                                    unit=self.__axis_id, timeout=0.5)
                        if response.isError():
                            raise Exception(response.message)
                        self.__recv_pool[msg.uuid] = response
                    # Write Registers
                    elif cmd == "write_registers":
                        address = msg.message["address"]
                        values = msg.message["values"]
                        response = self.__connection.write_registers(address=address, values=values,
                                                                     unit=self.__axis_id, timeout=0.5)
                        if response.isError():
                            raise Exception(response.message)
                        self.__recv_pool[msg.uuid] = response
                    else:
                        raise Exception("Unknown Modbus command")
                    time.sleep(0.005)
                except Exception as err:
                    self.__recv_pool[msg.uuid] = err

    def initialize(self):
        """
            Initialize Modbus queuer.
            Start thread.

            :return:
        """
        # Start thread
        self.start()

    def shutdown(self):
        """
            Finalize Modbus queuer.
            Clear queue.

            :return:
        """
        # Clear transmit queue and pool
        self.__send_queue.empty()
        self.__recv_pool.clear()
        # Stop thread
        empty_msg = IModbusMessage()
        self.__send_queue.put(empty_msg)
        # Wait for Thread stopping
        self.join()

    def transmit(self, message):
        """
            Transmit message.
            Write or read value base Modbus message.

            :param message: Modbus message

            :return: Response message
        """
        # Generate CAN bus message
        transmit_uuid = self.get_uuid()
        transmit_msg = IModbusMessage(transmit_uuid, message)
        # Put into send queue
        self.__send_queue.put(transmit_msg)
        # Check return
        while self.__is_active:
            if transmit_uuid in self.__recv_pool:
                # Receive and pop data
                recv = copy.deepcopy(self.__recv_pool[transmit_uuid])
                self.__recv_pool.pop(transmit_uuid)
                # Receive data is Exception
                if isinstance(recv, Exception):
                    raise recv
                else:
                    return recv
            time.sleep(0.005)

    def get_uuid(self):
        self.__count += 1
        self.__count %= self.MAX_COUNT
        return self.__count
