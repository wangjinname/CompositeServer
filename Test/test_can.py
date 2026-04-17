# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

# import time
# import threading
# import can
# import queue
# import uuid
#
#
# # /********************************************************************************************************************/
# # /*********************************************      ZeroErr Custom      *********************************************/
# # /********************************************************************************************************************/
# class ICANBusMessage(object):
#     def __init__(self, uuid=None, message=None):
#         self.uuid = uuid
#         self.message = message
#         self.empty = False
#         if self.uuid is None and self.message is None:
#             self.empty = True
#
#
# class Listener(can.Listener):
#     LISTENER_ML = threading.Lock()
#
#     def __init__(self, parent):
#         super(Listener, self).__init__()
#         self.__parent = parent
#         self.__dpool = {}
#         self.__exception = None
#
#     @property
#     def dpool(self):
#         return self.__dpool
#
#     @property
#     def exception(self):
#         return self.__exception
#
#     def __call__(self, msg: can.Message):
#         """
#             Call back necessary
#
#             :return:
#         """
#         self.on_message_received(msg)
#
#     def on_message_received(self, msg):
#         """
#             CAN message listener
#
#             :return:
#         """
#         self.LISTENER_ML.acquire()
#         self.__dpool[msg.arbitration_id] = msg
#         self.LISTENER_ML.release()
#
#     def on_error(self, exc):
#         """
#             This method is called to handle any exception in the receive thread.
#
#             :param exc: The exception causing the thread to stop
#
#             :return:
#         """
#         self.__exception = exc
#
#
# class ZeroErrCustom(threading.Thread):
#     def __init__(self, aid, channel="PCAN_USBBUS1", bitrate=1000000):
#         threading.Thread.__init__(self)
#         self.setDaemon(True)
#         # Register Id
#         self.__send_cob_id = 0x640 + aid
#         self.__recv_cob_id = 0x5C0 + aid
#         # CAN bus handle
#         self.__bus = can.interface.Bus(channel=channel, interface='pcan', bitrate=bitrate)
#         bus_filter = [{"can_id": self.__send_cob_id, "can_mask": 0xFFFF, "extended": False},
#                       {"can_id": self.__recv_cob_id, "can_mask": 0xFFFF, "extended": False}]
#         self.__bus.set_filters(bus_filter)
#         # CAN messgae listener
#         self.__listener = Listener(self)
#         # CAN bus notifier
#         self.__notifier = can.Notifier(self.__bus, [self.__listener])
#         # Transmit queue
#         self.__send_queue = queue.Queue()
#         self.__recv_pool = dict()
#         # Transmit timed out
#         self.__timeout = 0.5
#         # Flag
#         self.__is_active = False
#         # Start thread
#         self.start()
#
#     @property
#     def bus(self):
#         return self.__bus
#
#     # ///////////////////////////////////////////////////////////
#     # Main function declarations
#     # ///////////////////////////////////////////////////////////
#     def run(self) -> None:
#         """
#             Main loop
#
#             :return:
#         """
#         self.__is_active = True
#         while self.__is_active:
#             # Get message from queue
#             msg = self.__send_queue.get()
#             assert isinstance(msg, ICANBusMessage)
#             # Check data valid
#             if msg.empty:
#                 self.__is_active = False
#                 break
#             else:
#                 try:
#                     # Send message and check return
#                     self.__bus.send(msg.message, timeout=self.__timeout)
#                     # Wait for receiving message
#                     timeout = time.monotonic() + self.__timeout
#                     while True:
#                         if time.monotonic() > timeout:
#                             raise Exception("timed out")
#                         if self.__recv_cob_id in self.__listener.dpool:
#                             if self.__listener.dpool[self.__recv_cob_id].timestamp >= msg.message.timestamp:
#                                 self.__recv_pool[msg.uuid] = self.__listener.dpool[self.__recv_cob_id]
#                 except Exception as err:
#                     self.__recv_pool[msg.uuid] = err
#
#     def shutdown(self):
#         """
#             Finalize ZeroErr custom.
#             Clear queue and shutdown communication bus.
#
#             :return:
#         """
#         # Clear transmit queue and pool
#         self.__send_queue.empty()
#         self.__recv_pool.clear()
#         # Stop thread
#         empty_msg = ICANBusMessage()
#         self.__send_queue.put(empty_msg)
#         # Stop notifier
#         if self.__notifier is not None:
#             self.__notifier.stop()
#         # Shutdown CAN bus
#         if self.__bus is not None:
#             self.__bus.shutdown()
#         # Wait for thread stop
#         self.join()
#
#     def transmit(self, msg):
#         """
#             Transmit message.
#
#             :param msg: CAN bus message
#
#             :return:
#         """
#         # Check listener status
#         if self.__listener.exception is not None:
#             raise self.__listener.exception
#         # Generate CAN bus message
#         transmit_uuid = uuid.uuid1()
#         transmit_msg = can.Message(timestamp=time.monotonic(),
#                                    arbitration_id=self.__send_cob_id,
#                                    data=msg, is_extended_id=False)
#         message = ICANBusMessage(transmit_uuid, transmit_msg)
#         # Put into send queue
#         self.__send_queue.put(message)
#         # Check return
#         while self.__is_active:
#             if transmit_uuid in self.__recv_pool:
#                 recv = self.__recv_pool[transmit_uuid]
#                 if isinstance(recv, can.Message):
#                     return recv.data
#                 elif isinstance(recv, Exception):
#                     raise recv
#                 else:
#                     raise Exception("Unexpected return")
#             time.sleep(0.01)

if __name__ == "__main__":
    # def get_position():
    #     while True:
    #         zero_err.transmit([0x00, 0x02])
    #         time.sleep(0.1)
    #
    # zero_err = ZeroErrCustom(0x0B)
    # threading.Thread(target=get_position).start()
    # running = True
    # while running:
    #     input()
    #     print(zero_err.transmit([0x00, 0x08]))

    from SitePackages import can
    import time
    import threading

    # def run():
    #     global bus, task, task1
    #     while True:
    #         result = task.wait_for_reception()
    #         if result:
    #             msg = can.Message(arbitration_id=0x125, data=[1, 2, 3, 4, 5, 6], is_extended_id=False)
    #             bus.send(msg)
    #             time.sleep(0.001)
    #         else:
    #             break

    bus = can.Bus(interface='pcan', channel="PCAN_USBBUS1", bitrate=1000000)
    time.sleep(3)
    msg = can.Message(arbitration_id=0x0A, data=[0x57, 0x00, 0x00, 0x03, 0x04, 0x00, 0x00, 0x00], is_extended_id=False)
    bus.send(msg)
    msg = can.Message(arbitration_id=0x0A, data=[0x04, 0x00, 0x00, 0x00, 0x00, 0xF7, 0x81, 0x50], is_extended_id=False)
    bus.send(msg)
    msg = can.Message(arbitration_id=0x0A, data=[0x41, 0x00], is_extended_id=False)
    bus.send(msg)
    time.sleep(3)
    bus.shutdown()

    # import threading
    # from SitePackages import can
    # from SitePackages.canopen import Network
    # import time
    #
    # def run():
    #     global bus, canopen
    #     while True:
    #         result = canopen.sync.wait_for_reception()
    #         print(result)
    #         if result:
    #             msg = can.Message(arbitration_id=0x0301, data=[0x88, 0x5F, 0x03, 0x00, 0x00, 0x00, 0x00, 0x00], is_extended_id=False)
    #             bus.send(msg)
    #             msg = can.Message(arbitration_id=0x0201, data=[0x1F, 0x00, 0x08], is_extended_id=False)
    #             bus.send(msg)
    #             time.sleep(0.001)
    #         else:
    #             break
    #
    # # Initialize CAN bus
    # bus = can.interface.Bus(interface='pcan', channel="PCAN_USBBUS1", bitrate=1000000)
    # notifier = can.Notifier(bus, [])
    # time.sleep(0.5)
    # # Initialize CANOpen
    # canopen = Network(bus, notifier)
    # canopen.connect()
    # canopen.check()
    # # Transmit SYNC every 10 ms
    # canopen.sync.start(0.01)
    #
    # threading.Thread(target=run).start()
    # time.sleep(3)
    #
    # canopen.sync.stop()
    #
    # if notifier is not None:
    #     notifier.stop()
    # # Shutdown CAN bus
    # if bus is not None:
    #     bus.shutdown()

