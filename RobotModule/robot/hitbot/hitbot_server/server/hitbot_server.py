# -*- coding: utf-8 -*-
import socket
import threading
import time

from .manager.clientmanager import clientmanager, BASE_START, BASE_STOP, TERMINATOR
from .manager.taskmanager import TaskManager
from .utils.configureloader import ConfigureLoader
from .utils.logger import LoggerManager

logger = LoggerManager().getLogger('hitbot_server')


class Converter(object):
    __buffer_lock = False

    def __init__(self):
        self.__buffer = ""
        self.__task_manager = TaskManager()
        self.__task_manager.start()

    def add_message(self, msg):
        while self.__buffer_is_locked():
            time.sleep(0.001)

        self.__buffer = self.__buffer + msg
        self.__generate_task_message()

    def __generate_task_message(self):
        self.__lock_buffer()
        while not self.__buffer == "":
            if self.__buffer.startswith(BASE_START):
                first_tail = self.__buffer.find(TERMINATOR)
                if first_tail == -1:
                    break
                else:
                    msg = self.__buffer[:first_tail]
                    self.__buffer = self.__buffer[first_tail + len(TERMINATOR):]
                    if msg.count(BASE_START) == msg.count(BASE_STOP):
                        self.__task_manager.add_task_message(msg)
            else:
                first_header = self.__buffer.find(BASE_START)
                if first_header == -1:
                    self.__buffer = ""
                else:
                    self.__buffer = self.__buffer[first_header:]
        self.__unlock_buffer()

    def __lock_buffer(self):
        self.__buffer_lock = True

    def __unlock_buffer(self):
        self.__buffer_lock = False

    def __buffer_is_locked(self):
        return self.__buffer_lock

    def shutdown(self):
        self.__task_manager.shutdown()


class HitbotServer(threading.Thread):
    def __init__(self):
        super().__init__()
        self.setDaemon(True)
        self.__sock = None
        self.__converter = None
        self.__config = ConfigureLoader()

        self.__IPADDR = self.__config.get_config("NETWORK", "ip")
        self.__PORT = int(self.__config.get_config("NETWORK", "port"))
        self.__BUFSIZE = int(self.__config.get_config("NETWORK", "buffer"))
        self.__DEFAULT_TIMEOUT = int(self.__config.get_config("NETWORK", "timeout"))
        self.__MAX_CLIENT = 1

        self.__isTriggered = False
        self.__isAlive = False
        self.__isEnable = False

    def run(self):
        self.__isAlive = True
        if self.__prepare_for_socket():
            while self.__isAlive:
                if self.__isTriggered:
                    time.sleep(0.5)
                    self.__isEnable = False
                    continue

                self.__isEnable = True
                if self.__initialize_socket():
                    self.__wait_for_client()
        logger.info("Finalize HxServer")

    def __prepare_for_socket(self):
        # if int(configure.get_config("SYS", "auto")):
        #     while self.__isAlive:
        #         while self.__isTriggered and self.__isAlive:
        #             time.sleep(1)
        #
        #         try:
        #             s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        #             try:
        #                 s.connect(('8.8.8.8', 80))
        #                 self.__IPADDR = s.getsockname()[0]
        #             finally:
        #                 s.close()
        #             break
        #         except Exception as e:
        #             logger.warning("Can not get IP, error report: %s" % str(e))
        #             time.sleep(1)
        # else:
        #     self.__IPADDR = configure.get_config("SYS", "ip")
        # self.__PORT = int(configure.get_config("SYS", "port"))
        # self.__BUFSIZE = int(configure.get_config("SYS", "buffer_size"))
        # self.__DEFAULT_TIMEOUT = int(configure.get_config("SYS", "timeout"))
        logger.info("Get host ip: %s, port: %s" % (self.__IPADDR, self.__PORT))
        return True

    def __initialize_socket(self):
        self.__sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        while self.__isAlive:
            if self.__isTriggered:
                return False

            try:
                self.__sock.bind((self.__IPADDR, self.__PORT))
                break
            except Exception as e:
                logger.warning("IP is busy now, error report: %s" % str(e))
                time.sleep(1)

        self.__sock.listen(self.__MAX_CLIENT)
        logger.info("Initialize Server with ip: %s, port: %s" % (self.__IPADDR, str(self.__PORT)))
        return True

    def __wait_for_client(self):
        while not self.__isTriggered:
            logger.info("Server is ready to accept client.")

            try:
                C_sock, C_addr = self.__sock.accept()
                C_sock.settimeout(self.__DEFAULT_TIMEOUT)
                clientmanager.login(C_sock, C_addr)
                clientmanager.bufsize = self.__BUFSIZE
                self.__converter = Converter()
                logger.info("Client login with ip: %s, port: %s" % (C_addr[0], str(C_addr[1])))

                while clientmanager.isLogin:
                    try:
                        msg = clientmanager.recv()
                        msg = msg.decode('utf-8')
                        if msg == '':
                            raise Exception("Receive empty msg.")
                        else:
                            self.__converter.add_message(msg)
                    except Exception as e:
                        if str(e) != 'timed out':
                            clientmanager.logout()
                            logger.warning("Catch an error: %s." % str(e))
                        else:
                            clientmanager.shutdown()
                            logger.warning("Catch an error: %s." % str(e))
                logger.info("Client logout.")
                self.__converter.shutdown()
            except Exception as e:
                return False

        logger.info("Server is disabled.")
        return True

    def __finalize_socket(self):
        if clientmanager.isLogin:
            clientmanager.shutdown()
        if self.__sock is not None:
            try:
                self.__sock.shutdown(2)
                self.__sock.close()
                self.__sock = None
            except Exception as e:
                logger.warning("Close socket, error report: %s" % str(e))

    def enable(self):
        self.__isTriggered = False

    def disable(self):
        logger.info("Disable socket")
        self.__isTriggered = True
        self.__finalize_socket()

    def stop(self):
        if not self.__isTriggered:
            self.disable()

        self.__isAlive = False
        self.join()

    @property
    def isEnable(self):
        return self.__isEnable

    @property
    def isAlive(self):
        return self.__isAlive

server = HitbotServer()

