import requests
import socket
import time
import threading

from BiosenServer.biosen_server import BiosenServer, BiosenDebug
from XimagingApp.kernel.FAO import FAO


# def get_host_ip():
#     ip = '127.0.0.1'
#     s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#     try:
#         s.connect(('8.8.8.8', 80))
#         ip = s.getsockname()[0]
#     finally:
#         s.close()
#     return ip
#
#
# def preRequest():
#     time.sleep(1)
#     requests.get('http://%s:8300/docs/' % get_host_ip())
#
#
# threading.Thread(target=preRequest).start()


########################################################################################################################
#                                                Singleton                                                             #
########################################################################################################################
fao = FAO()
# 开机初始化
# fao.initialize()

biosen_server = BiosenServer()
if not biosen_server.isAlive:
    biosen_server.start()

biosen_debug = BiosenDebug()
if not biosen_debug.isAlive:
    biosen_debug.start()

