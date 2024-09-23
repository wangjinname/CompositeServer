# -*- coding: utf-8 -*-
import requests
import socket
import time
import threading
import platform


def get_host_ip():
    ip = '127.0.0.1'
    # s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # try:
    #     s.connect(('8.8.8.8', 80))
    #     ip = s.getsockname()[0]
    # finally:
    #     s.close()
    return ip


def preRequest():
    time.sleep(1)
    requests.get('http://%s:8300/docs/' % get_host_ip())


sysstr = platform.system()
if sysstr != 'Windows':
    threading.Thread(target=preRequest).start()



