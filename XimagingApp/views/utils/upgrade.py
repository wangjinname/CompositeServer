# -*- coding: utf-8 -*-
import os
import yaml
import subprocess
import platform

from Utils.tools import *
from Utils.error import *


########################################################################################################################
#                                              系统更新相关接口                                                           #
########################################################################################################################
class Upgrade(object):
    def __init__(self):
        pass

    @staticmethod
    def restart():
        subprocess.run(['sudo', 'systemctl', 'restart', 'ximaging.service'])

    @staticmethod
    def reboot():
        pass

    @staticmethod
    def get_backups():
        pass

    @staticmethod
    def upload_firmware():
        pass

