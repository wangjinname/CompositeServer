# -*- coding: utf-8 -*-
import os
import platform
import sys
from loguru import logger

HOME_PATH = os.path.expanduser('~')
WORK_PATH = os.getcwd()

APP_PATH = os.path.abspath(os.path.dirname(__file__))
PRJ_PATH = os.path.abspath(os.path.dirname(os.path.dirname(__file__)))

DIRECT_PATH = os.path.abspath(os.path.join(WORK_PATH, 'omnilibs.properties'))

# libs
OMNILIBS_DEVICE_PATH = os.path.join(APP_PATH, 'config')
OMNILIBS_COMPO_PATH = os.path.join(OMNILIBS_DEVICE_PATH, 'components')
OMNILIBS_MOTOR_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'motors'))
OMNILIBS_ROBOT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'devices'))
OMNILIBS_EOAT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'EOAT'))
OMNILIBS_ASSEMBLIES_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'assemblies'))

try:
    sysstr = platform.system()
    if sysstr != 'Windows':
        with open(DIRECT_PATH, 'r', encoding='UTF-8') as direct_file:
            content = direct_file.readlines()
            for line in content:
                line = line.strip().strip("\n")
                if len(line) > 0:
                    if line[0] != '#':
                        key, value = line.split("=")
                        key = key.strip()
                        value = value.strip()
                        # OmniLibs
                        if key == "OMNILIBS_COMPO_PATH":
                            OMNILIBS_COMPO_PATH = value
                            OMNILIBS_MOTOR_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH,
                                                                                      'motors'))
                            OMNILIBS_ROBOT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH,
                                                                                      'devices'))
                            OMNILIBS_EOAT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH,
                                                                                     'EOAT'))
                            OMNILIBS_ASSEMBLIES_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH,
                                                                                           'assemblies'))
except Exception as e:
    print(e)
