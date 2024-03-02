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

WORKSPACE_PATH = os.path.abspath(os.path.join(HOME_PATH, 'ximaging', 'workspace'))

CONFIG_PATH = os.path.abspath(os.path.join(APP_PATH, 'config'))

# MAIN_PATH = os.path.abspath(os.path.join(HOME_PATH, 'ximaging', 'application'))
# LOG_PATH = os.path.abspath(os.path.join(MAIN_PATH, 'logs'))
# DATA_PATH = os.path.abspath(os.path.join(MAIN_PATH, 'data'))

# libs
OMNILIBS_DEVICE_PATH = os.path.join(APP_PATH, 'config')
OMNILIBS_COMPO_PATH = os.path.join(OMNILIBS_DEVICE_PATH, 'components')
OMNILIBS_MOTOR_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'motors'))
OMNILIBS_ROBOT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'devices'))
OMNILIBS_EOAT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'EOAT'))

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
                        # if key == "LOG_PATH":
                        #     LOG_PATH = value
                        # if key == "DATA_PATH":
                        #     DATA_PATH = value
                        # OmniLibs
                        if key == "OMNILIBS_COMPO_PATH":
                            OMNILIBS_COMPO_PATH = value
                            OMNILIBS_MOTOR_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'motors'))
                            OMNILIBS_ROBOT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'devices'))
                            OMNILIBS_EOAT_CONFIG_PATH = os.path.abspath(os.path.join(OMNILIBS_COMPO_PATH, 'EOAT'))
except Exception as e:
    print(e)

# if not os.path.isdir(LOG_PATH):
#     os.makedirs(LOG_PATH, exist_ok=True)
#
# if not os.path.isdir(DATA_PATH):
#     os.makedirs(DATA_PATH, exist_ok=True)
