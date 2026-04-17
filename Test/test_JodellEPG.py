# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

from RobotModule.gripper.jodellepg.JodellEPG import *


config = {"id": 0x09, "port": "COM6", "baudrate": 115200,
          "bytesize": 8, "parity": "N", "stopbits": 1, "timeout": 3}

jodell = JodellEPG(None, config, None)
jodell.initialize()
while True:
    gripper_status = jodell.get_gripper_initialize_status()
    print(gripper_status)
    if gripper_status == CONTROL_REGISTER_ACT_ENABLE:
        break
    time.sleep(0.1)

for i in range(20):
    jodell.set_gripper_position(POSITION_MIN)
    time.sleep(0.1)
    while True:
        status = jodell.get_gripper_status()
        print(status)
        if status != STATUS_REGISTER_OBJ_TARGETING:
            break
        time.sleep(0.1)
    jodell.set_gripper_position(POSITION_MAX)
    time.sleep(0.1)
    while True:
        status = jodell.get_gripper_status()
        print(status)
        if status != STATUS_REGISTER_OBJ_TARGETING:
            break
        time.sleep(0.1)
jodell.finalize()
