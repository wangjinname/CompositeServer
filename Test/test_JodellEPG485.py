# -*- coding: utf-8 -*-
import platform
import time

sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

from RobotModule.gripper.jodellepg485.JodellEPG485 import JodellEPG485


config = {"id": 0x09, "port": "COM10", "baudrate": 115200,
          "bytesize": 8, "parity": "N", "stopbits": 1, "timeout": 3}

jodell = JodellEPG485(None, config, None)
jodell.initialize()
time.sleep(1)

for i in range(10):
    jodell.set_gripper_position(0)
    jodell.set_gripper_position(255)
time.sleep(5)

jodell.unload()
