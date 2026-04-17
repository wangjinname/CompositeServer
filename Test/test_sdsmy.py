# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import datetime
import math
import random
import time

from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE

driver = Driver()
driver.load("SDSMY", mode=ONLINE, parameters={"CAN": {'channel_name': 'PCAN_USBBUS2',
                                                         'interface': 'pcan', 'baud_rate': 1000000, 'canopen': 1}})
print(driver.get_joints(driver.get_joint_ids()))
# driver.move_joints([1], [45.0], 20, 20, True)
# time.sleep(10)
# driver.move_joints([1], [0.0], 20, 20, True)
# # time.sleep(1)
# print(time.monotonic())
# driver.move_joints([4], [45.0], 45, 90, True)
# driver.move_joints([4], [0.0], 45, 90, True)
# print(time.monotonic())
time.sleep(1)
# driver.calibrate([1, 3, 4])
print(driver.get_joints(driver.get_joint_ids()))
time.sleep(1)
driver.finalize()
