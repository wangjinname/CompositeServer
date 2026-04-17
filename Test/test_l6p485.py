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
driver.load("SliderL6P485", mode=ONLINE, parameters={'Modbus': {'port': '/dev/ttyVehicle',
                                                                'baudrate': 38400,
                                                                'bytesize': 8,
                                                                'parity': 'N',
                                                                'stopbits': 2,
                                                                'timeout': 3}})
print(driver.get_joints(driver.get_joint_ids()))
# timeout = time.monotonic() + 1 * 60
# cnt = 0
# print("测试开始：%s" % datetime.datetime.now())
# while True:
#     cnt += 1
#     if time.monotonic() > timeout:
#         print("测试结束，完成时间：%s" % datetime.datetime.now())
#         break
#
#     vel = 20
#     acc = 100
#     joints = [random.uniform(-10.0, 10.0)]
#     driver.move_joints([1], joints, vel, acc, True)
#     time.sleep(1)
#     print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
# driver.move_joints([1], [0.0], 10, 5, True)
# driver.calibrate()
# time.sleep(10)
driver.finalize()
