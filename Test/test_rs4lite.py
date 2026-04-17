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
driver.load("RS4Lite", mode=ONLINE, parameters={"CAN": {'channel_name': 'PCAN_USBBUS1',
                                                         'interface': 'pcan', 'baud_rate': 500000, 'canopen': 1}})
print(driver.get_joints(driver.get_joint_ids()))

# origin = [0.0, 0.0, -179.8, 179.8]
# # driver.move_joints(driver.get_joint_ids(), origin, 20, 40, True)
# # time.sleep(0.5)
# point, euler = driver.kinematics.forward(origin)
# print(point.tolist(), euler.degree())
# print(driver.kinematics.inverse(point, euler, origin))

driver.move_joints([1, 3, 4], [0.0, 0.0, 0.0], 20, 20, True)
timeout = time.monotonic() + 15 * 60 * 60
cnt = 0
print("测试开始：%s" % datetime.datetime.now())
while True:
    cnt += 1
    if time.monotonic() > timeout:
        print("测试结束，完成时间：%s" % datetime.datetime.now())
        break

    vel = 100
    acc = 120
    joints = [random.uniform(-20.0, 20.0), random.uniform(-40.0, 40.0), random.uniform(-40.0, 40.0)]
    driver.move_joints([1, 3, 4], joints, random.uniform(30, vel), random.uniform(60, acc), True)
    time.sleep(1)
    print(driver.get_joints(driver.get_joint_ids()))
    print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
    if cnt % 10 == 1:
        driver.move_joints([1, 3, 4], [30.0, 40.0, 40.0], 20, 20, True)
        time.sleep(5)
driver.move_joints([1, 3, 4], [30.0, 40.0, 40.0], 20, 20, True)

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
