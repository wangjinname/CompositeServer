# -*- coding: utf-8 -*-
import time

from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE

import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

driver = Driver()
driver.load("NiMotionCAN", mode=ONLINE)

driver.move_joints([1], [0], 30, 60, True)
print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
driver.move_joints([1], [-90], 30, 60, True)
print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
driver.move_joints([1], [0], 30, 60, True)
print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
driver.move_joints([1], [90], 30, 60, True)
print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
driver.move_joints([1], [0], 30, 60, True)
print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# driver.move_robot_j([1], [0], 10, 100)
# print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
driver.move_robot_j(1, 90, 20, 100)
print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
time.sleep(1)
driver.finalize()
