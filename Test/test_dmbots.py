# -*- coding: utf-8 -*-
import time

from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE

import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

driver = Driver()
driver.load("DMBOTS", mode=ONLINE,
            parameters={"CAN": {'channel_name': 'PCAN_USBBUS1',
                                'interface': 'pcan', 'baud_rate': 1000000, 'canopen': 0}})
driver.move_joints([1], [0], 150, 200, True)
time.sleep(1)
print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
driver.move_joints([1], [90], 150, 200, True)
time.sleep(1)
print("控制目标：90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# driver.move_joints([1], [0], 150, 50, True)
# time.sleep(1)
# print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# driver.move_joints([1], [-90], 150, 50, True)
# time.sleep(1)
# print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
time.sleep(1)
driver.finalize()

# driver = Driver()
# driver.load("JMCIESS", mode=ONLINE)
# driver.move_joints([1], [0], 360, 360, True)
# time.sleep(1)
# print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# driver.move_joints([1], [360], 360, 360, True)
# time.sleep(1)
# print("控制目标：360°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# driver.move_joints([1], [0], 360, 360, True)
# time.sleep(1)
# print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# driver.move_joints([1], [-360], 360, 360, True)
# time.sleep(1)
# print("控制目标：-360°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# time.sleep(1)
# driver.finalize()
