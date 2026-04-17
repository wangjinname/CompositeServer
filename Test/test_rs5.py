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
import copy

from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE

driver = Driver()
driver.load("RS5", mode=OFFLINE)
print(driver.get_joint_ids())

time.sleep(1)
print(driver.get_joints(driver.get_joint_ids()))
# origin = [0.0, 0.0, 30.0, -30.0, 0.0]
# driver.move_joints(driver.get_joint_ids(), origin, 20, 40, True)
# time.sleep(0.5)


origin = [0.0, 0.0, 0.0, -41.314086914062486, -2.9993896484374614]
point, euler = driver.kinematics.forward(origin)
print("原始坐标", point.tolist(), euler.degree())
point, euler = driver.kinematics.get_edge_point(origin, 'rz-')
print("边缘坐标", point.tolist(), euler.degree())
print("边缘坐标逆解", driver.kinematics.inverse(point, euler, origin))

# point, euler = driver.kinematics.forward(origin)
# print(point.tolist(), euler.degree())
# print(driver.kinematics.inverse([445.69044379643174, 118.46968589090395, 70.5], [0.0, 0.0, 90.61317443847655], origin))




# point_target = copy.deepcopy(point)
# point_euler = copy.deepcopy(euler)
# point_target.x += 300
#
# driver.movel(point_target, point_euler, 60.0, 60.0)
# time.sleep(1)
# driver.movel(point, euler, 60.0, 60.0)

# # Release & Hold
# time.sleep(1)
# # driver.collision_identify()
# # driver.teaching_identify()
# time.sleep(1)
# driver.release([1, 2, 3, 4, 5])
# while True:
#     value = input()
#     if value == 'q':
#         break
#     else:
#         value = value.strip()
#         value = float(value)
#         driver.set_current([[1, 2, 3, 4, 5]], [value])
# driver.hold([[1, 2, 3, 4, 5]])
# driver.move_joints([3], [45.0], 20, 20, True)
# print(driver.get_event_status(), driver.get_joints(driver.get_joint_ids()))
# driver.move_joints([3], [0.0], 20, 20, True)
# print(driver.get_event_status(), driver.get_joints(driver.get_joint_ids()))

time.sleep(1)
driver.finalize()
