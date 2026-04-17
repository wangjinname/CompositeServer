# # -*- coding: utf-8 -*-
# import platform
# sysstr = platform.system()
# if sysstr != 'Windows':
#     from pytransform_vax_003486 import pyarmor_runtime
#     pyarmor_runtime(suffix='_vax_003486')
#
# import datetime
# import math
# import random
# import time
# import copy
#
# from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE
#
# driver = Driver()
# driver.load("RS5", mode=ONLINE)
# print(driver.get_joints(driver.get_joint_ids()))
#
# origin = [0.0, 300.0, 0.0, 0.0, 0.0]
# driver.move_joints(driver.get_joint_ids(), origin, 20, 40, True)
# time.sleep(0.5)
#
# joints = [0.0, 300.0, 20.855663742761966, 40.73729923380153, -68.18197762056796]
# # joints = [0.0, 400.0, 0.0, 30.73729923380153, 0.0]
# point, euler = driver.kinematics.forward(joints)
#
# point_target = copy.deepcopy(point)
# point_euler = copy.deepcopy(euler)
# point_target.x = point_target.x + 300
#
# point_target1 = copy.deepcopy(point_target)
# point_euler1 = copy.deepcopy(euler)
# point_target1.y = point_target1.y + 50
#
# point_target2 = copy.deepcopy(point_target1)
# point_euler2 = copy.deepcopy(euler)
# point_target2.x = point_target2.x - 300
#
# timeout = time.monotonic() + 1
# cnt = 0
# print("测试开始：%s" % datetime.datetime.now())
# while True:
#     cnt += 1
#     if time.monotonic() > timeout:
#         print("测试结束，完成时间：%s" % datetime.datetime.now())
#         break
#
#     print(driver.get_joints(driver.get_joint_ids()))
#     driver.movej(driver.get_joint_ids(), joints, 10.0, 5.0)
#     print(driver.get_joints(driver.get_joint_ids()))
#     p, e = driver.get_endpos()
#     print(p.tolist(), e.degree())
#     time.sleep(0.5)
#
#     driver.movel(point_target, point_euler, 60.0, 60.0)
#     print(driver.get_joints(driver.get_joint_ids()))
#     p, e = driver.get_endpos()
#     print(p.tolist(), e.degree())
#     time.sleep(0.5)
#
#     driver.movel(point_target1, point_euler1, 60.0, 60.0)
#     print(driver.get_joints(driver.get_joint_ids()))
#     p, e = driver.get_endpos()
#     print(p.tolist(), e.degree())
#     time.sleep(0.5)
#
#     driver.movel(point_target2, point_euler2, 60.0, 60.0)
#     print(driver.get_joints(driver.get_joint_ids()))
#     p, e = driver.get_endpos()
#     print(p.tolist(), e.degree())
#     time.sleep(0.5)
#
#     driver.movel(point, point_euler, 60.0, 60.0)
#     print(driver.get_joints(driver.get_joint_ids()))
#     p, e = driver.get_endpos()
#     print(p.tolist(), e.degree())
#     time.sleep(0.5)
#
#     driver.movej(driver.get_joint_ids(), origin, 40.0, 60.0)
#     print(driver.get_joints(driver.get_joint_ids()))
#     p, e = driver.get_endpos()
#     print(p.tolist(), e.degree())
#     time.sleep(0.5)
#
#     print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
#
# driver.move_joints([1, 2, 3, 4, 5], [0.0, 100.0, 0.0, 0.0, 0.0], 40, 80, True)
#
# print(driver.get_joints(driver.get_joint_ids()))
# time.sleep(1)
# driver.finalize()

# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import time

from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE

driver = Driver()
driver.load("RS5", mode=ONLINE)
print(driver.get_joints(driver.get_joint_ids()))

origin = [-14.260940551757812, 350.23, 3.7195587158203125, -42.35504150390625, 56.00349426269531]
point = [313.53443881470605, 119.22206443465726, 420.73]
euler = [0.0, 0.0, 3.1070709228515394]

time.sleep(1)
print("轨迹开始！")
driver.move_robot_j(5, 100, 30, 60)
print("轨迹结束！")
time.sleep(5)
print("轨迹开始！")
driver.move_robot_j(5, 56.00349426269531, 30, 60)
print("轨迹结束！")

time.sleep(1)
driver.finalize()



































