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

# [KINEMATICS]
# model   = wswww
# type    = FREE
#
# [BASEOFFSET]
# offset  = {"x": 0.0, "y": 0.0, "z": 0.0, "roll": 0.0, "pitch": 0.0, "yaw": 0.0}
#
# [LINK]
# count = 5
# # modified DH model (MDH)
# link0 = {'alpha': 0.0, 'a': 0.0, 'd': 60.0, 'theta': 0.0}
# link1 = {'alpha': 0.0, 'a': 0.0, 'd': 30.0, 'theta': 0.0}
# link2 = {'alpha': 0.0, 'a': 0.0, 'd': -15.0, 'theta': 0.0}
# link3 = {'alpha': 0.0, 'a': 10.0, 'd': -15.0, 'theta': 0.0}
# link4 = {'alpha': 0.0, 'a': 230.0, 'd': -15.0, 'theta': 180.0}
# link5 = {'alpha': 0.0, 'a': 220.0, 'd': 0.0, 'theta': 180.0}
#
# [EXTENSIONS]
# state_light = {"id": 1, "port": "/dev/ttyLight", "baudrate": 115200, "bytesize": 8, "parity": "N", "stopbits": 1, "timeout": 3}



# driver = Driver()
# driver.load("ROTATE", mode=ONLINE, parameters={'LeadShineL6P485': {'port': 'COM29',
#                                                                    'baudrate': 38400,
#                                                                    'bytesize': 8,
#                                                                    'parity': 'N',
#                                                                    'stopbits': 2,
#                                                                    'timeout': 3}})
# print(driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([1], [0], 30, 5, True)
# time.sleep(1)
# driver.finalize()

# import matplotlib as mpl
# from mpl_toolkits.mplot3d import Axes3D
# import numpy as np
# import matplotlib.pyplot as plt
# mpl.use('TkAgg')
#
# mpl.rcParams['legend.fontsize'] = 10
# fig = plt.figure()
# ax = fig.add_subplot(projection='3d')
# theta = np.linspace(-4 * np.pi, 4 * np.pi, 100)
# z = np.linspace(-2, 2, 100)
# r = z ** 2 + 1
# x = r * np.sin(theta)
# y = r * np.cos(theta)
# ax.plot(x, y, z, label='parametric curve')
# ax.legend()
# plt.show()

driver = Driver()
driver.load("RS5", mode=ONLINE)

# testA_Base = [-0.01227184630308513, 2.583261825876807, 4.7936899621426287e-05, 0.0, 0.026449184366121953]
# testA_Prepare = [-0.011792477306870866, 2.562701847288314, -1.1267688098265303, 1.1059641953908312, 0.026209499868014824]
# testA_On = [-0.011636682383101232, 1.9028103104017777, -1.1268407151759623, 1.1057964162421563, 0.02611362606877197]
#


#
# print(Base, Prepare, On, Prepare, Base)
#
# # points = [Base, Prepare, On, Prepare, Base]
# # driver.move_j([1, 2, 3, 4, 5], points, 10, 60)
#
# driver.move_joints([1, 2, 3, 4, 5], Prepare, 60, 60, True)
#
# point, euler = driver.kinematics.forward([0.0, 0.0, 0.0, 0.0, 0.0])
# print(point.tolist(), euler.degree())


print(driver.get_joints(driver.get_joint_ids()))
# # origin = [34.64715576171875, 170.595703125, 350.0449676513672, 58.986480712890625]
# testA_Base = [-0.01227184630308513, 2.583261825876807, 4.7936899621426287e-05, 0.0, 0.026449184366121953]
# testA_Prepare = [0.111792477306870866, 2.562701847288314, -1.1267688098265303, 1.1059641953908312, 0.026209499868014824]
# testA_On = [-0.111636682383101232, 1.9028103104017777, -1.1268407151759623, 1.1057964162421563, 0.02611362606877197]
#
# Base = [0.0, 248.01, 0.00274658203125, 0.0, 0.0]
# Prepare = [0.0, 146.832, -64.55909729003906, 63.36708068847656, -64.55909729003906]
# On = [0.0, 109.023, -64.56321716308594, 63.357467651367195, -64.55909729003906]

# Base = [0.0, 248.01, 0.0, 0.0, 0.0]
# Prepare = [0.0, 146.832, 0.0, 0.0, 0.0]
# On = [0.0, 109.023, 0.0, 0.0, 0.0]

# for i in range(100):
#     driver.move_joints([1, 2, 3, 4, 5], [math.degrees(joint) for joint in testA_Base], 10, 10, True)
#     print(driver.get_joints(driver.get_joint_ids()))
#     driver.move_joints([1, 2, 3, 4, 5], [math.degrees(joint) for joint in testA_Prepare], 10, 10, True)
#     print(driver.get_joints(driver.get_joint_ids()))
#     driver.move_joints([1, 2, 3, 4, 5], [math.degrees(joint) for joint in testA_On], 10, 10, True)
#     print(driver.get_joints(driver.get_joint_ids()))
#     driver.move_joints([1, 2, 3, 4, 5], [math.degrees(joint) for joint in testA_Prepare], 10, 10, True)
#     print(driver.get_joints(driver.get_joint_ids()))
#     driver.move_joints([1, 2, 3, 4, 5], [math.degrees(joint) for joint in testA_Base], 10, 10, True)
#     print(driver.get_joints(driver.get_joint_ids()))

# driver.enable_collision("rs5")
# driver.set_event_callback(callback)
# vel = 20
# acc = 30
# for i in range(3):
#     try:
#         driver.move_joints([1, 2, 3, 4, 5], Base, vel, acc, True)
#         print(driver.get_joints(driver.get_joint_ids()))
#         driver.move_joints([1, 2, 3, 4, 5], Prepare, vel, acc, True)
#         print(driver.get_joints(driver.get_joint_ids()))
#         driver.move_joints([1, 2, 3, 4, 5], On, vel, acc, True)
#         print(driver.get_joints(driver.get_joint_ids()))
#         driver.move_joints([1, 2, 3, 4, 5], Prepare, vel, acc, True)
#         print(driver.get_joints(driver.get_joint_ids()))
#         driver.move_joints([1, 2, 3, 4, 5], Base, vel, acc, True)
#         print(driver.get_joints(driver.get_joint_ids()))
#     except Exception as err:
#         print(repr(err))
#         msg = input()
#         if msg == "exit":
#             break
#         if msg == "recover":
#             driver.recover()
#             time.sleep(1)
# driver.disable_collision()



# region 解算测试
# driver.kinematics.set_handtype('l')
# for i in range(1000):
#     joint = [10.0, -10.0, 179.8, -179.8]
#     point, euler = driver.kinematics.forward(joint)
#     print(point.tolist(), euler.degree())
#
#     joint = driver.kinematics.inverse(point, euler, joint)
#     print(joint)
# endregion


# vel = 80
# acc = 40
#
# vel_slide = 80
# acc_slide = 40
#
# offset = 25
# offset1 = 55

# driver.load_EOAT('JodellEPGCAN')
# driver.emit_EOAT_signal("initialize", args={})
# while True:
#     gripper_status = driver.emit_EOAT_signal("get_gripper_initialize_status", args={})
#     print(gripper_status)
#     if gripper_status & 0x01 == 0x01 and gripper_status & 0x30 == 0x30:
#         break
#     time.sleep(0.01)
#
# for i in range(1000):
#     driver.emit_EOAT_signal("set_gripper_position", args={"position": 255})
#     time.sleep(0.05)
#     while True:
#         status = driver.emit_EOAT_signal("get_gripper_status", args={})
#         if status != 0x00:
#             break
#         time.sleep(0.01)
#
#     driver.emit_EOAT_signal("set_gripper_position", args={"position": 0})
#     time.sleep(0.05)
#     while True:
#         status = driver.emit_EOAT_signal("get_gripper_status", args={})
#         if status != 0x00:
#             break
#         time.sleep(0.01)
#
#     driver.emit_EOAT_signal("set_gripper_position", args={"position": 255})
#     time.sleep(0.05)
#     while True:
#         status = driver.emit_EOAT_signal("get_gripper_status", args={})
#         if status != 0x00:
#             break
#         time.sleep(0.01)


# driver.load_EOAT('SIGCAN')
# driver.emit_EOAT_signal("initialize", args={})
# while True:
#     gripper_status = driver.emit_EOAT_signal("get_gripper_initialize_status", args={})
#     print(gripper_status)
#     if gripper_status == 0x01:
#         break
#     time.sleep(0.1)
#
# driver.emit_EOAT_signal("set_gripper_force", args={"force": 1})
# time.sleep(1)
#
# timeout = time.monotonic() + 72 * 60 * 60
# cnt = 0
# print("测试开始：%s" % datetime.datetime.now())
# testing = True
# while testing:
#     try:
#         vel = random.uniform(30.0, 50.0)
#         acc = vel * 1.5
#         joints = [350, random.uniform(-10.0, 10.0), random.uniform(-10.0, 10.0), 0.0]
#         joints[3] = -(joints[1] + joints[2])
#         driver.move_joints([1, 2, 3, 4], joints, vel, acc, True)
#
#         driver.emit_EOAT_signal("set_gripper_position", args={"position": 100})
#         time.sleep(0.05)
#         while True:
#             status = driver.emit_EOAT_signal("get_gripper_status", args={})
#             if status == 0x03:
#                 break
#             if status == 0x01:
#                 raise Exception("Open catched")
#             if status == 0x02:
#                 raise Exception("Close catched")
#             time.sleep(0.01)
#         # time.sleep(5)
#
#         vel = random.uniform(30.0, 50.0)
#         acc = vel * 1.5
#         joints = [350, random.uniform(-10.0, 10.0), random.uniform(-10.0, 10.0), 0.0]
#         joints[3] = -(joints[1] + joints[2])
#         driver.move_joints([1, 2, 3, 4], joints, vel, acc, True)
#         driver.emit_EOAT_signal("set_gripper_position", args={"position": 0})
#         time.sleep(0.05)
#         while True:
#             status = driver.emit_EOAT_signal("get_gripper_status", args={})
#             if status == 0x03:
#                 break
#             if status == 0x01:
#                 raise Exception("Open catched")
#             if status == 0x02:
#                 raise Exception("Close catched")
#             time.sleep(0.01)
#         # time.sleep(5)
#
#         vel = random.uniform(30.0, 50.0)
#         acc = vel * 1.5
#         joints = [350, random.uniform(-10.0, 10.0), random.uniform(-10.0, 10.0), 0.0]
#         joints[3] = -(joints[1] + joints[2])
#         driver.move_joints([1, 2, 3, 4], joints, vel, acc, True)
#         driver.emit_EOAT_signal("set_gripper_position", args={"position": 50})
#         time.sleep(0.05)
#         while True:
#             status = driver.emit_EOAT_signal("get_gripper_status", args={})
#             if status == 0x03:
#                 break
#             if status == 0x01:
#                 raise Exception("Open catched")
#             if status == 0x02:
#                 raise Exception("Close catched")
#             time.sleep(0.01)
#         # time.sleep(5)
#         print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
#         cnt += 1
#         if time.monotonic() > timeout:
#             print("测试结束，完成时间：%s" % datetime.datetime.now())
#             break
#     except Exception as e:
#         if "catched" in str(e):
#             print(str(e))
#             while True:
#                 msg = input()
#                 if msg == "e":
#                     testing = False
#                     break
#                 if msg == "r":
#                     break
#                 if msg == "s":
#                     print(driver.emit_EOAT_signal("get_gripper_status", args={}))
# time.sleep(1)

#
# for i in range(1000):
#     driver.emit_EOAT_signal("set_gripper_position", args={"position": 100})
#     time.sleep(0.05)
#     while True:
#         status = driver.emit_EOAT_signal("get_gripper_status", args={})
#         if status == 0x03:
#             break
#         time.sleep(0.01)
#
#     driver.emit_EOAT_signal("set_gripper_position", args={"position": 0})
#     time.sleep(0.05)
#     while True:
#         status = driver.emit_EOAT_signal("get_gripper_status", args={})
#         if status == 0x03:
#             break
#         time.sleep(0.01)
#
#     driver.emit_EOAT_signal("set_gripper_position", args={"position": 100})
#     time.sleep(0.05)
#     while True:
#         status = driver.emit_EOAT_signal("get_gripper_status", args={})
#         if status == 0x03:
#             break
#         time.sleep(0.01)


# driver.move_joints([1, 2, 3, 4, 5], [0.0, origin[0] - 0, origin[1] - 0, origin[2] - 0, origin[3] - 0], 60, 60, True)
# driver.move_joints([1, 2], [34.396820068359375 + 0, 0], 120, 120, True)
# driver.move_joints([1, 2], [34.396820068359375 + 10, 60.0], 120, 120, True)
# driver.move_joints([1, 2], [34.396820068359375 + 0, 0.0], 120, 120, True)
# driver.move_joints([1, 2], [34.396820068359375 - 10, 60.0], 120, 120, True)
# driver.move_joints([1, 2], [34.396820068359375 + 0, 0], 120, 120, True)
#
#
# # driver.move_joints([2], [116.39259338378906], 30, 30, True)
# # driver.move_joints([2], [116.39259338378906 - 20], 30, 30, True)
# # driver.move_joints([2], [116.39259338378906], 30, 30, True)
#
# Move Position
# timeout = time.monotonic() + 5 * 60
# cnt = 0
# print("测试开始：%s" % datetime.datetime.now())
# while True:
#     cnt += 1
#     if time.monotonic() > timeout:
#         print("测试结束，完成时间：%s" % datetime.datetime.now())
#         break
#
#     vel = random.uniform(10.0, 400.0)
#     acc = vel * 1.5
#     joints = [random.uniform(-179.0, 179.0), random.uniform(150.0, 400.0),
#               random.uniform(-60.0, 60.0), random.uniform(-70.0, 70.0), 0.0]
#     joints[4] = -(joints[2] + joints[3])
#     driver.move_joints([1, 2, 3, 4, 5], joints, vel, acc, True)
#     time.sleep(1)
#     print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
# driver.move_joints([1, 2, 3, 4, 5], [0.0, 50.0, 0.0, 0.0, 0.0], 10, 20, True)

# driver.move_joints([2], [40.0], 10, 20, True)

# # Move Velocity
# driver.move_velocity([1], -40, 40)
# time.sleep(10)
# driver.move_velocity([1], 0, 40)
#
# # Release & Hold
# time.sleep(1)
# driver.collision_identify()
# driver.teaching_identify()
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
# driver.calibrate([2])
time.sleep(1)
print(driver.get_joints(driver.get_joint_ids()))
driver.finalize()


# driver = Driver()
# driver.load("PALRobot", mode=OFFLINE, parameters={'Technosoft': {'channel_name': '/dev/pcanusb32',
#                                                                 'channel_type': 'PEAK_SYS_PCAN_USB',
#                                                                 'protocol': 'TMLCAN',
#                                                                 'host_id': 10,
#                                                                 'baud_rate': 500000},
#                                                  'LeadShine485': {'port': 'COM26',
#                                                                   'baudrate': 115200,
#                                                                   'bytesize': 8,
#                                                                   'parity': 'N',
#                                                                   'stopbits': 1,
#                                                                   'timeout': 3},
#                                                  'ZeroErr': {'channel_name': 'PCAN_USBBUS1',
#                                                              'bus_type': 'pcan',
#                                                              'baud_rate': 1000000}})
#
# # region release测试
# print("加载完毕")
# time.sleep(10)
# print(driver.get_joints(driver.get_joint_ids()))
# driver.release([2])
# print("Release")
# time.sleep(40)
# driver.hold([2])
# print("Hold")
# print(driver.get_joints(driver.get_joint_ids()))
# driver.finalize()
# # endregion
#
# # region 抓手测试
# # driver.load_EOAT('DH485')
# # driver.emit_EOAT_signal("initialize", args={"mode": 0x01})
# # while True:
# #     gripper_status = driver.emit_EOAT_signal("get_gripper_initialize_status", args={})
# #     rotary_status = driver.emit_EOAT_signal("get_rotary_initialize_status", args={})
# #     if gripper_status == 0x01 and rotary_status == 0x01:
# #         break
# #     time.sleep(0.1)
# #
# # driver.emit_EOAT_signal("set_rotary_position", args={"position": 3600})
# # time.sleep(0.1)
# # while True:
# #     status = driver.emit_EOAT_signal("get_rotary_status", args={})
# #     if status != 0x00:
# #         break
# #
# # print(driver.emit_EOAT_signal("get_rotary_position", args={}))
# #
# # driver.emit_EOAT_signal("set_rotary_position", args={"position": -3600})
# # time.sleep(0.1)
# # while True:
# #     status = driver.emit_EOAT_signal("get_rotary_status", args={})
# #     if status != 0x00:
# #         break
# #
# # print(driver.emit_EOAT_signal("get_rotary_position", args={}))
# #
# # driver.unload_EOAT()
# # endregion
#

# driver.stop()
# # region 解算测试
# point, euler = driver.kinematics.forward([11.0, -21.0, 12.0])
# print(point.tolist(), euler.degree())
# joint = driver.kinematics.inverse(point, euler, [0.0, 0.0, 0.0])
# print(joint)
# endregion
#
# # region 末端运动测试
# # driver.calibrate([3])
# # driver.calibrate([2])
# # driver.calibrate([1])
# # print(driver.get_joints([2]))
# # for i in range(10):
# #     print("输入坐标：")
# #     coor = input()
# #     coor = eval(coor)
# #     print("运动到坐标：%s" % coor)
# #     driver.move_endpos(coor, [0.0, 0.0, 0.0], 80, 10, True)
# #     print("运动完成")
# # endregion
#
# # region 运动测试
# # for i in range(10):
# #     driver.move_joints([1, 2, 3], [500, -300, 100], 280, 10, True)
# #     driver.move_joints([1, 2, 3], [0, -200, 0], 280, 10, True)
# #     driver.move_joints([1, 2, 3], [500, -300, 100], 280, 10, True)
# #     driver.move_joints([1, 2, 3], [0, -200, 0], 280, 10, True)
#
# # driver.calibrate([3])
# # driver.calibrate([2])
# # driver.calibrate([1])
# # driver.move_joints([1, 2, 3], [0.0, -150, 100], 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([1, 2, 3], [100.0, -150, 100], 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([1, 2, 3], [300.0, -150, 100], 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([1, 2, 3], [0.0, -150, 100], 250, 10, True)
# # driver.move_joints([1, 2, 3], [600.0, -150, 100], 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # endregion
#
# # region 运动演示
# driver.calibrate([3])
# driver.calibrate([2])
# driver.calibrate([1])
#
# # driver.load_EOAT('DH485')
# # driver.emit_EOAT_signal("initialize", args={"mode": 0x01})
# # while True:
# #     gripper_status = driver.emit_EOAT_signal("get_gripper_initialize_status", args={})
# #     rotary_status = driver.emit_EOAT_signal("get_rotary_initialize_status", args={})
# #     if gripper_status == 0x01 and rotary_status == 0x01:
# #         break
# #     time.sleep(0.1)
#
# driver.move_joints([1, 2, 3], [0.0, -150, 50], 100, 10, True)
#
# driver.move_joints([3], 150, 100, 10, False)
# # driver.emit_EOAT_signal("set_rotary_position", args={"position": 720})
# # time.sleep(0.1)
# # while True:
# #     status = driver.emit_EOAT_signal("get_rotary_status", args={})
# #     if status != 0x00:
# #         break
# driver.wait_for_joints([3])
# driver.move_joints([3], 50, 100, 10, True)
#
# driver.move_joints([1, 2, 3], [300.0, -150, 50], 100, 10, True)
# driver.move_joints([3], 150, 100, 10, True)
# driver.move_joints([3], 50, 100, 10, False)
# # driver.emit_EOAT_signal("set_rotary_position", args={"position": 0})
# # time.sleep(0.1)
# # while True:
# #     status = driver.emit_EOAT_signal("get_rotary_status", args={})
# #     if status != 0x00:
# #         break
# driver.wait_for_joints([3])
#
# driver.unload_EOAT()
#
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([1, 2, 3], [100.0, -150, 100], 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([1, 2, 3], [300.0, -150, 100], 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([1, 2, 3], [0.0, -150, 100], 250, 10, True)
# # driver.move_joints([1, 2, 3], [600.0, -150, 100], 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # driver.move_joints([2], -200, 250, 10, True)
# # driver.move_joints([3], 150, 200, 60, True)
# # driver.move_joints([3], 100, 200, 60, True)
# # endregion
#
# driver.finalize()

# driver = Driver()
# driver.load("STACK", mode=ONLINE)
# # driver.move_joints([1], 20, 60, 60, True)
# # driver.calibrate([3])
# # driver.calibrate([1])
# # driver.calibrate([2])
# # driver.calibrate([4])
# print(driver.get_joints([1]))
#
# for i in range(50):
#     print(driver.get_input([1, 2, 3, 4]))
#     time.sleep(1)
#
# driver.finalize()


# [0.0, 150, -100]
# [300.0, 200, 0]


# if self.__mode == ONLINE:
#     if version not in self.__connections.keys():
#         bustype = self.__parameters[version]['bus_type']
#         channel = self.__parameters[version]['channel_name']
#         bitrate = self.__parameters[version]['baud_rate']
#         connection = canopen.Network()
#         connection.connect(bustype=bustype, channel=channel, bitrate=bitrate)
#         connection.check()
#         time.sleep(0.5)
#         self.__connections[version] = connection
# else:
#     self.__connections[version] = None
# # ZeroErr Custom

















