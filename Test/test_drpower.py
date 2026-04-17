# -*- coding: utf-8 -*-
import platform
import sys

sysstr = platform.system()
if sysstr != 'Windows':
    if sys.version_info > (3, 12):
        pass
    else:
        from pytransform_vax_003486 import pyarmor_runtime
        pyarmor_runtime(suffix='_vax_003486')
else:
    sys.path.append("C:/Users/sjhuang/Data/Software/Code/GitProject/0-复合机器人/CompositeServer")

import datetime
import math
import random
import time
import copy
#
# from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE
#
# driver = Driver()
# driver.load("HelenX3G", mode=ONLINE,
#             parameters={"CAN": {'channel_name': 'PCAN_USBBUS1',
#                                 'interface': 'pcan', 'baud_rate': 1000000, 'canopen': 0}})
#
# print(driver.get_joints(driver.get_joint_ids()))
# time.sleep(0.5)
# vel = 500
# acc = 800
#
# driver.move_joints([2, 3], [0.0, 0.0], vel, acc, True)
# timeout = time.monotonic() + 60 * 60 * 24
# cnt = 0
# print("测试开始：%s" % datetime.datetime.now())
# while True:
#     cnt += 1
#     if time.monotonic() > timeout:
#         print("测试结束，完成时间：%s" % datetime.datetime.now())
#         break
#
#     if cnt % 2:
#         # joints = [-160, random.uniform(-180, 180.0), random.uniform(-180, 180.0), random.uniform(-180, 180.0)]
#         joints = [random.uniform(-180, 180.0), random.uniform(-180, 180.0)]
#     else:
#         # joints = [190, random.uniform(-180, 180.0), random.uniform(-180, 180.0), random.uniform(-180, 180.0)]
#         joints = [random.uniform(-180, 180.0), random.uniform(-180, 180.0)]
#
#     rvel = random.uniform(1, vel)
#     racc = 1.5 * rvel
#     driver.move_joints([2, 3], joints, rvel, racc, True)
#     time.sleep(0.2)
#     print(joints, driver.get_joints(driver.get_joint_ids()))
#     print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
#
# driver.move_joints([1, 2, 3, 4], [0.0, 0.0, 0.0, 0.0], vel, acc, True)
# time.sleep(1)
# driver.finalize()



from OmniLibs.driver.motors.drempower.drempower import *


if __name__ == "__main__":
    tbus = can.interface.Bus(channel="PCAN_USBBUS1", interface='pcan', bitrate=1000000)
    # CAN bus notifier
    tnotifier = can.Notifier(tbus, [])

    drempower = DrempowerCAN(0x01, tbus, tnotifier)
    drempower.initialize()
    time.sleep(1)

    vel = 200 / 6
    acc = 300 / 6

    print(drempower.get_angle())
    drempower.set_angle(13, vel, acc, mode=1)
    while not drempower.position_done():
        time.sleep(0.01)

    timeout = time.monotonic() + 60 * 60 * 24
    cnt = 0
    print("测试开始：%s" % datetime.datetime.now())
    while True:
        cnt += 1
        if time.monotonic() > timeout:
            print("测试结束，完成时间：%s" % datetime.datetime.now())
            break

        if cnt % 2:
            joints = random.uniform(-180, 180.0)
        else:
            joints = random.uniform(-180, 180.0)
        rvel = random.uniform(1, vel)
        racc = 1.5 * rvel

        drempower.set_angle(joints, rvel, racc, mode=1)
        if abs(joints - drempower.get_angle()) > 5:
            while drempower.position_done():
                time.sleep(0.01)
        while not drempower.position_done():
            time.sleep(0.01)

        time.sleep(0.1)
        position = drempower.get_angle()
        # time.sleep(0.1)
        # position = drempower.get_angle()
        if abs(joints - position) > 0.2:
            raise Exception("error: %s" % position)

        time.sleep(0.2)
        print("current position: %s " % drempower.get_angle())
        print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))

    drempower.set_angle(-13, vel, acc, mode=1)
    while not drempower.position_done():
        time.sleep(0.01)

    time.sleep(5)
    drempower.shutdown()


# from OmniLibs.driver.motors.drempower.drempower import *
#
# print("[0x5F, 0x40, 0x23, 0x43, 0x64, 0x00, 0x64, 0x00] 解码：%s"
#       % DrempowerCAN.format_data([0x5F, 0x40, 0x23, 0x43, 0x64, 0x00, 0x64, 0x00], 'f s16 s16', 'decode'))
#
# data_type = PROPERTY_TYPE['dr.output_shaft.angle']
# print("[0x00, 0x00, 0x00, 0x00, 0x6B, 0xB5, 0x22, 0x43] 解码：%s"
#       % DrempowerCAN.format_data([0x00, 0x00, 0x00, 0x00, 0x6B, 0xB5, 0x22, 0x43], 'u16 u16 ' + data_type, 'decode'))

