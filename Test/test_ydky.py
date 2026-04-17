# # -*- coding: utf-8 -*-
# import platform
# sysstr = platform.system()
# if sysstr != 'Windows':
#     from pytransform_vax_003486 import pyarmor_runtime
#     pyarmor_runtime(suffix='_vax_003486')
#
# import time
# import random
# import datetime
#
# from OmniLibs.driver.driver import Driver, OFFLINE, ONLINE
#
#
# driver = Driver()
# driver.load("YDKY", mode=ONLINE, parameters={"CAN": {'channel_name': 'PCAN_USBBUS1',
#                                                       'interface': 'pcan', 'baud_rate': 1000000, 'canopen': 1}})
#
# time.sleep(1)
# print(driver.get_joints(driver.get_joint_ids()))
#
# # origin = [0.0, 280.0, 0.0]
# # driver.move_joints(driver.get_joint_ids(), origin, 10, 50, True)
#
# # driver.teaching_identify()
# # joint_ids = [1, 2, 3]
# # driver.release(joint_ids)
# # while True:
# #     value = input()
# #     if value == 'q':
# #         break
# #     elif value == 's':
# #         print(driver.get_joints(driver.get_joint_ids()))
# #     else:
# #         value = value.strip()
# #         value = float(value)
# #         print(value)
# # driver.hold(joint_ids)
#
#
# # driver.collision_identify()
# # Move Position
# # timeout = time.monotonic() + 5 * 60
# # cnt = 0
# # print("测试开始：%s" % datetime.datetime.now())
# # while True:
# #     cnt += 1
# #     if time.monotonic() > timeout:
# #         print("测试结束，完成时间：%s" % datetime.datetime.now())
# #         break
# #
# #     vel = random.uniform(10.0, 400.0)
# #     acc = vel * 1.5
# #     joints = [random.uniform(-179.0, 179.0), random.uniform(80.0, 280.0), random.uniform(-158.0, 158.0)]
# #     driver.move_joints([1, 2, 3], joints, vel, acc, True)
# #     time.sleep(1)
# #     print("测试%s次，完成时间：%s" % (cnt, datetime.datetime.now()))
# # driver.move_joints([1, 2, 3], [0.0, 0.0, 0.0], 10, 20, True)
#
# # joints = [10.0, 0.0, -40.0]
# # point, euler = driver.kinematics.forward(joints)
# # print(point.tolist(), euler.degree())
# #
# # joints = [20.0, 0.0, -40.0]
# # point, euler = driver.kinematics.forward(joints)
# # print(point.tolist(), euler.degree())
#
# # origin = [10.0, 0.0, -40.0]
# # driver.move_joints(driver.get_joint_ids(), origin, 10, 50, True)
# # point = [754.7725986454859, 3.293653980226196, 0.0]
# # euler = [0.0, 0.0, -20.0]
# # driver.movel(point, euler, 50, 80)
# # time.sleep(1)
# # print(driver.get_joints(driver.get_joint_ids()))
# #
# # point = [854.7725986454859, 3.293653980226196, 0.0]
# # euler = [0.0, 0.0, -20.0]
# # driver.movel(point, euler, 50, 80)
# # time.sleep(1)
# # print(driver.get_joints(driver.get_joint_ids()))
# #
# # point = [654.7725986454859, 3.293653980226196, 0.0]
# # euler = [0.0, 0.0, -20.0]
# # driver.movel(point, euler, 50, 80)
# # time.sleep(1)
# # print(driver.get_joints(driver.get_joint_ids()))
#
# # print(driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([1], [0], 10, 50, True)
# # print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([1], [-10], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([1], [0], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([1], [10], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([1], [0], 10, 50, True)
# # print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # time.sleep(1)
# # driver.move_joints([2], [0], 10, 50, True)
# # print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([2], [30], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([2], [50], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([2], [0], 10, 50, True)
# # print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # time.sleep(1)
# # driver.move_joints([3], [0], 10, 50, True)
# # print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([3], [-10], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([3], [0], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([3], [10], 10, 50, True)
# # print("控制目标：-90°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# # driver.move_joints([3], [0], 10, 50, True)
# # print("控制目标：0°，实际位置：%s°" % driver.get_joints(driver.get_joint_ids()))
# time.sleep(1)
# driver.finalize()


# 仪电流程测试
# {
#   "source": "Scanning_01",
#   "target": "Detection_01",
#   "consumable": 1,
#   "vel": 10,
#   "acc": 10,
#   "wait": 1,
#   "covered": 0,
#   "token": "bmVvY29ib3QjTmVvU2VydmVyI1VU"
# }
import requests

ip = "192.168.193.10"


def transfer(source, target, consumable, vel, acc, wait, covered=0):
    url = "http://%s:8300/command/transfer/" % ip
    data = {
          "source": "%s" % source,
          "target": "%s" % target,
          "consumable": consumable,
          "vel": vel,
          "acc": acc,
          "wait": wait,
          "covered": covered,
          "token": "bmVvY29ib3QjTmVvU2VydmVyI1VU"
        }
    print("接口：%s, 参数：%s" % (url, data))
    # res = requests.post(url=url, json=data)
    # print("发送的body:", res.request.body)
    # print("response返回结果：", res.text)
    # if "\"success\":false" in res.text:
    #     raise Exception(res.text)


def uncover(uncoverArea, storeLidArea, consumableID, vel, acc, wait=0):
    url = "http://%s:8300/command/uncover/" % ip
    data = {
          "uncoverArea": "%s" % uncoverArea,
          "storeLidArea": "%s" % storeLidArea,
          "consumableID": consumableID,
          "vel": vel,
          "acc": acc,
          "wait": wait,
          "token": "bmVvY29ib3QjTmVvU2VydmVyI1VU"
        }
    print("接口：%s, 参数：%s" % (url, data))
    # res = requests.post(url=url, json=data)
    # print("发送的body:", res.request.body)
    # print("response返回结果：", res.text)
    # if "\"success\":false" in res.text:
    #     raise Exception(res.text)


def cover(storeLidArea, coverArea, consumableID, vel, acc, wait=0):
    url = "http://%s:8300/command/cover/" % ip
    data = {
          "storeLidArea": "%s" % storeLidArea,
          "coverArea": "%s" % coverArea,
          "consumableID": consumableID,
          "vel": vel,
          "acc": acc,
          "wait": wait,
          "token": "bmVvY29ib3QjTmVvU2VydmVyI1VU"
        }
    print("接口：%s, 参数：%s" % (url, data))
    # res = requests.post(url=url, json=data)
    # print("发送的body:", res.request.body)
    # print("response返回结果：", res.text)
    # if "\"success\":false" in res.text:
    #     raise Exception(res.text)


def grip_control(actionType, value):
    url = "http://%s:8300/actionControl/gripControl/" % ip
    data = {
          "actionType": "%s" % actionType,
          "value": "%s" % value,
          "token": "bmVvY29ib3QjTmVvU2VydmVyI1VU"
        }
    print("接口：%s, 参数：%s" % (url, data))
    # res = requests.post(url=url, json=data)
    # print("发送的body:", res.request.body)
    # print("response返回结果：", res.text)
    # if "\"success\":false" in res.text:
    #     raise Exception(res.text)


# velocity = 100
# acceleration = 100
#
# StackNum = ["A", "B", "C", "D", "E", "F", "G"]
# cups = 16 * len(StackNum)
# detection = 1
#
# for i in range(cups + 1):
#     if i < 2:
#         stack_num = StackNum[int(i / 16)]
#         num = i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         name = "%s%s" % (stack_num, (num + 1))
#         print("转运样品%s到扫码位置%s" % (name, detection))
#         transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
#         print("旋转抓手到360°")
#         grip_control("Rotary", 3600)
#         print("旋转抓手到0°")
#         grip_control("Rotary", 0)
#         print("从扫码位置%s, 转运样品%s到检测位置%s" % (detection, name, detection))
#         transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("开盖")
#         uncover(detection_num, cap_num, 1, velocity, acceleration)
#         detection += 1
#         if detection > 2:
#             detection = 1
#         # print("送检：%s" % name)
#
#     elif i == cups:
#         llast_i = i - 2
#         llast_stack_num = StackNum[int(llast_i / 16)]
#         llast_num = llast_i % 16
#
#         last_i = i - 1
#         last_stack_num = StackNum[int(last_i / 16)]
#         last_num = last_i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         llast_name = "%s%s" % (llast_stack_num, (llast_num + 1))
#
#         print("关盖")
#         cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, llast_name, llast_name))
#         transfer(detection_num, llast_name, 1, velocity, acceleration, wait=0)
#         detection += 1
#         if detection > 2:
#             detection = 1
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         last_name = "%s%s" % (last_stack_num, (last_num + 1))
#
#         print("关盖")
#         cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
#         transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)
#     else:
#         stack_num = StackNum[int(i / 16)]
#         num = i % 16
#
#         last_i = i - 2
#         last_stack_num = StackNum[int(last_i / 16)]
#         last_num = last_i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         last_name = "%s%s" % (last_stack_num, (last_num + 1))
#
#         print("关盖")
#         cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
#         transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)
#
#         name = "%s%s" % (stack_num, (num + 1))
#         print("转运样品%s到扫码位置%s" % (name, detection))
#         transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
#         print("旋转抓手到360°")
#         grip_control("Rotary", 3600)
#         print("旋转抓手到0°")
#         grip_control("Rotary", 0)
#         print("从扫码位置%s, 转运样品%s到检测位置%s" % (detection, name, detection))
#         transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("开盖")
#         uncover(detection_num, cap_num, 1, velocity, acceleration)
#         detection += 1
#         if detection > 2:
#             detection = 1


# velocity = 100
# acceleration = 100
#
# StackNum = ["A", "B", "C", "D", "E", "F", "G"]
# cups = 16 * len(StackNum)
# detection = 1
#
# for i in range(cups + 1):
#     if i < 2:
#         stack_num = StackNum[int(i / 16)]
#         num = i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         name = "%s%s" % (stack_num, (num + 1))
#         print("转运样品%s到扫码位置%s" % (name, detection))
#         transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
#         print("旋转抓手到360°")
#         grip_control("Rotary", 3600)
#         print("旋转抓手到0°")
#         grip_control("Rotary", 0)
#         print("从扫码位置%s, 转运样品%s到检测位置%s" % (detection, name, detection))
#         transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=0)
#         # print("开盖")
#         # uncover(detection_num, cap_num, 1, velocity, acceleration)
#         detection += 1
#         if detection > 2:
#             detection = 1
#         # print("送检：%s" % name)
#
#     elif i == cups:
#         llast_i = i - 2
#         llast_stack_num = StackNum[int(llast_i / 16)]
#         llast_num = llast_i % 16
#
#         last_i = i - 1
#         last_stack_num = StackNum[int(last_i / 16)]
#         last_num = last_i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         llast_name = "%s%s" % (llast_stack_num, (llast_num + 1))
#
#         # print("关盖")
#         # cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, llast_name, llast_name))
#         transfer(detection_num, llast_name, 1, velocity, acceleration, wait=0)
#         detection += 1
#         if detection > 2:
#             detection = 1
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         last_name = "%s%s" % (last_stack_num, (last_num + 1))
#
#         # print("关盖")
#         # cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
#         transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)
#     else:
#         stack_num = StackNum[int(i / 16)]
#         num = i % 16
#
#         last_i = i - 2
#         last_stack_num = StackNum[int(last_i / 16)]
#         last_num = last_i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         last_name = "%s%s" % (last_stack_num, (last_num + 1))
#
#         # print("关盖")
#         # cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
#         transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)
#
#         name = "%s%s" % (stack_num, (num + 1))
#         print("转运样品%s到扫码位置%s" % (name, detection))
#         transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
#         print("旋转抓手到360°")
#         grip_control("Rotary", 3600)
#         print("旋转抓手到0°")
#         grip_control("Rotary", 0)
#         print("从扫码位置%s, 转运样品%s到检测位置%s" % (detection, name, detection))
#         transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=0)
#         # print("开盖")
#         # uncover(detection_num, cap_num, 1, velocity, acceleration)
#         detection += 1
#         if detection > 2:
#             detection = 1


# velocity = 100
# acceleration = 100
#
# StackNum = ["A", "B", "C", "D", "E", "F", "G"]
# cups = 16 * len(StackNum)
# detection = 1
#
# for i in range(cups + 1):
#     if i < 2:
#         stack_num = StackNum[int(i / 16)]
#         num = i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         name = "%s%s" % (stack_num, (num + 1))
#         # print("转运样品%s到扫码位置%s" % (name, detection))
#         # transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
#         # print("旋转抓手到360°")
#         # grip_control("Rotary", 3600)
#         # print("旋转抓手到0°")
#         # grip_control("Rotary", 0)
#         print("转运样品%s到检测位置%s" % (name, detection))
#         transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=0)
#         # print("开盖")
#         # uncover(detection_num, cap_num, 1, velocity, acceleration)
#         detection += 1
#         if detection > 2:
#             detection = 1
#         # print("送检：%s" % name)
#
#     elif i == cups:
#         llast_i = i - 2
#         llast_stack_num = StackNum[int(llast_i / 16)]
#         llast_num = llast_i % 16
#
#         last_i = i - 1
#         last_stack_num = StackNum[int(last_i / 16)]
#         last_num = last_i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         llast_name = "%s%s" % (llast_stack_num, (llast_num + 1))
#
#         # print("关盖")
#         # cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, llast_name, llast_name))
#         transfer(detection_num, llast_name, 1, velocity, acceleration, wait=0)
#         detection += 1
#         if detection > 2:
#             detection = 1
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         last_name = "%s%s" % (last_stack_num, (last_num + 1))
#
#         # print("关盖")
#         # cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
#         transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)
#     else:
#         stack_num = StackNum[int(i / 16)]
#         num = i % 16
#
#         last_i = i - 2
#         last_stack_num = StackNum[int(last_i / 16)]
#         last_num = last_i % 16
#
#         detection_num = "Detection_0%s" % detection
#         scanning_num = "Scanning_0%s" % detection
#         cap_num = "Cap_0%s" % detection
#
#         last_name = "%s%s" % (last_stack_num, (last_num + 1))
#
#         # print("关盖")
#         # cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
#         print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
#         transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)
#
#         name = "%s%s" % (stack_num, (num + 1))
#         # print("转运样品%s到扫码位置%s" % (name, detection))
#         # transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
#         # print("旋转抓手到360°")
#         # grip_control("Rotary", 3600)
#         # print("旋转抓手到0°")
#         # grip_control("Rotary", 0)
#         print("转运样品%s到检测位置%s" % (name, detection))
#         transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=0)
#         # print("开盖")
#         # uncover(detection_num, cap_num, 1, velocity, acceleration)
#         detection += 1
#         if detection > 2:
#             detection = 1


# 开盖不扫码
velocity = 100
acceleration = 100

StackNum = ["A", "B", "C", "D", "E", "F", "G"]
cups = 16 * len(StackNum)
detection = 1

for i in range(cups + 1):
    if i < 2:
        stack_num = StackNum[int(i / 16)]
        num = i % 16

        detection_num = "Detection_0%s" % detection
        scanning_num = "Scanning_0%s" % detection
        cap_num = "Cap_0%s" % detection

        name = "%s%s" % (stack_num, (num + 1))
        # print("转运样品%s到扫码位置%s" % (name, detection))
        # transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
        # print("旋转抓手到360°")
        # grip_control("Rotary", 3600)
        # print("旋转抓手到0°")
        # grip_control("Rotary", 0)
        print("转运样品%s到检测位置%s" % (name, detection))
        transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=1)
        print("开盖")
        uncover(detection_num, cap_num, 1, velocity, acceleration)
        detection += 1
        if detection > 2:
            detection = 1
        # print("送检：%s" % name)

    elif i == cups:
        llast_i = i - 2
        llast_stack_num = StackNum[int(llast_i / 16)]
        llast_num = llast_i % 16

        last_i = i - 1
        last_stack_num = StackNum[int(last_i / 16)]
        last_num = last_i % 16

        detection_num = "Detection_0%s" % detection
        scanning_num = "Scanning_0%s" % detection
        cap_num = "Cap_0%s" % detection

        llast_name = "%s%s" % (llast_stack_num, (llast_num + 1))

        print("关盖")
        cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
        print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, llast_name, llast_name))
        transfer(detection_num, llast_name, 1, velocity, acceleration, wait=0)
        detection += 1
        if detection > 2:
            detection = 1

        detection_num = "Detection_0%s" % detection
        scanning_num = "Scanning_0%s" % detection
        cap_num = "Cap_0%s" % detection

        last_name = "%s%s" % (last_stack_num, (last_num + 1))

        print("关盖")
        cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
        print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
        transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)
    else:
        stack_num = StackNum[int(i / 16)]
        num = i % 16

        last_i = i - 2
        last_stack_num = StackNum[int(last_i / 16)]
        last_num = last_i % 16

        detection_num = "Detection_0%s" % detection
        scanning_num = "Scanning_0%s" % detection
        cap_num = "Cap_0%s" % detection

        last_name = "%s%s" % (last_stack_num, (last_num + 1))

        print("关盖")
        cover(cap_num, detection_num, 1, velocity, acceleration, wait=1)
        print("从检测位置%s, 转运样品%s到盘位位置%s" % (detection, last_name, last_name))
        transfer(detection_num, last_name, 1, velocity, acceleration, wait=0)

        name = "%s%s" % (stack_num, (num + 1))
        # print("转运样品%s到扫码位置%s" % (name, detection))
        # transfer(name, scanning_num, 1, velocity, acceleration, wait=1)
        # print("旋转抓手到360°")
        # grip_control("Rotary", 3600)
        # print("旋转抓手到0°")
        # grip_control("Rotary", 0)
        print("转运样品%s到检测位置%s" % (name, detection))
        transfer(scanning_num, detection_num, 1, velocity, acceleration, wait=1)
        print("开盖")
        uncover(detection_num, cap_num, 1, velocity, acceleration)
        detection += 1
        if detection > 2:
            detection = 1
