# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

import time
import os
import canopen
from OmniLibs.driver.motors.zeroerr.profile_zeroerr import *

can_network = canopen.Network()
can_network.connect(bustype='pcan', channel='PCAN_USBBUS1', bitrate=1000000)
can_network.check()

# # This will attempt to read an SDO from nodes 1 - 127
# can_network.scanner.search()
# # We may need to wait a short while here to allow all nodes to respond
# time.sleep(0.05)
# for node_id in can_network.scanner.nodes:
#     print("Found node %d!" % node_id)
#
node = BaseNodeZeroErr(0x0A, os.path.abspath(os.path.join("../OmniLibs",
                                                          "driver",
                                                          "motors",
                                                          "zeroerr",
                                                          "ZeroErr Driver_V1.5.eds")))
can_network.add_node(node)
for obj in node.object_dictionary.values():
    print('0x%X: %s' % (obj.index, obj.name))
    if isinstance(obj, canopen.objectdictionary.Record):
        for subobj in obj.values():
            print('  %d: %s' % (subobj.subindex, subobj.name))

node.nmt.state = 'RESET COMMUNICATION'
node.nmt.wait_for_bootup(15)
node.nmt.state = 'OPERATIONAL'

print('Node Status 1) = {0}'.format(node.nmt.state))

# Iterate over arrays or records
error_log = node.sdo[0x1003]
for error in error_log.values():
    print("Error {0} was found in the log".format(error.raw))

print('Node Status 2) = {0}'.format(node.state))

# node.sdo[0x1006].raw = 1
# node.sdo[0x100c].raw = 100
# node.sdo[0x100d].raw = 3
# node.sdo[0x1014].raw = 163
# node.sdo[0x1003][0].raw = 0

node.load_configuration()

# # Read PDO configuration from node
# node.tpdo.read()
# # Re-map TxPDO1
# node.tpdo[1].clear()
# (index, subindex) = ODZeroErr.OD_STATUS_WORD
# node.tpdo[1].add_variable(index)
# node.tpdo[1].trans_type = 1
# node.tpdo[1].event_timer = 0
# node.tpdo[1].enabled = True
# # Save new PDO configuration to node
# node.tpdo.save()
#
# node.rpdo.read()
# (index, subindex) = ODZeroErr.OD_CONTROL_WORD
# node.rpdo[1].add_variable(index)
# node.rpdo[1].trans_type = 0xFF
# node.rpdo[1].event_timer = 0
# node.rpdo[1].enabled = True
# # Save new PDO configuration to node
# node.rpdo.save()

# Transmit SYNC every 100 ms
can_network.sync.start(0.1)
node.setup_ZeroErr_state_machine()
print('Node Status 4) = {0}'.format(node.state))
time.sleep(0.5)

# print(node.sdo[0x603F].raw)


node.sdo['Controlword'].raw = StateZeroErr.CW_OPERATION_ENABLED | StateZeroErr.CW_PP_NEW_SET_POINT

# node.rpdo.read()
# node.rpdo[1]['Controlword'].raw = 0x80
# node.rpdo[1].transmit()
# node.rpdo[1]['Controlword'].raw = 0x81
# node.rpdo[1].transmit()

# PP Mode
# print('Node booted up')
#
# print('Node Status {0}'.format(node.state))
# if node.state == "FAULT":
#     node.reset_from_fault()
#     print('Node Status {0}'.format(node.state))
#
# node.state = 'SWITCH ON DISABLED'
# print('Node Status {0}'.format(node.state))
# time.sleep(1)
# node.state = 'OPERATION ENABLED'
# print('Node Status {0}'.format(node.state))
# print('Node Status 1) = {0}'.format(node.nmt.state))
# print(node.sdo['Statusword'].raw)
#
# node.sdo['Target Position'].raw = node.sdo['Position actual value'].raw
# node.op_mode = 'PROFILED POSITION'
# node.sdo['Target Position'].raw = 0
# node.sdo['Profile velocity'].raw = 55660
# node.sdo['Profile acceleration'].raw = 55660
# node.sdo['Profile deceleration'].raw = 55660
#
# print('Motion Start')
# node.controlword = \
#     StateZeroErr.CW_OPERATION_ENABLED \
#     | StateZeroErr.CW_PP_NEW_SET_POINT \
#     | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
# while True:
#     (mask, bits) = StateZeroErr.SW_MASK['TARGET VALUE ACKNOWLEDGE']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.05)
# time.sleep(0.5)
# node.controlword = \
#     StateZeroErr.CW_OPERATION_ENABLED \
#     | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
# while True:
#     print(node.statusword)
#     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.05)
# node.controlword = StateZeroErr.CW_OPERATION_ENABLED
#
# # time.sleep(3)
# # print(node.statusword)
# # print('Node Status {0}'.format(node.state))
# # node.state = 'QUICK STOP ACTIVE'
# # print('Node Status {0}'.format(node.state))
# # print(node.statusword)
# # time.sleep(1)
# # print(node.statusword)
# # node.state = 'OPERATION ENABLED'
# # print('Node Status {0}'.format(node.state))
# # print(node.statusword)
#
# node.sdo['Target Position'].raw = 400000
# node.sdo['Profile velocity'].raw = 55660
# node.sdo['Profile acceleration'].raw = 55660
# node.sdo['Profile deceleration'].raw = 55660
#
# print(node.sdo['Statusword'].raw)
# print('Motion Start')
# node.controlword = \
#     StateZeroErr.CW_OPERATION_ENABLED \
#     | StateZeroErr.CW_PP_NEW_SET_POINT \
#     | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
# while True:
#     (mask, bits) = StateZeroErr.SW_MASK['TARGET VALUE ACKNOWLEDGE']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.05)
# time.sleep(0.5)
# node.controlword = \
#     StateZeroErr.CW_OPERATION_ENABLED \
#     | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
# while True:
#     print(node.statusword)
#     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.01)
#
# node.controlword = StateZeroErr.CW_OPERATION_ENABLED


# PV Mode
# print('Node booted up')
#
# print('Node Status {0}'.format(node.state))
# if node.state == "FAULT":
#     node.reset_from_fault()
#     print('Node Status {0}'.format(node.state))
#
# node.state = 'SWITCH ON DISABLED'
# print('Node Status {0}'.format(node.state))
# time.sleep(1)
#
# node.op_mode = 'PROFILED VELOCITY'
# node.sdo['Target velocity'].raw = 0
# node.sdo['Profile acceleration'].raw = 55660
# node.sdo['Profile deceleration'].raw = 55660
#
# node.state = 'OPERATION ENABLED'
# print('Node Status {0}'.format(node.state))
# print('Node Status 1) = {0}'.format(node.nmt.state))
# print(node.sdo['Statusword'].raw)
#
# print('Motion Start')
# node.sdo['Target velocity'].raw = 55660
# node.sdo['Profile acceleration'].raw = 55660
# node.sdo['Profile deceleration'].raw = 55660
# while True:
#     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.5)
# print(node.sdo['Statusword'].raw)
# time.sleep(6)
# print(node.sdo['Statusword'].raw)
#
# print('Node Status {0}'.format(node.state))
# node.state = 'QUICK STOP ACTIVE'
# print('Node Status {0}'.format(node.state))
# print(node.statusword)
# time.sleep(1)
# print(node.statusword)
# node.sdo['Target velocity'].raw = 0
# node.state = 'OPERATION ENABLED'
# print('Node Status {0}'.format(node.state))
# print(node.statusword)
#
# print('Motion Start')
# node.sdo['Target velocity'].raw = 55660
# node.sdo['Profile acceleration'].raw = 55660
# node.sdo['Profile deceleration'].raw = 55660
# while True:
#     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.5)
# time.sleep(6)
#
# print('Motion Start')
# node.sdo['Target velocity'].raw = 0
# node.sdo['Profile acceleration'].raw = 55660
# node.sdo['Profile deceleration'].raw = 55660
# time.sleep(1)
# while True:
#     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.5)


# PT Mode
# print('Node booted up')
#
# print('Node Status {0}'.format(node.state))
# if node.state == "FAULT":
#     node.reset_from_fault()
#     print('Node Status {0}'.format(node.state))
#
# node.state = 'SWITCH ON DISABLED'
# print('Node Status {0}'.format(node.state))
# time.sleep(1)
#
# node.op_mode = 'PROFILED TORQUE'
# node.sdo['Target torque'].raw = 0
#
# node.state = 'OPERATION ENABLED'
# print('Node Status {0}'.format(node.state))
# print('Node Status 1) = {0}'.format(node.nmt.state))
# print(node.sdo['Statusword'].raw)

# print('Motion Start')
# node.sdo['Target torque'].raw = 120
# while True:
#     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.5)
# print(node.sdo['Statusword'].raw)
# time.sleep(10)
# print(node.sdo['Statusword'].raw)
#
# print('Node Status {0}'.format(node.state))
# node.state = 'QUICK STOP ACTIVE'
# print('Node Status {0}'.format(node.state))
# print(node.statusword)
# time.sleep(1)
# print(node.statusword)
#
# node.state = 'SWITCH ON DISABLED'
# print('Node Status {0}'.format(node.state))
# time.sleep(1)
# node.state = 'OPERATION ENABLED'
# print('Node Status {0}'.format(node.state))
# print('Node Status 1) = {0}'.format(node.nmt.state))
# print(node.sdo['Statusword'].raw)
#
# node.sdo['Target Position'].raw = node.sdo['Position actual value'].raw
# node.op_mode = 'PROFILED POSITION'
# node.sdo['Target Position'].raw = 0
# node.sdo['Profile velocity'].raw = 55660
# node.sdo['Profile acceleration'].raw = 55660
# node.sdo['Profile deceleration'].raw = 55660
#

# print('Motion Start')
# node.sdo['Target torque'].raw = 0
# while True:
#     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
#     if node.statusword & mask == bits:
#         break
#     time.sleep(0.5)
#
# print(node.sdo['Motor rated current'].raw)

# Disconnect from CAN bus
print('going to exit... stopping...')
if can_network:
    for node_id in can_network:
        node = can_network[node_id]
        node.nmt.state = 'PRE-OPERATIONAL'
        # node.nmt.stop_node_guarding()
    can_network.sync.stop()
    can_network.disconnect()




