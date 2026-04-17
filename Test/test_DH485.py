# -*- coding: utf-8 -*-
import platform
import time

sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

from RobotModule.gripper.dh485.DH485 import DH485, GRIPING, GRIPPER_CATCH, GRIPPER_NO_CATCH, GRIPPER_FALLING


config = {"id": 0x01, "port": "/dev/ttyGrip", "baudrate": 115200,
          "bytesize": 8, "parity": "N", "stopbits": 1, "timeout": 3}

dh485 = DH485(None, config, None)
dh485.initialize()
dh485.set_gripper_force(20)
for i in range(1):
    dh485.set_gripper_position(1000)
    dh485.set_gripper_position(0, block=False)
    time.sleep(0.1)
    while True:
        status = dh485.get_gripper_status()
        if status == GRIPPER_CATCH:
            break
        if status == GRIPPER_NO_CATCH:
            # raise Exception("No catch")
            break
        if status == GRIPPER_FALLING:
            raise Exception("Falling")
        time.sleep(0.01)
    time.sleep(1)
    status = dh485.get_gripper_status()
    if status == GRIPPER_FALLING:
        raise Exception("Falling")
    dh485.set_gripper_position(1000)

# GRIPING = 0x00  # 运动中
# GRIPPER_NO_CATCH = 0x01  # 到达位置
# GRIPPER_CATCH = 0x02  # 夹住物体
# GRIPPER_FALLING = 0x03  # 物体掉落


dh485.finalize()


# from pymodbus.client.sync import ModbusTcpClient
#
# client = ModbusTcpClient('localhost', port=502)
# client.connect()
#
# # 读取单个寄存器
# result = client.read_holding_registers(address=0, count=1)
# print(result.registers)
#
# # 写入单个寄存器
# client.write_register(address=0, value=1234)
#
# # 读取多个寄存器
# result = client.read_holding_registers(address=0, count=10)
# print(result.registers)
#
# # 写入多个寄存器
# values = [1234, 5678, 91011, 1213, 1415]
# client.write_registers(address=0, values=values)
#
# client.close()

# byte = b'\x01\x03\x00\x03\x00\x01t\n'
# print(byte.hex().upper())
#
# from pymodbus.client.sync import ModbusSerialClient as ModbusClient
#
# # 创建Modbus TCP客户端
# connection = ModbusClient(port="COM38", baudrate=38400,
#                           databits=8, parity='N', stopbits=2,
#                           errorcheck="crc", method="RTU", timeout=3)
# connected = connection.connect()
#
# # 读取单个寄存器
# response = connection.read_holding_registers(address=0x0003, count=1, unit=0x01)
# if response.isError():
#     raise Exception(response.message)
# control_mode = response.registers[0]
# print(control_mode)
#
# # 关闭连接
# connection.close()
