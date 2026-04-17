import struct
import time

import modbus_tk.modbus_tcp as tcp
import modbus_tk.defines as cst

class ERROR_eds(object):
    pass

class CMD_eds(object):
    NO_CMD = 0  # 无指令
    # 查询指令
    Is_Initialized = 1  # 是否初始化
    GetStatusTXT = 2    #获取机器人当前工作状态

    # 整体工作指令
    Initialize = 10      # 初始化
    Pick = 11
    Place = 12
    Transfer = 13
    Perform = 14
    Cover = 15
    Uncover = 16
    SwitchEOAT = 17
    EmergencyStop = 18

    # 设备操作指令
    VehicleHome = 50  # 下装回零（仅限于导轨）
    VehicleSetPosition = 51     # 下装移动到指定位置


    # 异常恢复指令
    ResetRobot = 80 # 重置机器人的异常



class Md_eds(object):
    OPT_CMD_COILL = 10  # 指令操作开始线圈
    ERROR_COILL = 20  # 异常线圈

    OPT_CMD_REGISTER = 10  # 待执行指令名称寄存器
    OPT_CMD_ARGUMENT_REGISTER_1 = 11  # 待执行指令参数寄存器1
    OPT_CMD_ARGUMENT_REGISTER_2 = 12  # 待执行指令参数寄存器2
    OPT_CMD_ARGUMENT_REGISTER_3 = 13  # 待执行指令参数寄存器3
    OPT_CMD_ARGUMENT_REGISTER_4 = 14  # 待执行指令参数寄存器4
    OPT_CMD_ARGUMENT_REGISTER_5 = 15  # 待执行指令参数寄存器5
    OPT_CMD_ARGUMENT_REGISTER_6 = 16  # 待执行指令参数寄存器6
    OPT_CMD_ARGUMENT_REGISTER_7 = 17  # 待执行指令参数寄存器7
    OPT_CMD_ARGUMENT_REGISTER_8 = 18  # 待执行指令参数寄存器8
    OPT_CMD_ARGUMENT_REGISTER_9 = 19  # 待执行指令参数寄存器9

    RTN_CMD_NAME_REGISTER = 20  # 执行完成指令名称寄存器
    RTN_CMD_ARGUMENT_REGISTER_1 = 21  # 执行完成指令参数寄存器1
    RTN_CMD_ARGUMENT_REGISTER_2 = 22  # 执行完成指令参数寄存器2
    RTN_CMD_ARGUMENT_REGISTER_3 = 23  # 执行完成指令参数寄存器3
    RTN_CMD_ARGUMENT_REGISTER_4 = 24  # 执行完成指令参数寄存器4
    RTN_CMD_ARGUMENT_REGISTER_5 = 25  # 执行完成指令参数寄存器5
    RTN_CMD_ARGUMENT_REGISTER_6 = 26  # 执行完成指令参数寄存器6
    RTN_CMD_ARGUMENT_REGISTER_7 = 27  # 执行完成指令参数寄存器7
    RTN_CMD_ARGUMENT_REGISTER_8 = 28  # 执行完成指令参数寄存器8
    RTN_CMD_ARGUMENT_REGISTER_9 = 29  # 执行完成指令参数寄存器9

    STS_REGISTER_J1 = 30  # 状态寄存器--客户端只读: 关节1当前值
    STS_REGISTER_J2 = 32  # 状态寄存器--客户端只读: 关节2当前值
    STS_REGISTER_J3 = 34  # 状态寄存器--客户端只读: 关节3当前值
    STS_REGISTER_J4 = 36  # 状态寄存器--客户端只读: 关节4当前值
    STS_REGISTER_J5 = 38  # 状态寄存器--客户端只读: 关节5当前值
    STS_REGISTER_J6 = 40  # 状态寄存器--客户端只读: 关节6当前值
    STS_REGISTER_J7 = 42  # 状态寄存器--客户端只读: 关节7当前值
    STS_REGISTER_J8 = 44  # 状态寄存器--客户端只读: 关节8当前值
    STS_REGISTER_X = 50  # 状态寄存器--客户端只读: 末端位置X当前值
    STS_REGISTER_Y = 52  # 状态寄存器--客户端只读: 末端位置Y当前值
    STS_REGISTER_Z = 54  # 状态寄存器--客户端只读: 末端位置Z当前值
    STS_REGISTER_RX = 58  # 状态寄存器--客户端只读: 末端姿态rx当前值
    STS_REGISTER_RY = 60  # 状态寄存器--客户端只读: 末端姿态ry当前值
    STS_REGISTER_RZ = 62  # 状态寄存器--客户端只读: 末端姿态rz当前值
    STS_REGISTER_LOC = 64  # 状态寄存器--客户端只读: 下装位置(如果有下装)
    STS_REGISTER_AREA = 70  # 状态寄存器--客户端只读: 流程运行当前AREA ID
    STS_REGISTER_PTYPE = 71  # 状态寄存器--客户端只读: 当前流程的类型
    STS_REGISTER_PID = 72  # 状态寄存器--客户端只读: 当前流程的步骤ID
    # STS_REGISTER_GRIP = 73    # 状态寄存器--客户端只读: 当前流程中设置的是否有抓物
    # STS_REGISTER_TEACH = 74    # 状态寄存器--客户端只读: 示教状态查询

    EVENT_REGISTER_STS = 98  # 机器人事件状态寄存器--客户端只读
    EVENT_REGISTER_CODE = 99  # 机器人事件code寄存器--客户端只读


master = tcp.TcpMaster("192.168.19.52", 502)  # 替换为你的 Ubuntu 机器 IP
master.set_timeout(5.0)


# 写寄存器 询问是否已经初始化
print("询问是否已经初始化")
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_REGISTER, output_value=CMD_eds.Is_Initialized)

# 写线圈 执行 是否已经初始化
master.execute(1, cst.WRITE_SINGLE_COIL, Md_eds.OPT_CMD_COILL, output_value=1)


# 判断初始化是否完成
fin_coill = 1
while (fin_coill == 1):
    fin_coill = master.execute(1, cst.READ_COILS, Md_eds.OPT_CMD_COILL, 1)[0]
    time.sleep(0.5)
print("询问返回")
# 读结果
cmd_name = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_NAME_REGISTER, 1)[0]
if cmd_name == CMD_eds.Is_Initialized:
    value = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 1)[0]
    print("询问结果:", value)
    if value == 0: # 未初始化
        print("未初始化")
        # 执行初始化
        master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_REGISTER, output_value=CMD_eds.Initialize)
        master.execute(1, cst.WRITE_SINGLE_COIL, Md_eds.OPT_CMD_COILL, output_value=1)
        print("初始化开始")
        fin_coill = 1
        while fin_coill == 1:
            fin_coill = master.execute(1, cst.READ_COILS, Md_eds.OPT_CMD_COILL, 1)[0]
            time.sleep(0.5)
        print("初始化结束")
        cmd_name = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_NAME_REGISTER, 1)[0]
        if cmd_name == CMD_eds.Initialize:
            value = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 1)[0]
            print("初始化结果： ", value)
    elif value == 1: # 初始化中
        # 等待初始化完成
        pass
    elif value == 2: # 初始化已经完成
        print("已经初始化过了")


# 读关节位置：
print("读关节位置")
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_J1, 2)
J1 = [reg_high, reg_low]
J1 = struct.pack('>HH', *J1)
J1 = struct.unpack('>f', J1)[0]
print("#### J1: ", J1)

reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_J2, 2)
J2 = [reg_high, reg_low]
J2 = struct.pack('>HH', *J2)
J2 = struct.unpack('>f', J2)[0]
print("#### J2: ", J2)
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_J3, 2)
J3 = [reg_high, reg_low]
J3 = struct.pack('>HH', *J3)
J3 = struct.unpack('>f', J3)[0]
print("#### J3: ", J3)
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_J4, 2)
J4 = [reg_high, reg_low]
J4 = struct.pack('>HH', *J4)
J4 = struct.unpack('>f', J4)[0]
print("#### J4: ", J4)
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_J5, 2)
J5 = [reg_high, reg_low]
J5 = struct.pack('>HH', *J5)
J5 = struct.unpack('>f', J5)[0]
print("#### J5: ", J5)


print("读XYZ位置")
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_X, 2)
X = [reg_high, reg_low]
X = struct.pack('>HH', *X)
X = struct.unpack('>f', X)[0]
print("#### X: ", X)
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_Y, 2)
Y = [reg_high, reg_low]
Y = struct.pack('>HH', *Y)
Y = struct.unpack('>f', Y)[0]
print("#### Y: ", Y)
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_Z, 2)
Z = [reg_high, reg_low]
Z = struct.pack('>HH', *Z)
Z = struct.unpack('>f', Z)[0]
print("#### Z: ", Z)

print("读姿态")
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_RX, 2)
rx = [reg_high, reg_low]
rx = struct.pack('>HH', *rx)
rx = struct.unpack('>f', rx)[0]
print("#### rx: ", rx)
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_RY, 2)
ry = [reg_high, reg_low]
ry = struct.pack('>HH', *ry)
ry = struct.unpack('>f', ry)[0]
print("#### ry: ", ry)
reg_high, reg_low = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_RZ, 2)
rz = [reg_high, reg_low]
rz = struct.pack('>HH', *rz)
rz = struct.unpack('>f', rz)[0]
print("#### rz: ", rz)

print("读缓存")
area_id = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_AREA, 1)[0]
print("#### area_id: ", area_id)
p_type = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_PTYPE, 1)[0]
print("#### p_type: ", p_type)
p_id = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.STS_REGISTER_PID, 1)[0]
print("#### p_id: ", p_id)

# Pick
print("执行pick")
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_REGISTER, output_value=CMD_eds.Pick)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_1, output_value=19)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_2, output_value=1)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_3, output_value=0)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_4, output_value=0)
# 写线圈 执行
master.execute(1, cst.WRITE_SINGLE_COIL, Md_eds.OPT_CMD_COILL, output_value=1)
fin_coill = 1
while (fin_coill == 1):
    fin_coill = master.execute(1, cst.READ_COILS, Md_eds.OPT_CMD_COILL, 1)[0]
    time.sleep(0.5)
print("执行结束")
# 读结果
cmd_name = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_NAME_REGISTER, 1)[0]
if cmd_name == CMD_eds.Pick:
    value = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 1)[0]
    if value == 0:
        print("执行结果：成功")
    else:
        print("执行结果：失败")

# Place
print("执行Place")
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_REGISTER, output_value=CMD_eds.Place)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_1, output_value=20)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_2, output_value=1)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_3, output_value=0)
master.execute(1, cst.WRITE_SINGLE_REGISTER, Md_eds.OPT_CMD_ARGUMENT_REGISTER_4, output_value=0)
# 写线圈 执行
master.execute(1, cst.WRITE_SINGLE_COIL, Md_eds.OPT_CMD_COILL, output_value=1)
fin_coill = 1
while (fin_coill == 1):
    fin_coill = master.execute(1, cst.READ_COILS, Md_eds.OPT_CMD_COILL, 1)[0]
    time.sleep(0.5)
print("执行结束")
# 读结果
cmd_name = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_NAME_REGISTER, 1)[0]
if cmd_name == CMD_eds.Place:
    value = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 1)[0]
    if value == 0:
        print("执行结果：成功")
    else:
        print("执行结果：失败")

while True:
    time.sleep(1)
    event = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.EVENT_REGISTER_STS, 1)[0]
    code = master.execute(1, cst.READ_HOLDING_REGISTERS, Md_eds.EVENT_REGISTER_CODE, 1)[0]
    print("#### event: ", event)
    print("#### code: ", code)

