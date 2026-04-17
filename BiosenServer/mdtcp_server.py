import logging
import struct
import threading
import time
from modbus_tk import modbus_tcp, hooks
from modbus_tk import defines as cst
import modbus_tk.modbus as modbus
import signal
import sys

from Utils.defines import INITIALIZED
from XimagingApp.kernel.FAO import FAO
from .utils.configureloader import ConfigureLoader
from Utils.logger import LoggerManager

logger = LoggerManager().getLogger('BiosenServer')

class ERROR_eds(object):
    pass

class CMD_eds(object):
    NO_CMD = 0  # 无指令
    # 查询指令
    Is_Initialized = 1  # 是否初始化
    GetStatusTXT = 2    # 获取机器人当前工作状态

    # 整体工作指令
    Initialize = 10      # 初始化
    Pick = 11
    Place = 12
    Transfer = 13
    Perform = 14
    Cover = 15
    Uncover = 16
    SwitchEOAT = 17
    GripOpen = 18
    GripClose = 19
    GripPosition = 20
    BarcodeScan = 30

    # 紧急指令
    EmergencyStop = 90

    # 设备操作指令
    VehicleHome = 50  # 下装回零（仅限于导轨）
    VehicleSetPosition = 51     # 下装移动到指定位置


    # 异常恢复指令
    ResetRobot = 80     # 重置机器人的异常



class Md_eds(object):
    OPT_CMD_COILL = 10  # 指令操作开始线圈
    ERROR_COILL = 20    # 指令执行是否失败线圈 1表示失败 0恢复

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

    STS_REGISTER_J1 = 30    # 状态寄存器--客户端只读: 关节1当前值
    STS_REGISTER_J2 = 32    # 状态寄存器--客户端只读: 关节2当前值
    STS_REGISTER_J3 = 34    # 状态寄存器--客户端只读: 关节3当前值
    STS_REGISTER_J4 = 36    # 状态寄存器--客户端只读: 关节4当前值
    STS_REGISTER_J5 = 38    # 状态寄存器--客户端只读: 关节5当前值
    STS_REGISTER_J6 = 40    # 状态寄存器--客户端只读: 关节6当前值
    STS_REGISTER_J7 = 42    # 状态寄存器--客户端只读: 关节7当前值
    STS_REGISTER_J8 = 44    # 状态寄存器--客户端只读: 关节8当前值
    STS_REGISTER_X = 50    # 状态寄存器--客户端只读: 末端位置X当前值
    STS_REGISTER_Y = 52    # 状态寄存器--客户端只读: 末端位置Y当前值
    STS_REGISTER_Z = 54    # 状态寄存器--客户端只读: 末端位置Z当前值
    STS_REGISTER_RX = 58    # 状态寄存器--客户端只读: 末端姿态rx当前值
    STS_REGISTER_RY = 60    # 状态寄存器--客户端只读: 末端姿态ry当前值
    STS_REGISTER_RZ = 62    # 状态寄存器--客户端只读: 末端姿态rz当前值
    STS_REGISTER_LOC = 64   # 状态寄存器--客户端只读: 下装位置(如果有下装)
    STS_REGISTER_AREA = 70    # 状态寄存器--客户端只读: 流程运行当前AREA ID
    STS_REGISTER_PTYPE = 71    # 状态寄存器--客户端只读: 当前流程的类型
    STS_REGISTER_PID = 72    # 状态寄存器--客户端只读: 当前流程的步骤ID
    # STS_REGISTER_GRIP = 73    # 状态寄存器--客户端只读: 当前流程中设置的是否有抓物
    # STS_REGISTER_TEACH = 74    # 状态寄存器--客户端只读: 示教状态查询

    EVENT_REGISTER_STS = 98   # 机器人异常事件状态寄存器--客户端只读
    EVENT_REGISTER_CODE = 99    # 机器人异常事件code寄存器--客户端只读


class HxRobotModbusTCPServer(threading.Thread):
    def __init__(self, fao, ip="0.0.0.0", port=502, slave_id=1, coil_count=100, hreg_count=100):
        """
        初始化 Modbus TCP 服务器

        :param ip: 监听 IP 地址，"0.0.0.0" 表示监听所有接口
        :param port: 监听端口，默认 502
        :param slave_id: 从站 ID
        :param coil_count: 线圈数量
        :param hreg_count: 保持寄存器数量
        """
        super().__init__()
        self.setDaemon(True)
        self.ip = ip
        self.port = port
        self.slave_id = slave_id
        self.coil_count = coil_count
        self.hreg_count = hreg_count
        self.__fao = fao

        # 数据存储
        self.coils = [0] * self.coil_count
        self.hregs = [0] * self.hreg_count

        # 服务器实例
        self.server = None
        self.slave = None

        # 安装连接/断开钩子
        hooks.install_hook("on_connect", self._on_connect)
        hooks.install_hook("on_disconnect", self._on_disconnect)

        # 状态实时获取线程
        self.stsThread = threading.Thread(target=self.set_sts)
        self.stsThread.setDaemon(True)

        # 状态标志
        self.__isAlive = False

    def set_sts(self):
        while True:
            time.sleep(0.5)
            if self.__fao.is_initialized == INITIALIZED:
                # position = self.__fao.GetCurrentPosition()["position"]
                position = self.__fao.current_pose
                cache = self.__fao.GetCacheInfoForModbus()
                for index in range(self.__fao.robot_axis_number):
                    packed_bytes = struct.pack('>f', position["joint"][index])
                    high_register, low_register = struct.unpack('>HH', packed_bytes)
                    data_to_write = [high_register, low_register]
                    self.slave.set_values("hregs", Md_eds.STS_REGISTER_J1 + (index * 2), data_to_write)

                for index in range(3):
                    packed_bytes = struct.pack('>f', position["pose"][index])
                    high_register, low_register = struct.unpack('>HH', packed_bytes)
                    data_to_write = [high_register, low_register]
                    self.slave.set_values("hregs", Md_eds.STS_REGISTER_X + (index * 2), data_to_write)

                for index in range(3):
                    packed_bytes = struct.pack('>f', position["pose"][3][index])
                    high_register, low_register = struct.unpack('>HH', packed_bytes)
                    data_to_write = [high_register, low_register]
                    self.slave.set_values("hregs", Md_eds.STS_REGISTER_RX + (index * 2), data_to_write)

                # TODO：要分无下装，导轨，和AGV 三种情况
                # self.slave.set_values("hregs", Md_eds.STS_REGISTER_LOC, position["location"][0])

                self.slave.set_values("hregs", Md_eds.STS_REGISTER_AREA, cache['AreaId'])
                self.slave.set_values("hregs", Md_eds.STS_REGISTER_PTYPE, cache['ProcessType'])
                self.slave.set_values("hregs", Md_eds.STS_REGISTER_PID, cache['ProcessId'])

                if len(list(self.__fao.events.keys())) > 0:
                    # TODO：事件需要分code定义
                    self.slave.set_values("hregs", Md_eds.EVENT_REGISTER_STS, 1)
                    self.slave.set_values("hregs", Md_eds.EVENT_REGISTER_CODE, 10100)
                else:
                    self.slave.set_values("hregs", Md_eds.EVENT_REGISTER_STS, 0)
                    self.slave.set_values("hregs", Md_eds.EVENT_REGISTER_CODE, 0)
            else:
                time.sleep(0.5)

    @property
    def isAlive(self):
        return self.__isAlive

    def _log(self, msg):
        """统一日志输出"""
        timestamp = time.strftime("**** %Y-%m-%d %H:%M:%S")
        print(f"[{timestamp}] {msg}")

    def _on_connect(self, client):
        """客户端连接回调"""
        peer = client.getpeername()
        self._log(f"客户端连接: {peer}")

    def _on_disconnect(self, client):
        """客户端断开回调"""
        try:
            peer = client.getpeername()
            self._log(f"客户端断开: {peer}")
        except Exception:
            self._log("客户端异常断开")

    def _update_data_from_slave(self):
        """从 slave 同步数据到本地变量（用于外部监控）"""
        try:
            self.coils = self.slave.get_values("coils", 0, self.coil_count)
            self.hregs = self.slave.get_values("hregs", 0, self.hreg_count)
        except Exception as e:
            self._log(f"同步数据失败: {e}")

    def run(self):
        """启动 Modbus TCP 服务器"""
        self._log(f"正在启动 Modbus TCP 服务器，监听 {self.ip}:{self.port} ...")

        self.server = modbus_tcp.TcpServer(address=self.ip, port=self.port)

        try:
            self.server.start()
            self.__isAlive = True
            self._log("服务器已启动")

            # 添加从站
            self.slave = self.server.add_slave(self.slave_id)

            # 添加数据块
            self.slave.add_block("coils", cst.COILS, 0, self.coil_count)
            self.slave.add_block("hregs", cst.HOLDING_REGISTERS, 0, self.hreg_count)

            # 初始化值
            self.slave.set_values("coils", 0, self.coils)
            self.slave.set_values("hregs", 0, self.hregs)

            self._log(f"从站 {self.slave_id} 已就绪，支持 {self.coil_count} 个线圈和 {self.hreg_count} 个保持寄存器")

            # 主循环
            while True:
                # 可在此处添加周期性任务（如采集传感器数据、写入寄存器等）
                time.sleep(1)

                # 检查是否有写入操作
                current_coils = self.slave.get_values("coils", 0, self.coil_count)
                current_hregs = self.slave.get_values("hregs", 0, self.hreg_count)

                # 检查线圈 执行指令线圈有无拉高
                if current_coils[Md_eds.OPT_CMD_COILL] != 0:
                    try:
                        # 写异常线圈
                        self.slave.set_values("coils", Md_eds.ERROR_COILL, 0x00)
                        # 读待执行指令名称寄存器
                        cmd = current_hregs[Md_eds.OPT_CMD_REGISTER]
                        # 当前是否已经初始化
                        if cmd == CMD_eds.Is_Initialized:
                            ret = self.__fao.is_initialized
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Is_Initialized)
                            # 写完成指令参数
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, ret)
                        elif cmd == CMD_eds.Initialize:
                            self.__fao.Initialize(0, 1)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Initialize)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.Pick:
                            # 寄存器1 target area_id
                            area_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            area = self.__fao.DatabaseGetAreaById(area_id)
                            # 寄存器2 consumable id
                            consumable_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_2]
                            # 寄存器3 wait flag
                            wait = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_3]
                            # 寄存器4 covered flag
                            covered = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_4]
                            self.__fao.Pick(area, consumable=consumable_id, wait=wait, covered=covered)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Pick)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.Place:
                            # 寄存器1 target area_id
                            area_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            area = self.__fao.DatabaseGetAreaById(area_id)
                            # 寄存器2 consumable id
                            consumable_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_2]
                            # 寄存器3 wait flag
                            wait = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_3]
                            # 寄存器4 covered flag
                            covered = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_4]
                            self.__fao.Place(area, consumable=consumable_id, wait=wait, covered=covered)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Place)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.Transfer:
                            # 寄存器1 source area_id
                            area_id1 = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            source = self.__fao.DatabaseGetAreaById(area_id1)
                            # 寄存器2 target area_id
                            area_id2 = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_2]
                            target = self.__fao.DatabaseGetAreaById(area_id2)
                            # 寄存器3 consumable_id
                            consumable_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_3]
                            # 寄存器4 wait flag
                            wait = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_4]
                            # 寄存器5 covered flag
                            covered = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_5]
                            self.__fao.Transfer(source, target, consumable=consumable_id, wait=wait, covered=covered)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Transfer)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.Perform:
                            # 寄存器1 target area_id
                            area_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            area = self.__fao.DatabaseGetAreaById(area_id)
                            # 寄存器2 consumable id
                            consumable_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_2]
                            # 寄存器3 wait flag
                            wait = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_3]
                            # 寄存器4 covered flag
                            covered = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_4]
                            self.__fao.Perform(area, consumable=consumable_id, wait=wait, covered=covered)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Perform)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.Cover:
                            # 寄存器1 store_lid_area id
                            area_id1 = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            store_lid_area = self.__fao.DatabaseGetAreaById(area_id1)
                            # 寄存器2 cover_area id
                            area_id2 = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_2]
                            cover_area = self.__fao.DatabaseGetAreaById(area_id2)
                            # 寄存器3 consumable_id
                            consumable_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_3]
                            # 寄存器4 wait flag
                            wait = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_4]
                            self.__fao.Cover(store_lid_area, cover_area, consumable=consumable_id, wait=wait)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Cover)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.Uncover:
                            # 寄存器1 uncover_area id
                            area_id1 = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            uncover_area = self.__fao.DatabaseGetAreaById(area_id1)
                            # 寄存器2 store_lid_area id
                            area_id2 = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_2]
                            store_lid_area = self.__fao.DatabaseGetAreaById(area_id2)
                            # 寄存器3 consumable_id
                            consumable_id = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_3]
                            # 寄存器4 wait flag
                            wait = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_4]
                            self.__fao.Uncover(uncover_area, store_lid_area, consumable=consumable_id, wait=wait)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.Uncover)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.SwitchEOAT:
                            # TODO 末端工具需要编号化
                            pass
                        elif cmd == CMD_eds.EmergencyStop:
                            self.__fao.EmergencyStop()
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.EmergencyStop)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.VehicleHome:
                            self.__fao.VehicleHome()
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.VehicleHome)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.VehicleSetPosition:
                            # 寄存器1 Position Type
                            type = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            # 寄存器2 store_lid_area id
                            position = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_2]
                            if type == 0:   # 导轨值
                                v_position = int(position)
                            elif type == 1:     # 仙工AGV LM地点
                                v_position = "LM" + str(position)
                            elif type == 2:     # 仙工AGV CP地点 充电位
                                v_position = "CP" + str(position)
                            self.__fao.VehicleSetPosition(v_position)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.VehicleSetPosition)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.ResetRobot:
                            self.__fao.ResetRobot(recover=0, clear=1)
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.ResetRobot)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.GripOpen:
                            self.__fao.GripAction("Open")
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.GripOpen)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.GripClose:
                            self.__fao.GripAction("Close")
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.GripClose)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        elif cmd == CMD_eds.GripPosition:
                            # 寄存器1 Position Type
                            value = current_hregs[Md_eds.OPT_CMD_ARGUMENT_REGISTER_1]
                            self.__fao.GripAction("Position", str(value))
                            # 写完成指令名
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_NAME_REGISTER, CMD_eds.GripPosition)
                            # 写完成指令参数 无
                            self.slave.set_values("hregs", Md_eds.RTN_CMD_ARGUMENT_REGISTER_1, 0)
                        # TODO BarcodeScan 功能编写 返回的条码数据方式要特别注意


                    except Exception as err:
                        print("**** err : ", err)
                        # 写异常线圈
                        self.slave.set_values("coils", Md_eds.ERROR_COILL, 0x01)
                    finally:
                        # 写完成线圈
                        self.slave.set_values("coils", Md_eds.OPT_CMD_COILL, 0)



                # for i in range(self.coil_count):
                #     if current_coils[i] != self.coils[i]:
                #         self._log(f"写线圈: Address={i}, Value={current_coils[i]}")
                #         self.coils[i] = current_coils[i]

                # 检查寄存器变化
                # for i in range(self.hreg_count):
                #     if current_hregs[i] != self.hregs[i]:
                #         self._log(f"写保持寄存器: Address={i}, Value={current_hregs[i]}")
                #         self.hregs[i] = current_hregs[i]

        except Exception as e:
            self._log(f"服务器运行异常: {e}")
            sys.exit(1)
        except KeyboardInterrupt:
            self._log("收到停止信号，正在关闭...")
        finally:
            self.stop()

    def stop(self):
        """停止服务器"""
        if self.server:
            self.server.stop()
        self._log("Modbus TCP 服务器已停止。")

    def set_coil(self, address, value):
        """外部方法：设置线圈值"""
        if 0 <= address < self.coil_count:
            self.slave.set_values("coils", address, [value])
            self.coils[address] = value
            self._log(f"程序设置线圈 {address} = {value}")
        else:
            raise ValueError(f"线圈地址 {address} 超出范围 [0, {self.coil_count - 1}]")

    def set_hreg(self, address, value):
        """外部方法：设置保持寄存器值"""
        if 0 <= address < self.hreg_count:
            self.slave.set_values("hregs", address, [value])
            self.hregs[address] = value
            self._log(f"程序设置保持寄存器 {address} = {value}")
        else:
            raise ValueError(f"寄存器地址 {address} 超出范围 [0, {self.hreg_count - 1}]")

    def get_coil(self, address):
        """获取线圈当前值"""
        if 0 <= address < self.coil_count:
            return self.coils[address]
        raise IndexError(f"线圈地址 {address} 超出范围")

    def get_hreg(self, address):
        """获取保持寄存器当前值"""
        if 0 <= address < self.hreg_count:
            return self.hregs[address]
        raise IndexError(f"寄存器地址 {address} 超出范围")


