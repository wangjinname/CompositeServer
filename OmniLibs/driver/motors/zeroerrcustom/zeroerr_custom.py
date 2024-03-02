# -*- coding: utf-8 -*-
import time
import threading
import queue
import uuid
import copy

from OmniLibs.utils.tools import write_multi_int, read_multi_int

# Local Thirdparty
from SitePackages import can


# /********************************************************************************************************************/
# /*********************************************      ZeroErr Custom      *********************************************/
# /********************************************************************************************************************/
# Error code
class ErrorCode(object):
    READY = 0  # 准备完成, 系统工作正常无报错
    OVER_CURRENT = 1016  # 电机电流过流, 检出电机电流超过最大电机电流（关断）设置
    OVER_THREE_PHASE_CURRENT = 6000  # 电机三相电流和超限, 检出三相电流和误差超过阀值
    OVER_U_PHASE_CURRENT = 1013  # U相过流
    OVER_V_PHASE_CURRENT = 1014  # V相过流
    OVER_W_PHASE_CURRENT = 1015  # W相过流
    OVER_DC_BUS_VOLTAGE = 1008  # 母线电压过压, 母线电压高于最高允许电压设置
    BELOW_DC_BUS_VOLTAGE = 1009  # 母线电压欠压, 母线电压低于最低允许电压设置
    OVER_POWER_TEMPERATURE = 1018  # 功率部分温度过高, 功率器件温度传感器超过最高允许温度
    MOTOR_BLOCKED = 1007  # 电机堵转, 电机运行状态触发电机堵转设置：电机电流大于堵转电流, 且电机速度小于堵转速度, 且持续时间大于堵转时间
    LOAD_ENCODER_LOW_POWER_WARNING = 3109  # 电池警告错误, 负载编码器多圈保持用电池电压低于警告电压3.15V
    LOAD_ENCODER_LOW_POWER_ERROR = 3110  # 电池电压低, 负载编码器多圈保持用电池电压低于工作电压3.05V
    MOTOR_SIDE_CONTROL_ERROR = 3121  # 采样的电机端位置误差超限, 连续两次读取电机端编码器中，两次读取差值过大
    LOAD_SIDE_CONTROL_ERROR = 3120  # 采样的负载端位置误差超限, 连续两次读取负载端编码器中，两次读取差值过大
    LOAD_ENCODER_POWER_DOWN = 3111  # 检测到掉电状态信息, 负载编码器多圈保持用电池电压高于工作电压3.05V以上情况下负载编码器经历过电池更换
    MOTOR_ENCODER_TYPE_ERROR = 3122  # 电机端编码器类型不支持
    # 多圈位置错误, 负载编码器多圈保持用电池电压高于工作电压3.05V以上情况下负载编码器经历过电池更换
    MULTITURN_ENCODER_POSITION_ERROR = 3138
    VELOCITY_CONTROL_ERROR = 1021  # 速度误差超出限制值, 速度误差大于允许最大误差
    POSITION_CONTROL_ERROR = 1020  # 位置误差超出限制值, 位置误差大于允许最大误差
    OVER_MOTOR_VELOCITY = 1019  # 电机速度过高, 电机转速超过最大允许速度25%
    ECAT_OP_STATE_ERROR = 4004  # ECAT主站掉线或退出OP至非OP状态, 主站掉线或主站将伺服状态从OP切换至非OP状态
    ECAT_INITIALIZED_ERROR = 4001  # ECAT初始化错误, ECAT程序初始化自检未通过
    STO_ACTIVE = 1022  # STO功能被激活, STO接口输入信号switch on
    # 多圈计数错误, 1.在断电重启过程中,eRob关节模组未完全断电(Power指示灯未完全熄灭),立即重新上电, 2.多圈模组重置负载端编码器
    MULTITURN_ENCODER_COUNT_ERROR = 3154


# 运行状态
class MotionState(object):
    STOP_MOTION = 0x00  # 停止运动
    RUNNING = 0x01  # 运动中
    STOP_REPEAT = 0x03  # 重复停止中


# 运行模式
class OperationMode(object):
    TORQUE_MODE = 0x01  # 力矩控制
    VELOCITY_MODE = 0x02  # 速度控制
    POSITION_MODE = 0x03  # 位置控制
    LOAD_MODEL = 0x04  # 纯装载机模型


# 加加速度设定
class Jerk(object):
    US50 = 0x00  # 50us
    US100 = 0x01  # 100us
    US200 = 0x02  # 200us
    US400 = 0x03  # 400us
    US800 = 0x04  # 800us
    US1600 = 0x05  # 1600us
    US3200 = 0x06  # 3200us
    US6400 = 0x07  # 6400us
    US12800 = 0x08  # 12800us
    US25600 = 0x09  # 25600us


# 运动模式
class MotionMode(object):
    CONTINUOUS_MODE = 0x00  # 连续运动模式（相当于速度模式，以设定速度连续运行）
    TARGET_POSITIOM_MODE = 0x01  # 目标位置模式
    ROUND_TRIP_MODE = 0x02  # 往返运动模式


# 应用加减速限制所有运动
class MotionVelocityLimitMode(object):
    ONLY_MAX_VELOCITY = 0x00  # 仅受最大允许速度设定限制
    ACCELERATION_AND_DECELERATION = 0x01  # 运动受加减速度设定限制


# 目标到达状态
class TargetReachState(object):
    MOTOR_OFF = 0x00  # 电机关闭
    MOTOR_ON = 0x01  # 电机打开
    RUNNING = 0x02  # 运行中
    WAIT_LOCATION_TIME_CLEAR = 0x03  # 等待定位时间清除
    TARGET_REACH = 0x04  # 目标到达


# 控制源
class ControlResource(object):
    NONE = 0x00  # 不使用
    ECAT = 0x01  # EtherCAT
    SCREWDRIVER = 0x0F  # 螺丝批


# Object dictionary
class OD(object):
    OD_RO = 'RO'
    OD_RW = 'RW'
    OD_NONE = '-'

    # Property
    OD_ACTUAL_POSITION = (0x0002, None, OD_RO)  # 输出端实际位置值（count）
    OD_ACTUAL_VELOCITY = (0x0005, 0x01, OD_RO)  # 输出端的实际速度值（count/s）
    OD_ACTUAL_CURRENT = (0x0008, None, OD_RO)  # 电机实时电流（mA）
    OD_U_PHASE_CURRENT = (0x0009, None, OD_RO)  # 电机U相电流（mA）
    OD_V_PHASE_CURRENT = (0x000A, None, OD_RO)  # 电机V相电流（mA）
    OD_U_PHASE_VOLTAGE = (0x000D, None, OD_RO)  # 电机U相电压（mV）
    OD_V_PHASE_VOLTAGE = (0x000E, None, OD_RO)  # 电机V相电压（mV）
    OD_W_PHASE_VOLTAGE = (0x000F, None, OD_RO)  # 电机W相电压（mV）
    OD_ERROR_CODE = (0x001F, None, OD_RO)  # 错误代码
    OD_MOTION_STATE = (0x0020, None, OD_RO)  # 运行状态
    OD_DIGITAL_INPUT = (0x0022, None, OD_RO)  # 数字量输入
    OD_ANALOG_INPUT = (0x0023, None, OD_RO)  # 模拟量输入（mV）
    OD_DC_BUS_VOLTAGE = (0x0024, None, OD_RO)  # 直流母线电压（mV）
    OD_POWER_TEMPERATURE = (0x0026, None, OD_RO)  # 功率温度（℃）
    OD_PERSISTENT_CURRENT = (0x0033, None, OD_RO)  # 持续电流（mA）
    OD_PEAK_CURRENT = (0x0034, None, OD_RO)  # 峰值电流（mA）
    OD_PEAK_CURRENT_DURATION = (0x0035, None, OD_RO)  # 峰值电流持续时间（ms）
    OD_CAN_ID = (0x0043, None, OD_RW)  # CAN地址/关节CAN_ID号
    OD_CAN_BUADRATE = (0x0044, None, OD_RO)  # CAN波特率（固定1Mbps）（bps）
    OD_OPERATION_MODE = (0x004E, None, OD_RW)  # 运行模式
    OD_MAX_VELOCITY = (0x0050, None, OD_RW)  # 最大速度（以出厂值设定值为准）（count/s）
    OD_POSITION_LOWER = (0x0052, None, OD_RW)  # 位置限制（最小值）（count）
    OD_POSITION_UPPER = (0x0053, None, OD_RW)  # 位置限制（最大值）（count）
    OD_MAX_POSITION_ERROR = (0x0054, None, OD_RW)  # 电机目标位置和实际位置的最大允许误差值，误差超过该值则报错（count）
    OD_MAX_VELOCITY_ERROR = (0x0055, None, OD_RW)  # 电机目标速度和实际速度的最大允许误差值，误差超过该值则报错（count）
    # 当电机电流 > 堵转电流且电机转速低于堵转转速且持续超过堵转时间时则报警电机堵转并切断电机电流输出
    OD_BLOCK_CURRENT = (0x0056, None, OD_RW)  # 堵转电流（mA）
    OD_BLOCK_VELOCITY = (0x0057, None, OD_RW)  # 堵转速度（count/s）
    OD_BLOCK_TIME = (0x0058, None, OD_RW)  # 堵转持续时间（ms）
    OD_MAX_SINGLE_PHASE_CURRENT = (0x0062, None, OD_RW)  # 最大单相电流（关断）（mA）
    OD_MAX_MOTOR_CURRENT = (0x0063, None, OD_RW)  # 最大电机电流（关断）（mA）
    OD_POSITION_LOOP_GAIN = (0x0064, None, OD_RW)  # 位置环增益
    OD_VELOCITY_LOOP_GAIN = (0x0066, None, OD_RW)  # 速度环增益
    OD_VELOCITY_LOOP_INTEGRAL = (0x0067, None, OD_RW)  # 速度环积分
    OD_MOTION_START = (0x0083, None, OD_NONE)  # 伺服接收到此命令，电机按设定加速度、速度启动运行
    OD_MOTION_STOP = (0x0084, None, OD_NONE)  # 伺服接收到此命令，电机按设定减速度减速停止
    OD_TARGET_POSITION = (0x0086, None, OD_RW)  # 绝对目标位置, 设定电机运动到的目标位置（count）
    OD_RELATIVE_POSITION = (0x0087, None, OD_RW)  # 相对位置, 走绝对目标位置需先将此值设为0（count）
    OD_PROFILE_ACCELERATION = (0x0088, None, OD_RW)  # 轮廓加速度, 推荐轮廓加速度最大为3倍的设定轮廓速度值（count/s2）
    OD_PROFILE_DECELERATION = (0x0089, None, OD_RW)  # 轮廓减速度, 推荐轮廓减速度最大为3倍的设定轮廓速度值（count/s2）
    OD_PROFILE_VELOCITY = (0x008A, None, OD_RW)  # 轮廓速度, 设定的轮廓速度不超过输出端峰值转速（count/s）
    OD_JERK = (0x008B, None, OD_RW)  # 加加速度设定（us）
    OD_QUICK_STOP_VELOCITY = (0x008C, None, OD_RW)  # 急停速度, 发生温度报警或到达限位时马达急停减速度（count/s2）
    OD_MOTION_MODE = (0x008D, None, OD_RW)  # 运动模式, 0：连续运动模式（相当于速度模式）, 1：目标位置模式, 2：往返运动模式
    OD_ROUND_TRIP_STOP_TIME = (0x0093, None, OD_RW)  # 往返运动模式时转向停止的时间（ms）
    OD_RESET_POSITION = (0x009A, None, OD_NONE)  # 重置当前位置为期望位置（此功能关节不可用）
    OD_MOTOR_POSITION = (0x009C, None, OD_RO)  # 电机转角, 电机端转过的编码器位置值（count）
    OD_MOTION_VELOCITY_LIMIT_MODE = (0x009E, None, OD_RW)  # 应用加减速限制, 0：仅受最大允许速度设定限制, 1：运动受加减速度设定限制
    OD_LOAD_POSITION = (0x009F, None, OD_RO)  # 负载端转过的编码器单圈位置值（count）
    OD_SAVE = (0x00E8, None, OD_NONE)  # 保存, 保存参数设置，写入后等待3s 保存完成，方可断电重启
    OD_THREE_PHASE_CURRENT_ERROR = (0x009F, None, OD_RW)  # 三项电流和误差, 电机的UVW三相电流和误差值（mA）
    OD_W_PHASE_CURRENT = (0x00FE, None, OD_RO)  # 电机的W相电流（mA）
    OD_RS485_COM_ID = (0x00FF, None, OD_RW)  # RS485 COM口的ID号
    OD_POWER_ON = (0x0100, None, OD_RW)  # 电机使能, 0：下使能（电机下电并自动刹车抱闸）, 1：上使能（电机上电并自动释放刹车）
    OD_MOTION_COMPLETE_ERROR = (0x0109, None, OD_RW)  # 定位完成阈值（count）
    OD_MOTION_COMPLETE_TIME = (0x010A, None, OD_RW)  # 定位完成判定时间（ms）
    OD_TARGET_REACH_STATE = (0x010C, None, OD_RO)  # 目标到达状态
    OD_CONTROL_RESOURCE = (0x0112, None, OD_RW)  # 控制源, 0：不使用, 1：EtherCAT, 16：螺丝批
    OD_RESET_LOAD_ENCODER = (0x0114, None, OD_NONE)  # 重置负载端编码器
    OD_ECAT_SET_PID = (0x0124, None, OD_RW)  # 使用总线调节PID, 可否通过ECAT修改位置环、速度环参数
    OD_MAX_TORQUE = (0x0129, None, OD_RW)  # 最大输出力矩, 通过此值设定峰值电流，按持续电流的千分比设定（‰）
    OD_RELEASE_BRAKE = (0x014F, None, OD_NONE)  # 释放刹车
    OD_ANALOG_TYPE = (0x01FD, None, OD_RW)  # 设置模拟量类型为内部使用 TODO 待ZeroErr补充文档
    OD_SET_ANALOG_VALUE = (0x01FE, None, OD_RW)  # 设置模拟量值, 速度模式下为速度值, 力矩模式下为电流值 TODO 待ZeroErr补充文档
    OD_MAX_VELOCITY_LIMIT = (0x0204, None, OD_RW)  # 最大速度限制, 此参数为力矩控制模式的速度限制，此参数下使能状态才能修改（count/s）
    OD_ACTUAL_TORQUE = (0x020D, None, OD_RO)  # 实际扭矩, 此参数仅带扭矩传感器的关节型号（eRobxxxxxxxx-xx-18xT）支持（mNm）


class ICANBusMessage(object):
    """
        Base define of Custom CAN Message
    """
    def __init__(self, uuid=None, message=None):
        # Unique
        self.uuid = uuid
        # Message Content
        self.message = message
        # Is empty messgae or not
        self.empty = False
        if self.uuid is None and self.message is None:
            self.empty = True


class Listener(can.Listener):
    def __init__(self, cob_id, parent):
        super(Listener, self).__init__()
        self.__cob_id = cob_id
        self.__parent = parent
        self.__dpool = {}
        self.__exception = None

    @property
    def dpool(self):
        """
            Data pool of CAN received
        """
        return self.__dpool

    @property
    def exception(self):
        """
            Exception of Listener
        """
        return self.__exception

    def __call__(self, msg: can.Message):
        """
            Call back necessary

            :return:
        """
        self.on_message_received(msg)

    def on_message_received(self, msg):
        """
            CAN message listener

            :return:
        """
        if self.__cob_id == msg.arbitration_id:
            self.__dpool[msg.arbitration_id] = msg

    def on_error(self, exc):
        """
            This method is called to handle any exception in the receive thread.

            :param exc: The exception causing the thread to stop

            :return:
        """
        self.__exception = exc


class CANBusCustom(threading.Thread):
    # Transmit timed out
    TIMEOUT = 5
    # Max Transmit count
    MAX_COUNT = 65536

    def __init__(self, aid, bus: can.interface.BusABC, notifier: can.Notifier):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Arbitration Id
        self.__send_cob_id = 0x640 + aid
        self.__recv_cob_id = 0x5C0 + aid
        # CAN messgae listener
        self.__listener = None
        # CAN bus handle
        self.__bus = bus
        # CAN bus notifier
        self.__notifier = notifier
        # Transmit queue
        self.__send_queue = queue.Queue()
        self.__recv_pool = dict()
        # Flag
        self.__is_active = False
        # uuid count
        self.__count = 0

    @property
    def bus(self):
        return self.__bus

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def run(self) -> None:
        """
            Main loop

            :return:
        """
        self.__is_active = True
        while self.__is_active:
            # Get message from queue
            msg = self.__send_queue.get()
            # assert isinstance(msg, ICANBusMessage)
            # Check data valid
            if msg.empty:
                self.__is_active = False
                break
            else:
                try:
                    # Send message and check return
                    self.__bus.send(msg.message, timeout=self.TIMEOUT)
                    # Wait for receiving message
                    timeout = time.monotonic() + self.TIMEOUT
                    while True:
                        if time.monotonic() > timeout:
                            raise Exception("timed out")
                        if self.__recv_cob_id in self.__listener.dpool:
                            if self.__listener.dpool[self.__recv_cob_id].timestamp >= msg.message.timestamp:
                                self.__recv_pool[msg.uuid] = self.__listener.dpool[self.__recv_cob_id]
                                self.__listener.dpool.pop(self.__recv_cob_id)
                                break
                        time.sleep(0.005)
                except Exception as err:
                    self.__recv_pool[msg.uuid] = err

    def initialize(self):
        """
            Initialize ZeroErr custom.
            Register notifier and start thread.

            :return:
        """
        # CAN messgae listener
        self.__listener = Listener(self.__recv_cob_id, self)
        # Add notifier
        self.__notifier.add_listener(self.__listener)
        # Start thread
        self.start()

    def shutdown(self):
        """
            Finalize ZeroErr custom.
            Clear queue and shutdown communication bus.

            :return:
        """
        # Clear transmit queue and pool
        self.__send_queue.empty()
        self.__recv_pool.clear()
        # Stop thread
        empty_msg = ICANBusMessage()
        self.__send_queue.put(empty_msg)
        # # Stop notifier
        # if self.__notifier is not None:
        #     self.__notifier.stop()
        # # Shutdown CAN bus
        # if self.__bus is not None:
        #     self.__bus.shutdown()
        # Wait for thread stop
        self.join()

    def transmit(self, od, value=None):
        """
            Transmit message.
            Write or read value base Object dictionary.

            :param od: Object dictionary
            :param value: parameter value

            :return: Value of object dictionary
        """
        # Check listener status
        if self.__listener.exception is not None:
            raise self.__listener.exception
        # Generate data
        data = list()
        (index, subindex, operation) = od
        data.extend(write_multi_int(index, byte_num=2))
        if subindex is not None:
            data.extend(write_multi_int(subindex, byte_num=2))
        if operation == OD.OD_RW:
            if value is not None:
                data.extend(write_multi_int(value, byte_num=4))
        else:
            if value is not None:
                raise Exception("This object dictionary is Read Only or '-'")
        # Generate CAN bus message
        transmit_uuid = self.get_uuid()
        transmit_msg = can.Message(timestamp=time.monotonic(),
                                   arbitration_id=self.__send_cob_id,
                                   data=data, is_extended_id=False)
        message = ICANBusMessage(transmit_uuid, transmit_msg)
        # Put into send queue
        self.__send_queue.put(message)
        # Check return
        response = None
        while self.__is_active:
            if transmit_uuid in self.__recv_pool:
                # Receive and pop data
                recv = copy.deepcopy(self.__recv_pool[transmit_uuid])
                self.__recv_pool.pop(transmit_uuid)
                # Receive data is CAN message
                if isinstance(recv, can.Message):
                    recv = recv.data.hex().upper()
                    raw_recv = list()
                    for i in range(0, len(recv), 2):
                        raw_recv.append(int(recv[i: i + 2], base=16))
                    recv = raw_recv
                    if recv[-1] == 0x80:
                        raise Exception("Transmit message failed")
                    elif recv[-1] == 0x3E:
                        response = read_multi_int(recv[:-1])
                        return response
                    else:
                        raise Exception("Format error")
                # Receive data is Exception
                elif isinstance(recv, Exception):
                    raise recv
                else:
                    raise Exception("Unexpected return")
            time.sleep(0.005)

    def get_uuid(self):
        self.__count += 1
        self.__count = self.__count % self.MAX_COUNT
        return self.__count


if __name__ == "__main__":
    import random
    import datetime
    # def get_position():
    #     time.sleep(0.1)
    #     print(zero_err.transmit([0x00, 0x08]))
    #
    # def get_position1():
    #     print(zero_err1.transmit([0x00, 0x08]))

    bus = can.interface.Bus(channel="PCAN_USBBUS1", interface='pcan', bitrate=1000000)
    # CAN bus notifier
    notifier = can.Notifier(bus, [])

    zero_err = CANBusCustom(0x0B, bus, notifier)
    zero_err.initialize()
    # # zero_err1 = ZeroErrCustom(0x0A, bus, notifier)
    # # threading.Thread(target=get_position).start()
    # running = True
    # while running:
    #     input()
    #     print(zero_err.transmit(OD.OD_ACTUAL_POSITION))
    #     # threading.Thread(target=get_position).start()
    #     # threading.Thread(target=get_position1).start()

    zero_err.transmit(OD.OD_OPERATION_MODE, 3)
    zero_err.transmit(OD.OD_MOTION_MODE, 1)
    zero_err.transmit(OD.OD_PROFILE_ACCELERATION, 55660)
    zero_err.transmit(OD.OD_PROFILE_DECELERATION, 55660)
    zero_err.transmit(OD.OD_PROFILE_VELOCITY, 55660)
    zero_err.transmit(OD.OD_POWER_ON, 1)
    zero_err.transmit(OD.OD_RELATIVE_POSITION, 0)

    timeout = time.monotonic() + 28800
    cnt = 0
    print("测试开始：%s" % datetime.datetime.now())
    while True:
        cnt += 1
        if time.monotonic() > timeout:
            print("测试结束，完成时间：%s" % datetime.datetime.now())
            break
        position = random.randint(0, 524287)
        print("Motion 1 开始, 运动到位置：%s, 时间：%s" % (position, datetime.datetime.now()))
        zero_err.transmit(OD.OD_TARGET_POSITION, position)
        zero_err.transmit(OD.OD_MOTION_START)
        while True:
            state = zero_err.transmit(OD.OD_TARGET_REACH_STATE)
            if state == 4:
                break
            time.sleep(0.5)
        position = random.randint(0, 524287)
        print("Motion 2 开始, 运动到位置：%s, 时间：%s" % (position, datetime.datetime.now()))
        zero_err.transmit(OD.OD_TARGET_POSITION, position)
        zero_err.transmit(OD.OD_MOTION_START)
        while True:
            state = zero_err.transmit(OD.OD_TARGET_REACH_STATE)
            if state == 4:
                break
            time.sleep(0.5)
        position = random.randint(0, 524287)
        print("Motion 3 开始, 运动到位置：%s, 时间：%s" % (position, datetime.datetime.now()))
        zero_err.transmit(OD.OD_TARGET_POSITION, position)
        zero_err.transmit(OD.OD_MOTION_START)
        while True:
            state = zero_err.transmit(OD.OD_TARGET_REACH_STATE)
            if state == 4:
                break
            time.sleep(0.5)
        position = random.randint(0, 524287)
        print("Motion 4 开始, 运动到位置：%s, 时间：%s" % (position, datetime.datetime.now()))
        zero_err.transmit(OD.OD_TARGET_POSITION, position)
        zero_err.transmit(OD.OD_MOTION_START)
        while True:
            state = zero_err.transmit(OD.OD_TARGET_REACH_STATE)
            if state == 4:
                break
            time.sleep(0.5)
        print("测试%s轮，完成时间：%s" % (cnt, datetime.datetime.now()))



