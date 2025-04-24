# -*- coding: utf-8 -*-
import time
import threading
import queue
import copy
import struct

# Local Thirdparty
from SitePackages import can


# /********************************************************************************************************************/
# /*********************************************      Drempower CAN     ***********************************************/
# /********************************************************************************************************************/
DATA_TYPES = {'f': 0, 'u16': 1, 's16': 2, 'u32': 3, 's32': 4}

PROPERTY_ADDRESSS = {
    #     #
    'dr.voltage': 1,  # 只读
    'dr.i': 2,  # 只读
    # config. #
    # can. #
    'can.error': 20001,  # 只读
    # can.config. #
    'dr.can.config.baud_rate': 21001,  # CAN波特率
    'dr.can.config.enable_state_feedback': 22001,  # 是否开启CAN实时状态反馈
    # dr. #
    'dr.error': 30001,  # 只读
    'dr.current_state': 30002,  # 只读
    'dr.requested_state': 30003,  # 设置运行状态
    'dr.version_date': 30004,  # 版本日期，版本号为 231207 及以后版本可用
    # dr.config. #
    'dr.config.can_id': 31001,  # CAN总线节点 ID 号
    # CAN总线实时状态反馈时间间隔，默认为 2，单位 ms，当总线中不同 ID 号关节数量为 n 时，需将该值设置为 2n
    'dr.config.state_feedback_rate_ms': 31002,
    'dr.config.product_model': 31003,  # 产品型号（只读）
    # dr.config. #
    'dr.config.enable_angle_limit': 31201,  # 是否开启角度限制属性，默认不开启
    'dr.config.angle_min': 31202,  # 最小角度限位 默认为-180°
    'dr.config.angle_max': 31203,  # 最大角度限位 默认为180°
    'dr.config.gear_ratio': 31204,  # 只读 减速比
    'dr.config.stall_current_limit': 31205,  # 堵转电流
    'dr.config.enable_crash_detect': 31206,  # 是否开启碰撞检测，默认开启
    'dr.config.crash_detect_sensitivity': 31207,  # 碰撞检测灵敏度，该值需大于 0，越小越灵敏
    # 是否开启多圈计数角度限制，超出该限制关节将无法记住重启前的角度，若关闭该限制则务必将编码器供电线拔掉，即默认系统不需要关机后零点位置
    'dr.config.enable_encoder_circular_limit': 31208,
    # dr.controller. #
    'dr.controller.error': 32001,  # 只读
    'dr.controller.position_done': 32002,  # 只读
    'dr.controller.position_precision': 32003,  # 判定运动到位的定位精度，版本号为 231207 及以后版本可用
    # dr.controller.config. #
    'dr.controller.config.enable_speed_limit': 32101,  # 是否启用转速限制，默认启用
    'dr.controller.config.angle_gain': 32102,  # 位置增益
    'dr.controller.config.speed_gain': 32103,  # 转速增益
    'dr.controller.config.speed_integrator_gain': 32104,  # 转速积分增益
    'dr.controller.config.speed_limit': 32105,  # 最大限制转速，此处转速为电机转速，输出端需要考虑减速比
    # 超出最大转速的忍耐度，比如设定为 1.2 时表示当转速超过设定的最大转速值的 1.2 倍才会触发 超速错误
    'dr.controller.config.speed_limit_tolerance': 32106,
    'dr.controller.config.inertia': 32107,  # 负载转动惯量 默认为0
    'dr.controller.config.input_filter_bandwidth': 32108,  # 输入滤波带宽，反应外部控制信号输入的快慢
    # dr.motor. #
    'dr.motor.error': 33001,  # 只读
    # dr.motor.config. #
    'dr.motor.config.pole_pairs': 33101,  # 只读
    'dr.motor.config.phase_inductance': 33102,  # 只读
    'dr.motor.config.phase_resistance': 33103,  # 只读
    'dr.motor.config.torque_constant': 33104,  # 只读
    'dr.motor.config.current_limit': 33105,  # 最大电流限制
    # 最大电流限制忍耐度，如：此值设置为 3 表示当关节电流超过限制电流 3A 时停止关节并报错
    'dr.motor.config.current_limit_margin': 33106,
    'dr.motor.config.torque_limit': 33107,  # 最大力矩限制，该限制值对象是电机，输出端需乘减速比
    'dr.motor.config.current_control_bandwidth': 33108,  # 电流控制带宽
    # dr.motor.current_control. #
    'dr.motor.Iq_measured': 33201,  # 只读 FOC Q轴电流
    'dr.motor.Id_measured': 33202,  # 只读 FOC D轴电流
    # dr.encoder. #
    'dr.encoder.error': 34001,  # 只读
    'dr.encoder.abs_output': 34002,  # 只读
    'dr.encoder.config.pos_zero': 34003,
    'dr.encoder.abs_angle_power_on': 34004,
    'dr.encoder.abs_turns_power_on': 34005,
    'dr.encoder.sign_turns': 34006,

    'dr.encoder.pos_zero_output': 34101,  # 只读 设置零点后输出轴编码器零位值（中空关节专属）
    'dr.encoder.abs_pos_power_on': 34102,  # 只读 刚启动时读取到的输出轴编码器值（中空关节专属）
    'dr.encoder.first_half_T': 34103,  # 中空关节绝对位置误差的前半个周期长度（中空关节专属）
    'dr.encoder.first_half_M': 34104,  # 中空关节绝对位置误差的前半个周期幅值（中空关节专属）
    'dr.encoder.second_half_M': 34105,  # 中空关节绝对位置误差的后半个周期幅值（中空关节专属）
    'dr.encoder.intercept': 34106,  # 中空关节绝对位置误差截距（中空关节专属）
    'dr.encoder.first_half_up': 34107,  # 中空关节绝对位置误差的前半个周期幅值是否向上，是则为 1 否则为 0（中空关节专属）
    # dr.board_temperature. #
    'dr.board_temperature.error': 36001,  # 只读
    'dr.board_temperature': 36002,  # 只读
    # dr.board_temperature.config. #
    'dr.board_temperature.config.enabled': 36103,  # 是否开启驱动板温度保护，默认开启
    'dr.board_temperature.config.temp_limit_lower': 36104,  # 驱动板温度保护下限，即开始进行保护的温度
    'dr.board_temperature.config.temp_limit_upper': 36105,  # 驱动板温度保护上限，即完全保护待机的温度
    # dr.motor_temperature. #
    'dr.motor_temperature.error': 37001,  # 只读
    'dr.motor_temperature': 37002,  # 只读
    # dr.motor_temperature.config. #
    'dr.motor_temperature.config.enabled': 37101,  # 是否开启电机温度保护，默认开启
    'dr.motor_temperature.config.temp_limit_lower': 37102,  # 电机温度保护下限，即开始进行保护的温度，一般不宜超过80℃
    'dr.motor_temperature.config.temp_limit_upper': 37103,  # 电机温度保护上限，即完全保护待机的温度
    # dr.output_shaft. #
    'dr.output_shaft.angle': 38001,  # 只读
    'dr.output_shaft.speed': 38002,  # 只读
    'dr.output_shaft.torque': 38003,  # 只读
    'dr.output_shaft.angle_min': 38004,  # 输出轴最小临时角度限位，默认为-180°
    'dr.output_shaft.angle_max': 38005,  # 输出轴最大临时角度限位，默认为180°
    'dr.output_shaft.enable_angle_limit': 38006,  # 是否开启输出端临时角度限位，默认不开启
}

PROPERTY_TYPE = {
    #     #
    'dr.voltage': 'f',  # 只读
    'dr.i': 'f',  # 只读
    # can. #
    'can.error': 'u32',
    # can.config. #
    'dr.can.config.baud_rate': 'u32',
    'dr.can.config.enable_state_feedback': 'u32',
    # dr. #
    'dr.error': 'u32',
    'dr.current_state': 'u32',
    'dr.requested_state': 'u32',
    'dr.version_date': 'u32',  # 版本日期
    # dr.config. #
    'dr.config.can_id': 'u32',
    'dr.config.state_feedback_rate_ms': 'u32',
    'dr.config.product_model': 'u32',
    'dr.config.enable_angle_limit': 'u32',
    'dr.config.angle_min': 'f',
    'dr.config.angle_max': 'f',
    'dr.config.gear_ratio': 'f',
    'dr.config.stall_current_limit': 'f',
    'dr.config.enable_crash_detect': 'u32',
    'dr.config.crash_detect_sensitivity': 'f',
    'dr.config.enable_encoder_circular_limit': 'u32',
    # dr.controller. #
    'dr.controller.error': 'u32',
    'dr.controller.position_done': 'u32',
    'dr.controller.position_precision': 'f',  # 判定运动到位的定位精度
    # dr.controller.config. #
    'dr.controller.config.enable_gain_scheduling': 'u32',
    'dr.controller.config.enable_speed_limit': 'u32',
    'dr.controller.config.angle_gain': 'f',
    'dr.controller.config.speed_gain': 'f',
    'dr.controller.config.speed_integrator_gain': 'f',
    'dr.controller.config.speed_limit': 'f',
    'dr.controller.config.speed_limit_tolerance': 'f',
    'dr.controller.config.inertia': 'f',
    'dr.controller.config.input_filter_bandwidth': 'f',
    # dr.motor. #
    'dr.motor.error': 'u32',
    # dr.motor.config. #
    'dr.motor.config.pole_pairs': 's32',
    'dr.motor.config.phase_inductance': 'f',
    'dr.motor.config.phase_resistance': 'f',
    'dr.motor.config.torque_constant': 'f',
    'dr.motor.config.current_limit': 'f',
    'dr.motor.config.current_limit_margin': 'f',
    'dr.motor.config.torque_limit': 'f',
    'dr.motor.config.current_control_bandwidth': 'f',
    # dr.motor.current_control. #
    'dr.motor.Iq_measured': 'f',
    'dr.motor.Id_measured': 'f',
    # dr.encoder. #
    'dr.encoder.error': 'u32',
    'dr.encoder.abs_output': 's32',
    'dr.encoder.config.pos_zero': 'u32',
    'dr.encoder.abs_angle_power_on': 'u32',
    'dr.encoder.abs_turns_power_on': 's32',
    'dr.encoder.sign_turns': 'u32',

    'dr.encoder.pos_zero_output': 's32',
    'dr.encoder.abs_pos_power_on': 's32',
    'dr.encoder.first_half_T': 'f',
    'dr.encoder.first_half_M': 'f',
    'dr.encoder.second_half_M': 'f',
    'dr.encoder.intercept': 'f',
    'dr.encoder.first_half_up': 'u32',
    # dr.board_temperature. #
    'dr.board_temperature.error': 'u32',
    'dr.board_temperature': 'f',
    # dr.board_temperature.config. #
    'dr.board_temperature.config.enabled': 'u32',
    'dr.board_temperature.config.temp_limit_lower': 'f',
    'dr.board_temperature.config.temp_limit_upper': 'f',
    # dr.motor_temperature. #
    'dr.motor_temperature.error': 'u32',
    'dr.motor_temperature': 'f',
    # dr.motor_temperature.config. #
    'dr.motor_temperature.config.enabled': 'u32',
    'dr.motor_temperature.config.temp_limit_lower': 'f',
    'dr.motor_temperature.config.temp_limit_upper': 'f',
    # dr.output_shaft. #
    'dr.output_shaft.angle': 'f',
    'dr.output_shaft.speed': 'f',
    'dr.output_shaft.torque': 'f',
    'dr.output_shaft.angle_min': 'f',
    'dr.output_shaft.angle_max': 'f',
    'dr.output_shaft.enable_angle_limit': 'u32',
}


class ICANBusMessage(object):
    """
        Base define of Custom CAN Message
    """
    def __init__(self, uuid=None, message=None, no_response=True):
        # Unique
        self.uuid = uuid
        # Message Content
        self.message = message
        # No response
        self.no_response = no_response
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


class DrempowerCAN(threading.Thread):
    # Transmit timed out
    TIMEOUT = 1
    # Max Transmit count
    MAX_COUNT = 65536

    def __init__(self, aid, bus: can.interface.BusABC, notifier: can.Notifier):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Arbitration Id
        self.__send_cob_id = aid
        self.__recv_cob_id = ((aid << 5) + 0x1E) & 0xFF  # 消息返回ID号：CAN-ID右移5位 + 命令码0x1E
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

    @staticmethod
    def format_data(data, dformat, ftype):
        # Transform data format string to data format list
        dformat_list = dformat.split()
        rdata = []
        if ftype == 'decode' and len(data) == 8:
            p = 0
            for f in dformat_list:
                s_f = []
                if f == 'f':
                    s_f = [4, 'f']
                elif f == 'u16':
                    s_f = [2, 'H']
                elif f == 's16':
                    s_f = [2, 'h']
                elif f == 'u32':
                    s_f = [4, 'I']
                elif f == 's32':
                    s_f = [4, 'i']
                ba = bytearray()
                if len(s_f) == 2:
                    for i in range(s_f[0]):
                        ba.append(data[p])
                        p += 1
                    rdata.append(struct.unpack(s_f[1], ba)[0])
                else:
                    raise Exception('Unkown format in decode: %s' % f)
            return rdata
        elif ftype == 'encode' and len(dformat_list) == len(data):
            for i in range(len(dformat_list)):
                f = dformat_list[i]
                s_f = []
                if f == 'f':
                    s_f = [4, 'f']
                elif f == 'u16':
                    s_f = [2, 'H']
                elif f == 's16':
                    s_f = [2, 'h']
                elif f == 'u32':
                    s_f = [4, 'I']
                elif f == 's32':
                    s_f = [4, 'i']
                if len(s_f) == 2:
                    bs = struct.pack(s_f[1], data[i])
                    for j in range(s_f[0]):
                        rdata.append(bs[j])
                else:
                    raise Exception('Unkown format in encode: %s' % f)
            if len(rdata) < 8:
                for i in range(8 - len(rdata)):
                    rdata.append(0x00)
            return rdata
        else:
            raise Exception("Unknow data format or format type")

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
                    if not msg.no_response:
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
            Initialize CAN custom.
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
            Finalize CAN custom.
            Clear queue and shutdown communication bus.

            :return:
        """
        # Clear transmit queue and pool
        self.__send_queue.empty()
        self.__recv_pool.clear()
        # Stop thread
        empty_msg = ICANBusMessage()
        self.__send_queue.put(empty_msg)
        # Wait for thread stop
        self.join()

    def transmit(self, cmd, data, no_return=True):
        """
            Transmit message.
            Write or read value base Object dictionary.

            :param cmd: Command code for arbitration id remap
            :param data: Message data
            :param no_return: Not return data

            :return: Value of object dictionary
        """
        # Check listener status
        if self.__listener.exception is not None:
            raise self.__listener.exception
        # Remap arbitration id
        cob_id = ((self.__send_cob_id << 5) + cmd) & 0xFF  # 消息返回ID号：CAN-ID右移5位 + 命令码
        # Generate CAN bus message
        transmit_uuid = self.get_uuid()
        transmit_msg = can.Message(timestamp=time.monotonic(),
                                   arbitration_id=cob_id,
                                   data=data, is_extended_id=False)
        message = ICANBusMessage(transmit_uuid, transmit_msg, no_return)
        # Put into send queue
        self.__send_queue.put(message)
        # Check return
        if not no_return:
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
                        return raw_recv
                    # Receive data is Exception
                    elif isinstance(recv, Exception):
                        raise recv
                    else:
                        raise Exception("Unexpected return")
                time.sleep(0.05)

    def get_uuid(self):
        self.__count += 1
        self.__count %= self.MAX_COUNT
        return self.__count

    # ///////////////////////////////////////////////////////////
    # API function declarations
    # ///////////////////////////////////////////////////////////
    def set_mode(self, mode):
        """
            设置一体化关节模式。
            设置一体化关节进入不同的控制模式。

            :param mode：一体化关节模式编号，
                    mode=1：待机模式，一体化关节卸载
                    mode=2：闭环控制模式，运动控制函数必须在闭环控制模式下才能进行控制。（一体化关节上电后的默认模式）
        """
        self.write_property('dr.requested_state', value=mode)

    def set_zero_position(self):
        """
            设置一体化关节零点角度函数
            设置当前角度为一体化关节输出轴零点，设置完后当前角度为 0 度，重启后保存。
            注：
                (1) 最好在修改其他参数前使用该函数，因该函数中包含 self.save_config() 函数，会将其他参数一并保存。
                (2) 建议在无负载的情况下执行此命令，否则可能造成关节短暂卸载
        """
        data = self.format_data([0x05], 'u32', 'encode')
        self.transmit(cmd=0x08, data=data)
        time.sleep(1)
        # 使用write_to_flash保存零点偏移量
        data = self.format_data([0x24], 'u32', 'encode')
        self.transmit(cmd=0x08, data=data)

    def set_angle(self, angle=0, speed=0, param=0, mode=0):
        """
            单个一体化关节角度控制函数
            控制指定 ID 编号的一体化关节按照指定的转速转动到指定的角度（绝对角度，相对于用户设定的零点角度）。
            Note：在 mode=1 梯形轨迹模式中，speed 和 accel 都要大于 0；mode=0 时 speed 不起作用。

            :param angle：一体化关节绝对角度（°）
            :param speed：一体化关节转速（r/min），具体含义由 mode 的取值决定。
                            mode=1：目标转速；
                            mode=0/2：前馈转速（r/min）
            :param param：运动参数，由 mode 取值决定，
                            mode=0：角度输入滤波带宽（<300）；
                            mode=1：启动和停止阶段角加转速（r/min/s）；
                            mode=2：前馈力矩 torque（Nm）。
            :param mode：角度控制模式，一体化关节支持三种角度控制模式，由 mode 取值决定，
                            mode=0：轨迹跟踪模式，适合多个轨迹点输入后进行平滑控制，角度输入滤波带宽参数需设置为指令发送频率的一半；
                            mode=1：梯形轨迹模式，这种模式下可以指定运动过程中的目标转速和启停加转速；
                            mode=2：前馈控制模式，这种模式下的 speed 和 torque 分别为前馈控制量。
                            前馈控制在原有 PID 控制基础上加入转速和力矩前馈，提高系统的响应特性和减少静态误差。
        """
        factor = 0.01
        if mode == 0:
            f_angle = angle
            s16_speed = int((abs(speed)) / factor)
            if param > 300:
                raise Exception("input_filter_width = " + str(param) + ", which is too big and resized to 300")
            s16_width = int(abs(param / factor))
            data = self.format_data([f_angle, s16_speed, s16_width], 'f s16 s16', 'encode')
            self.transmit(cmd=0x19, data=data)
        elif mode == 1:
            if speed > 0 and param > 0:
                f_angle = angle
                s16_speed = int((abs(speed)) / factor)
                s16_accel = int((abs(param)) / factor)
                data = self.format_data([f_angle, s16_speed, s16_accel], 'f s16 s16', 'encode')
                self.transmit(cmd=0x1A, data=data)
            else:
                raise Exception("speed and accel must be more than 0")
        elif mode == 2:
            f_angle = angle
            s16_speed_ff = int(speed / factor)
            s16_torque_ff = int(param / factor)
            data = self.format_data([f_angle, s16_speed_ff, s16_torque_ff], 'f s16 s16', 'encode')
            self.transmit(cmd=0x1B, data=data)

    # 相对角度控制
    def step_angle(self, angle=0, speed=0, param=0, mode=0):
        """
            单个一体化关节相对角度控制函数。
            控制指定编号的一体化关节按照指定的转速相对转动指定的角度（相对角度，相对于发送该指令时的角度）。
            Note：在 mode=1 梯形轨迹模式中，speed 和 accel 都要大于 0；mode=0 时 speed 不起作用。

            :param angle：一体化关节相对角度（°）
            :param speed：指定转速（r/min），由 mode 取值决定：
                mode=1，目标转速；
                mode=0/2, 前馈转速（r/min）。
            :param param：运动参数，由 mode 取值决定，
                mode=0，角度输入滤波带宽（<300）；
                mode=1，启动和停止阶段加转速（r/min/s）；
                mode=2，前馈力矩 torque（Nm）。
            :param mode：角度控制模式，一体化关节支持三种角度控制模式，由 mode 取值决定，
                mode=0：轨迹跟踪模式，适合多个轨迹点输入后进行平滑控制，角度输入滤波带宽参数需设置为指令发送频率的一半；
                mode=1：梯形轨迹模式，这种模式下可以指定运动过程中的目标转速和启停加转速；
                mode=2：前馈控制模式，这种模式下的 speed 和 torque 分别为前馈控制量，前馈控制在原有PID控制基础上加入转速和力矩前馈，
                        提高系统的响应特性和减少静态误差。
        """
        factor = 0.01
        if mode == 0:
            f_angle = angle
            s16_speed = int((abs(speed)) / factor)
            if param > 300:
                raise Exception("input_filter_width = " + str(param) + ", which is too big and resized to 300")
            s16_width = int(abs(param / factor))
            data = self.format_data([f_angle, s16_speed, s16_width], 'f s16 s16', 'encode')
            self.transmit(cmd=0x0C, data=data)
            data = self.format_data([0x11, 0x01], 'u32 u16', 'encode')
            self.transmit(cmd=0x08, data=data)
        elif mode == 1:
            if speed > 0 and param > 0:
                f_angle = angle
                s16_speed = int((abs(speed)) / factor)
                s16_accel = int((abs(param)) / factor)
                data = self.format_data([f_angle, s16_speed, s16_accel], 'f s16 s16', 'encode')
                self.transmit(cmd=0x0C, data=data)
                data = self.format_data([0x11, 0x01], 'u32 u16', 'encode')
                self.transmit(cmd=0x08, data=data)
            else:
                raise Exception("speed and accel must be more than 0")
        elif mode == 2:
            f_angle = angle
            s16_speed_ff = int(speed / factor)
            s16_torque_ff = int(param / factor)
            data = self.format_data([f_angle, s16_speed_ff, s16_torque_ff], 'f s16 s16', 'encode')
            self.transmit(cmd=0x0C, data=data)
            order_num = 0x12
            data = self.format_data([order_num, 1], 'u32 u16', 'encode')
            self.transmit(cmd=0x08, data=data)

    # 单个关节自适应绝对角度控制
    def set_angle_adaptive(self, angle=0, speed=0, torque=0):
        """
            单个一体化关节角度自适应函数。

            控制指定 ID 编号的一体化关节按照限定的转速和力矩转动到指定的角度（绝对角度，相对于用户设定的零点角度）。
            注：当设置的转速相对于力矩过大，或力矩相对于转速过小，则关节无法在短时间内提供足够的加速度使得转速将为 0，
            此时若关节未遇阻力会出现在目标角度过冲现象，此为物理规律，暂时没有好的解决办法

            :param angle：一体化关节角度（°）。
            :param speed：限定转速值（r/min）。
            :param torque：限定力矩值（Nm)。
        """
        factor = 0.01
        f_angle = angle
        s16_speed = int((abs(speed)) / factor)
        s16_torque = int(abs(torque / factor))
        data = self.format_data([f_angle, s16_speed, s16_torque], 'f s16 s16', 'encode')
        self.transmit(cmd=0x0B, data=data)

    # 单个关节阻抗控制
    def impedance_control(self, angle=0, speed=0, tff=0, kp=0, kd=0):
        """
            单个一体化关节阻抗控制函数。
            对指定 ID 编号的一体化关节进行阻抗控制。该函数执行结束后关节会停在目标角度 angle，并对外表现出一定柔性。

            Note：该函数直接控制关节输出力矩，其目标输出力矩计算公式如下：
                  torque = kp*( angle – angle_) + tff + kd*(speed – speed_)
                  其中 angle_ 和 speed_ 分别为输出轴当前实际角度（°）和当前实际转速（r/min）, kp 和 kd 为刚度系数和阻尼系数。

             :param angle：一体化关节目标角度（°）。
             :param speed：一体化关节目标转速（r/min）。
             :param tff：前馈力矩（Nm)。
             :param kp：角度刚度系数（Nm/°），需大于 0。
             :param kd：转速阻尼系数（Nm/(r/min)），需大于 0。
        """
        factor = 0.001
        kp = abs(kp)
        kd = abs(kd)
        if kp > 20:
            kp = 20  # 限制系数，否则带载时容易震动
        if kd > 20:
            kd = 20
        if kp != 0:
            angle_set = int((- kd * speed - tff) / kp + angle)
        else:
            print("机器人中关节不允许不间断连续旋转")
            return False
        self.preset_angle(angle=angle_set, t=speed, param=tff, mode=2)
        data = self.format_data([0x15, int(kp / factor), int(kd / factor)], 'u32 s16 s16', 'encode')
        self.transmit(cmd=0x08, data=data)

    # 单个关节运动助力
    def motion_aid(self, angle=0, speed=0, angle_err=0, speed_err=0, torque=0):
        """
            单个一体化关节运动跟随与助力函数。
            指定 ID 编号的一体化关节进行运动跟随与助力。
            当关节在停止状态下检测到角度差 angle_err 和转速差 speed_err 时向目标角度 angle 方向提供力矩大小为 torque 的助力，
            并在到达 angle 后停止并保持位置。
            注：
              a、当助力与外部驱动力之和大于阻力，关节会持续转动；
              b、当助力与外部驱动力之和小于阻力，关键开始减速，当转速小于 2 倍转速差值 speed_err 时，关节停止输出助力；
              c、一般情况下，该功能为人进行助力，强烈建议用户将助力力矩设置在人力所能及的范围内，即人力可使关节停止转动；
              d、若必须设置超出人力的力矩，则必须在合理位置设置牢固的机械限位，以避免超出运动范围给人或物体带来损伤。

            :param angle: 目标角度（°），即助力目标角度，该值减去关节当前角度即为助力行程，目标角度范围为 -300~300°。
            :param speed：限定转速（r/min），即助力的限定转速，防止助力力矩引起的一直加速导致转速过快。
            :param angle_err：角度差值（°），表示运动跟随与助力的角度灵敏度。
            :param speed_err：转速差值（r/min），表示运动跟随与助力的转速灵敏度。
            :param torque：助力力矩（Nm)。
        """
        factor = 0.01
        if angle < -300 or angle > 300:
            raise Exception("助力角度超出范围，允许范围为 -300°~300°，请检查")
        data = self.format_data(
            [int(angle / factor), int(angle_err / factor), int(speed_err / factor), int(torque / factor)],
            's16 u16 u16 s16', 'encode')
        self.transmit(cmd=0x0D, data=data)
        self.set_speed_adaptive(speed_adaptive=speed)

    # 检查并等待单个关节运动到位
    def position_done(self):
        """
            检查并等待单个一体化关节在梯形轨迹模式下是否运动到位函数。
            检查并等待单个一体化关节是否转动到指定角度。
            该函数支持以下三种角度控制模式：
                梯形轨迹模式，mode=1
                前馈模式，mode=2
                自适应模式下，set_angle_adaptive()
        """
        prop = 'dr.controller.position_done'
        if prop not in PROPERTY_ADDRESSS.keys():
            raise Exception("Unknow property address: %s" % prop)
        if prop not in PROPERTY_TYPE.keys():
            raise Exception("Unknow property type: %s" % prop)

        address = PROPERTY_ADDRESSS[prop]
        data_type = PROPERTY_TYPE[prop]
        data = self.format_data([address, DATA_TYPES[data_type]], 'u16 u16', 'encode')
        result = self.transmit(cmd=0x1E, data=data, no_return=False)
        return self.format_data(result, 'u16 u16 ' + data_type, 'decode')[-1]

    # 转速控制
    def set_speed(self, speed=10, param=0, mode=1):
        """
            单个一体化关节转速控制函数。
            控制指定 ID 编号的一体化关节按照指定的转速连续整周转动（转动到关节支持的极限角度后自动停止）。
            Note:
                在 mode!=0，即匀加速模式下，如果目标角加速度设置为 0，则一体化关节转速将保持当前值不变。

            :param speed：目标转速（r/min）。
            :param param：运动参数，由 mode 取值决定，
                    mode=0，前馈力矩（Nm)；
                    mode!=0，或目标加转速（r/min/s）。
            :param mode：控制模式选择，由 mode 取值决定：
                    mode=0，转速直接控制模式，将一体化关节目标转速直接设为 speed；
                    mode!=0，匀加速控制模式，一体化关节将按照目标角加速变化到 speed。
        """
        factor = 0.01
        f_speed = speed
        if mode == 0:
            s16_torque = int(param / factor)
            if f_speed == 0:
                s16_torque = 0
            u16_input_mode = 1
            data = self.format_data([f_speed, s16_torque, u16_input_mode], 'f s16 u16', 'encode')
        else:
            s16_ramp_rate = int(param / factor)
            u16_input_mode = 2
            data = self.format_data([f_speed, s16_ramp_rate, u16_input_mode], 'f s16 u16', 'encode')
        self.transmit(cmd=0x1C, data=data)

    # 力矩控制
    def set_torque(self, torque=0.1, param=0, mode=1):
        """
            单个一体化关节力矩（电流）闭环控制函数。
            控制指定 ID 编号的一体化关节输出指定的力矩（Nm），若阻力不足以抵抗该力矩，则关节会持续转动（转动到关节支持的极限角度后自动停止）。
            Note：
                在 mode!=0，即力矩匀速增加模式下，如果目标单位时间增量设置为 0，则一体化关节输出力矩将保持当前值不变。

            :param torque：目标力矩（Nm）。
            :param param：运动参数，由 mode 取值决定：
                    mode=0，参数不起作用；
                    mode!=0，力矩在单位时间内的增量（Nm/s）。
            :param mode：控制模式选择，由 mode 取值决定：
                    mode=0，力矩直接控制模式，将一体化关节目标转速直接设为 torque；
                    mode!=0，力矩匀速增加模式，一体化关节将按照指定的单位时间内的增量匀速变化到 torque。
        """
        factor = 0.01
        f_torque = torque
        if mode == 0:
            u16_input_mode = 1
            s16_ramp_rate = 0
        else:
            u16_input_mode = 6
            s16_ramp_rate = int(param / factor)
        data = self.format_data([f_torque, s16_ramp_rate, u16_input_mode], 'f s16 u16', 'encode')
        self.transmit(cmd=0x1D, data=data)

    # 急停
    def estop(self):
        """
            急停函数
            控制一体化关节紧急停止。如果想控制多个关节同时急停.
        """
        data = self.format_data([0x06], 'u32', 'encode')
        self.transmit(cmd=0x08, data=data)

    # 读取关节当前角度
    def get_angle(self):
        """
            读取一体化关节当前角度（°）。
            读取一体化关节当前角度，单位为度（°）。
        """
        return self.get_property('dr.output_shaft.angle')

    # 读取当前转速
    def get_speed(self):
        """
            读取一体化关节当前转速（r/min）。
            读取一体化关节当前转速，单位为转每分钟（r/min）。
        """
        return self.get_property('dr.output_shaft.speed')

    # 读取力矩大小及方向
    def get_torque(self):
        """
            读取一体化关节当前力矩（Nm）。
            读取一体化关节当前输出力矩，单位为牛米（Nm）。
        """
        return self.get_property('dr.output_shaft.torque')

    # 读取一体化关节当前电压及电流
    def get_current(self):
        """
            读取一体化关节的当前电流。
            读取一体化关节当前q轴电流，单位安（A）。
        """
        return self.get_property('dr.motor.Iq_measured')

    # 读取关节当前PID
    def get_PID(self):
        """
            读取一体化关节当前PID值
        """
        p = self.get_property('dr.controller.config.angle_gain')
        i = self.get_property('dr.controller.config.speed_integrator_gain')
        d = self.get_property('dr.controller.config.speed_gain')
        return [p, i, d]

    # 设置输出轴自适应转速
    def set_speed_adaptive(self, speed_adaptive=1):
        """
            设置一体化关节转自适应速函数。
            设置一体化关节转速限制 speed_adaptive （r/min），此后关节自适应转速绝对值不超过 speed_adaptive。
            注意：
                1. 该函数执行完转速限制在本次开机运行期间有效，关机或重启后将失效。
                2. 若想关机重启前取消该限制，只需设置一个非常大的数值，比如令 speed_adaptive = 100000。
                3. 本函数需在运动指令之后运行。

            :param speed_adaptive：自适应转速限制（r/min）（必须大于 0）。
            """
        if speed_adaptive <= 0:
            raise Exception("speed_adaptive must be more than 0")
        else:
            self.preset_angle(angle=abs(speed_adaptive), t=0, param=0, mode=1)
            data = self.format_data([0x20], 'u32', 'encode')
            self.transmit(cmd=0x08, data=data)

    # 设置输出轴自适应力矩
    def set_torque_adaptive(self, torque_adaptive=1):
        """
            设置一体化关节自适应力矩函数。

            设置一体化关节力矩限制 torque_adaptive （Nm），此后关节自适应力矩绝对值不超过 torque_adaptive。
            注意：
                1. 该函数执行完力矩限制在本次开机运行期间有效，关机或重启后将失效。
                2. 若想关机重启前取消该限制，只需设置一个非常大的数值，比如令 torque_adaptive = 100000。
                3. 本函数需在运动指令之后运行。

            :param torque_adaptive：力矩限制（Nm）（必须大于 0）。
            """
        if torque_adaptive <= 0:
            raise Exception("torque_adaptive must be more than 0")
        else:
            self.preset_angle(angle=abs(torque_adaptive), t=0, param=0, mode=1)
            data = self.format_data([0x21], 'u32', 'encode')
            self.transmit(cmd=0x08, data=data)

    # 预设角度
    def preset_angle(self, angle=0, t=0, param=0, mode=0):
        """
            单个一体化关节角度预设函数。
            预设指定一体化关节编号的一体化关节的目标角度，之后需要用mt或mq指令启动转动。

            Note: 在mode=1,梯形轨迹模式中，speed和accel都需要大于0.如果speed=0会导致一体化关节报motor error 并退出闭环控制模式，
                  所以在这种模式下如果speed=0,会被用0.01代替。
                  另外如果这种模式下accel=0，一体化关节以最快转速运动到angle,speed参数不再其作用。

            :param angle: 一体化关节角度（-360~360）*n，支持大角度转动
            :param t: mode=0,无作用，直接给0即可; mode=1, 运动时间（s）; mode =2, 前馈转速（r/min)
            :param param: mode=0,角度输入滤波带宽（<300），mode=1,启动和停止阶段加转速（(r/min)/s）; mode =2, 前馈力矩（Nm)
            :param mode: 角度控制模式选择，一体化关节支持三种角度控制模式，
                  mode = 0: 多个一体化关节轨迹跟踪模式，用于一般绕轴运动，特别适合多个轨迹点输入，角度输入带宽参数需设置为指令发送频率的一半。
                  mode = 1: 多个一体化关节梯形轨迹模式，此时speed用运动时间t（s）表示，param为目标加转速（(r/min)/s）。
                  mode = 2: 前馈控制模式，这种模式下的t为前馈转速，param为前馈力矩。前馈控制在原有PID控制基础上加入转速和力矩前馈，
                  提高系统的响应特性和减少静态误差。
        """
        factor = 0.01
        f_angle = int(angle)
        if mode == 0:
            s16_time = int(abs(t) / factor)
            if param > 300:
                raise Exception("input_filter_width = " + str(param) + ", which is too big and resized to 300")
            s16_width = int(abs(param / factor))
            data = self.format_data([f_angle, s16_time, s16_width], 'f s16 s16', 'encode')
            self.transmit(cmd=0x0C, data=data)
        elif mode == 1:
            s16_time = int(abs(t) / factor)
            s16_accel = int((abs(param)) / factor)
            data = self.format_data([f_angle, s16_time, s16_accel], 'f s16 s16', 'encode')
            self.transmit(cmd=0x0C, data=data)
        elif mode == 2:
            s16_speed_ff = int(t / factor)
            s16_torque_ff = int(param / factor)
            data = self.format_data([f_angle, s16_speed_ff, s16_torque_ff], 'f s16 s16', 'encode')
            self.transmit(cmd=0x0C, data=data)

    # 预设转速
    def preset_speed(self, speed=10, param=0, mode=1):
        """
            单个一体化关节转速预设函数。
            预设指定一体化关节编号的一体化关节的目标转速，之后需要用mv指令启动转动。
            Note:
                在转速爬升模式下，如果目标加转速设置为0，则一体化关节转速将保持当前值不变。

            :param speed: 目标转速（r/min）
            :param param: mode=0, 前馈力矩（Nm); mode!=0,或目标加转速（(r/min)/s）
            :param mode: 控制模式选择
                            mode=0, 转速前馈控制模式，一体化关节将目标转速直接设为speed
                            mode!=0,转速爬升控制模式，一体化关节将按照目标加转速变化到speed。
        """
        factor = 0.01
        f_speed = speed
        if mode == 0:
            s16_torque = int(param / factor)
            if f_speed == 0:
                s16_torque = 0
            s16_input_mode = int(1 / factor)
            data = self.format_data([f_speed, s16_torque, s16_input_mode], 'f s16 s16', 'encode')
        else:
            s16_ramp_rate = int(param / factor)
            s16_input_mode = int(2 / factor)
            data = self.format_data([f_speed, s16_ramp_rate, s16_input_mode], 'f s16 s16', 'encode')
        self.transmit(cmd=0x0C, data=data)

    # 预设力矩
    def preset_torque(self, torque=0.1, param=0, mode=1):
        """
            单个一体化关节力矩预设函数。
            预设指定一体化关节编号的一体化关节目标力矩（Nm）
            Note:
                如果一体化关节转速超过您设置的 speed_limit ，一体化关节输出的力矩将会减小。
                可以设置 dr.controller.config.enable_speed_limit = False 来禁止力矩减小。
                另外在力矩爬升控制模式下，如果点击力矩上升速率为0，则点击力矩将在当前值保持不变。

            :param torque: 一体化关节输出（Nm)
            :param param: mode=0,改参数无意义；mode!=0,力矩上升转速率（Nm/s）
            :param mode: 控制模式选择
                        mode=0, 力矩直接控制模式，一体化关节将目标力矩直接设为torque
                        mode!=0,力矩爬升控制模式，一体化关节将按照力矩上升速率（Nm/s）变化到torque。
        """
        factor = 0.01
        f_torque = torque
        if mode == 0:
            s16_input_mode = int(1 / factor)
            s16_ramp_rate = 0
        else:
            s16_input_mode = int(6 / factor)
            s16_ramp_rate = int(param / factor)
        data = self.format_data([f_torque, s16_ramp_rate, s16_input_mode], 'f s16 s16', 'encode')
        self.transmit(cmd=0x0C, data=data)

    # 重启
    def reboot(self):
        """
            一体化关节重启函数。
            设置一体化关节软件重启，效果与重新上电类似。
        """
        data = self.format_data([0x03], 'u32', 'encode')
        self.transmit(cmd=0x08, data=data)

    def get_property(self, prop):
        """
            读取一体化关节属性参数。
            :param prop：需要设置的属性参数名称，例如 "dr.voltage"，"dr.config.can_id"等，
                        具体参数名称见 PROPERTY_ADDRESS 字典里的键值。
        """
        if prop not in PROPERTY_ADDRESSS.keys():
            raise Exception("Unknow property address: %s" % prop)
        if prop not in PROPERTY_TYPE.keys():
            raise Exception("Unknow property type: %s" % prop)

        address = PROPERTY_ADDRESSS[prop]
        data_type = PROPERTY_TYPE[prop]
        data = self.format_data([address, DATA_TYPES[data_type]], 'u16 u16', 'encode')
        result = self.transmit(cmd=0x1E, data=data, no_return=False)
        return self.format_data(result, 'u16 u16 ' + data_type, 'decode')[-1]

    def write_property(self, prop, value):
        """
            修改一体化关节属性参数。
            修改一体化关节属性参数，这里的属性参数为一体化关节控制参数

            :param prop：需要设置的属性参数名称，例如 "dr.voltage"，"dr.config.can_id"等，
                        具体参数名称见 PROPERTY_ADDRESS 字典里的键值。
            :param value：对应参数的目标值。
        """
        if prop not in PROPERTY_ADDRESSS.keys():
            raise Exception("Unknow property address: %s" % prop)
        if prop not in PROPERTY_TYPE.keys():
            raise Exception("Unknow property type: %s" % prop)

        address = PROPERTY_ADDRESSS[prop]
        data_type = PROPERTY_TYPE[prop]
        data = self.format_data([address, DATA_TYPES[data_type], value], 'u16 u16 ' + data_type, 'encode')
        self.transmit(cmd=0x1F, data=data)


if __name__ == "__main__":
    tbus = can.interface.Bus(channel="PCAN_USBBUS1", interface='pcan', bitrate=1000000)
    # CAN bus notifier
    tnotifier = can.Notifier(tbus, [])

    drempower = DrempowerCAN(0x02, tbus, tnotifier)
    drempower.initialize()
    time.sleep(1)
    print(drempower.set_angle(90, 10, 10, mode=1))
    drempower.position_done()
    print(1)
    time.sleep(5)
    drempower.shutdown()
