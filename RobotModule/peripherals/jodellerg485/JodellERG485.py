# -*- coding: utf-8 -*-
# Thirdparty
import datetime
import time
from pymodbus.client.sync import ModbusSerialClient as ModbusClient

# Location
from .defines import *
from RobotModule.gripper.defines import *

# Utils
from SitePackages.modbus_queuer import ModbusQueuer

from Utils.error import *
from Utils.tools import write_int, read_int
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('JodellERG485')

# /********************************************************************************************************************/
# /***************************************      Jodell ERG 485 module EOAT      ***************************************/
# /********************************************************************************************************************/
class JodellERG485(object):
    def __init__(self, bus, config, connections):
        self.__slave_id = config['id']
        self.__config = config
        self.__bus = bus
        self.__connections = connections
        self.__connection = None
        # Modbus queuer
        self.__mq = None
        # Cache
        self.__velocity = VELOCITY_MAX
        self.__torque = TORQUE_MAX
        self.__timeout = 10
        self.__rotary_velocity = VELOCITY_MAX
        self.__rotary_torque = TORQUE_MAX
        # 回调方法
        self.callback_model = None
        self.callback = None
        self.last_error = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, **kwargs):
        """
            Initialize Jodell ERG gripper.

            :param kwargs:
                mode: Initialize mode, match different gripper module.
                enable: Working mode.

            :return:
        """

        mode = CONTROL_REGISTER_ACT_ENABLE
        if "mode" in kwargs.keys():
            mode = kwargs["mode"]

        enable = ONLINE
        if "enable" in kwargs.keys():
            enable = kwargs["enable"]

        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'mode' param must be type of integer")

        if not isinstance(enable, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'enable' param must be type of integer")

        if self.__bus:
            self.__connection = self.__connections[self.__bus]
        else:
            port = self.__config['port']
            baudrate = self.__config['baudrate']
            # bytesize
            if 'bytesize' in self.__config.keys():
                bytesize = self.__config['bytesize']
            else:
                bytesize = 8
            # parity
            if 'parity' in self.__config.keys():
                parity = self.__config['parity']
            else:
                parity = 'N'
            # stopbits
            if 'stopbits' in self.__config.keys():
                stopbits = self.__config['stopbits']
            else:
                stopbits = 1
            timeout = self.__config['timeout']
            # Create modbus client
            if self.__connection is None:
                self.__connection = ModbusClient(port=port, baudrate=baudrate,
                                                 databits=bytesize, parity=parity, stopbits=stopbits,
                                                 errorcheck="crc", method="RTU", timeout=timeout)
                connected = self.__connection.connect()
                if not connected:
                    error_message = "Open channel failed with %s" % self.__config
                    raise AssertError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)
                time.sleep(0.5)

        # Modbus queuer
        self.__mq = ModbusQueuer(self.__slave_id, self.__connection)
        # Initialized Modbus queuer
        self.__mq.initialize()
        # 使能电爪--夹持
        attempt = 0
        while True:
            try:
                values = [CONTROL_REGISTER_ACT_DISABLE]
                message = {"cmd": "write_registers", "address": ADDRESS_CONTROL_P_REGISTER, "values": values}
                self.__mq.transmit(message)
                values = [mode]
                message = {"cmd": "write_registers", "address": ADDRESS_CONTROL_P_REGISTER, "values": values}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Initialize with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to initialize with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

        while True:
            gripper_status = self.get_gripper_initialize_p_status()
            if gripper_status & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED:
                break
            time.sleep(0.1)

        # 使能电爪--旋转
        attempt = 0
        while True:
            try:
                values = [CONTROL_REGISTER_ACT_DISABLE]
                message = {"cmd": "write_registers", "address": ADDRESS_CONTROL_R_REGISTER, "values": values}
                self.__mq.transmit(message)
                values = [mode]
                message = {"cmd": "write_registers", "address": ADDRESS_CONTROL_R_REGISTER, "values": values}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Initialize with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to initialize with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

        while True:
            gripper_status = self.get_gripper_initialize_r_status()
            if gripper_status & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED:
                break
            time.sleep(0.1)

    def reset(self):
        """
            重置夹爪，清除异常状态.

            :return:
        """
        try:
            # 位置重置
            message = {"cmd": "write_register", "address": ADDRESS_CONTROL_P_REGISTER, "values": 0x00}
            self.__mq.transmit(message)
            time.sleep(0.1)
            message = {"cmd": "write_register", "address": ADDRESS_CONTROL_P_REGISTER, "values": 0x01}
            self.__mq.transmit(message)
            ok_flag = 0
            time_st = datetime.datetime.now()
            while (datetime.datetime.now() - time_st).total_seconds() < self.__timeout:
                gripper_status = self.get_gripper_initialize_p_status()
                if gripper_status & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED:
                    ok_flag = 1
                    break
                time.sleep(0.1)
            if ok_flag == 0:
                raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, "Reset JodellERP485 p timeout.")

            # 旋转重置
            message = {"cmd": "write_register", "address": ADDRESS_CONTROL_R_REGISTER, "values": 0x00}
            self.__mq.transmit(message)
            time.sleep(0.1)
            message = {"cmd": "write_register", "address": ADDRESS_CONTROL_R_REGISTER, "values": 0x01}
            self.__mq.transmit(message)
            ok_flag = 0
            time_st = datetime.datetime.now()
            while (datetime.datetime.now() - time_st).total_seconds() < self.__timeout:
                gripper_status = self.get_gripper_initialize_r_status()
                if gripper_status & STATUS_REGISTER_STA_ACTIVATED == STATUS_REGISTER_STA_ACTIVATED:
                    ok_flag = 1
                    break
                time.sleep(0.1)
            if ok_flag == 0:
                raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, "Reset JodellERP485 p timeout.")

        except Exception as err:
            error_message = "Failed to reset JodellERP485 with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def unload(self):
        """
            Finalize Jodell ERG gripper, close communication connection.

            :return:
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_CONTROL_P_REGISTER,
                           "value": write_int(CONTROL_REGISTER_ACT_DISABLE, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Initialize with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to initialize with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

        # Finalze Modbus Queuer
        self.__mq.shutdown()

        if self.__bus is None:
            self.__connection.close()

    def set_gripper_force(self, force=TORQUE_MAX):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value (1-255)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'force' param must be type of integer")

        if force < TORQUE_MIN or force > TORQUE_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'force' param must be type of integer")

        self.__torque = force

    def set_gripper_velocity(self, velocity=VELOCITY_MAX):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1-255)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'velocity' param is out of range")

        self.__velocity = velocity

    def set_rotary_force(self, force=TORQUE_MAX):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value (1-255)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'force' param must be type of integer")

        if force < TORQUE_MIN or force > TORQUE_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'force' param must be type of integer")

        self.__rotary_torque = force

    def set_rotary_velocity(self, velocity=VELOCITY_MAX):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1-255)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'velocity' param is out of range")

        self.__rotary_velocity = velocity

    def set_gripper_position(self, position=POSITION_MAX, block=True):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value (0-255)
            :param block: Is blocked motion

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'position' param must be type of integer")

        if position < POSITION_MIN or position > POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'position' param is out of range")

        current_position = self.get_gripper_position()
        if current_position != position:
            attempt = 0
            while True:
                try:
                    value1 = (self.__velocity << 8) | abs(position - POSITION_MAX)
                    value2 = (self.__torque << 8) | 0x01
                    values = [value1, value2]
                    message = {"cmd": "write_registers", "address": ADDRESS_POSITION_REGISTER,
                               "values": values}
                    self.__mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper velocity and torque with error %s , "
                                       "%s attempt" % (str(err), attempt))
                        continue
                    else:
                        error_message = "Failed to set gripper velocity and torque with error: %s" % str(err)
                        raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

            if block:
                # Make sure motion started
                time.sleep(0.2)
                while True:
                    status = self.get_gripper_status()
                    if status != STATUS_GRIPING:
                        break
                    time.sleep(0.01)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_POSITION_STATUS_REGISTER, "count": 1}
                response = self.__mq.transmit(message)
                status = read_int(response.registers[0], 8)
                if status & STATUS_REGISTER_OBJ_OPEN_CATCHED == STATUS_REGISTER_OBJ_OPEN_CATCHED:
                    return STATUS_GRIP_CATCH
                elif status & STATUS_REGISTER_OBJ_CLOSE_CATCHED == STATUS_REGISTER_OBJ_CLOSE_CATCHED:
                    return STATUS_GRIP_CATCH
                elif status & STATUS_REGISTER_OBJ_NOCATCH1 == STATUS_REGISTER_OBJ_NOCATCH1:
                    return STATUS_GRIP_NO_CATCH
                elif status & STATUS_REGISTER_OBJ_NOCATCH2 == STATUS_REGISTER_OBJ_NOCATCH2:
                    return STATUS_GRIP_NO_CATCH
                elif status & STATUS_REGISTER_OBJ_FALL == STATUS_REGISTER_OBJ_FALL:
                    return STATUS_GRIP_FALL
                elif status & STATUS_REGISTER_OBJ_MOVING == STATUS_REGISTER_OBJ_MOVING:
                    return STATUS_GRIPING
                else:
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, "Gripper error.")
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def get_gripper_rotary_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_ROTATE_STATUS_REGISTER, "count": 1}
                response = self.__mq.transmit(message)
                status = read_int(response.registers[0], 8)
                if status & STATUS_REGISTER_OBJ_ROTARY_PLUS_BLOCKED == STATUS_REGISTER_OBJ_ROTARY_PLUS_BLOCKED:
                    return STATUS_ROTARY_BLOCKING
                elif status & STATUS_REGISTER_OBJ_ROTARY_MINUS_BLOCKED == STATUS_REGISTER_OBJ_ROTARY_MINUS_BLOCKED:
                    return STATUS_ROTARY_BLOCKING
                elif status & STATUS_REGISTER_OBJ_ARRIVE1 == STATUS_REGISTER_OBJ_ARRIVE1:
                    return STATUS_RATATED
                elif status & STATUS_REGISTER_OBJ_ARRIVE2 == STATUS_REGISTER_OBJ_ARRIVE2:
                    return STATUS_RATATED
                elif status & STATUS_REGISTER_OBJ_ROTARYING == STATUS_REGISTER_OBJ_ROTARYING:
                    return STATUS_RATATING
                else:
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, "Gripper error.")
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def get_gripper_initialize_p_status(self):
        """
            Get gripper initialize p status, check gripper is initialized or not.

            :return: Initialize status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_POSITION_STATUS_REGISTER,
                           "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper initialize with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper initialize status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0-255)
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_POSITION_AND_VELOCITY_STATUS_REGISTER, "count": 1}
                response = self.__mq.transmit(message)
                return POSITION_MAX - (response.registers[0] & 0x0F)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper position with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper position with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def get_gripper_rotary_position(self):
        """
            Get gripper rotary position.

            :return: Gripper rotary position (-32768~32767, 0x0000~0xFFFF)
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_ROTARY_ABSOLUTE_POSITION_STATUS_REGISTER, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 16)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper rotary position with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper rotary position with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def get_gripper_initialize_r_status(self):
        """
            Get gripper initialize r status, check gripper is initialized or not.

            :return: Initialize status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_ROTATE_STATUS_REGISTER,
                           "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper initialize rotate with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper initialize rotate status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

    def reset_rotary_position(self):
        rv_bak = self.__rotary_velocity
        self.__rotary_velocity = VELOCITY_MAX
        self.set_rotary_position(0)
        self.__rotary_velocity = rv_bak

    def set_rotary_position(self, rotary, block=True):
        """
            Set gripper rotary

            :param rotary: rotary value (-32768~32767, 0x0000~0xFFFF)
            :param block: Is blocked motion

            :return:
        """
        if isinstance(rotary, float) or isinstance(rotary, str):
            rotary = int(rotary)

        if not isinstance(rotary, int):
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'rotary' param must be type of integer")

        if rotary < ROTARY_MIN or rotary > ROTARY_MAX:
            raise ParamError(XIMAGING_ERROR_JODELLEPG_ILLPARAM, "'rotary' param is out of range")

        current_position = self.get_gripper_rotary_position()
        if current_position != rotary:
            attempt = 0
            while True:
                try:
                    value1 = write_int(rotary, 16)
                    value2 = (self.__rotary_torque << 8) | self.__rotary_velocity
                    value3 = write_int(rotary, 16)
                    value4 = (0 << 8) | CONTROL_REGISTER_ACT_ENABLE
                    values = [value1, value2, value3, value4]
                    message = {"cmd": "write_registers", "address": ADDRESS_ROTATE_REGISTER,
                               "values": values}
                    self.__mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper rotary with error %s , "
                                       "%s attempt" % (str(err), attempt))
                        continue
                    else:
                        error_message = "Failed to set gripper rotary with error: %s" % str(err)
                        raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)

            if block:
                # Make sure motion started
                time.sleep(0.2)
                while True:
                    status = self.get_gripper_rotary_status()
                    if status != STATUS_RATATING:
                        if status == STATUS_RATATED:
                            break
                        elif status == STATUS_ROTARY_BLOCKING:
                            error_message = "gripper rotary with blocked"
                            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)
                        else:
                            error_message = "gripper rotary failed"
                            raise ExecuteError(XIMAGING_ERROR_JODELLEPG_EXEC, error_message)
                    time.sleep(0.01)

    def enable_peripheral_event(self):
        """
            使能事件回调

            :return:
        """
        pass

    def peripheral_register_callback(self, model, callback):
        """
            注册事件回调

            :param model: 外围设备名称
            :param callback: 回调方法句柄

            :return:
        """
        self.callback_model = model
        self.callback = callback

    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

