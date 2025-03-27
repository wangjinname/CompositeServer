# -*- coding: utf-8 -*-
# Thirdparty
import time
from pymodbus.client.sync import ModbusTcpClient as ModbusClient

# Location
from .defines import *

# Utils
from SitePackages import ModbusQueuer

from Utils.error import *
from Utils.tools import write_int, read_int
from Utils.logger import LoggerManager
logger = LoggerManager().getLogger('DHRGITCP')


# /********************************************************************************************************************/
# /********************************************      DHRGITCP module      *********************************************/
# /********************************************************************************************************************/
def _check_event(func):
    """
        事件检查修饰器
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], DHRGITCP):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement'
            raise AssertError(XIMAGING_ERROR_FROZEN, error_message)

        _self = args[0]
        _self.check_event()
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


class DHRGITCP:
    def __init__(self, bus, config, connections):
        self.__slave_id = config['id']
        self.__config = config
        self.__bus = bus
        self.__connections = connections
        self.__connection = None
        # Modbus queuer
        self.__mq = None
        # 错误记录
        self.last_error = None
        # 回调方法
        self.callback_model = None
        self.callback = None

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, **kwargs):
        """
            Initialize DH RGI gripper, re-calibrate gripper and rotary zero position.

            :param kwargs:
                mode: Initialize mode, match different gripper module.
                enable: Working mode.
                velocity: Initialization velocity
                velocity_rotary: Initialization velocity for rotary

            :return:
        """
        mode = REINITIALIZE
        if "mode" in kwargs.keys():
            mode = kwargs["mode"]

        enable = ONLINE
        if "enable" in kwargs.keys():
            enable = kwargs["enable"]

        velocity = None
        if "velocity" in kwargs.keys():
            velocity = kwargs["velocity"]

        velocity_rotary = None
        if "velocity_rotary" in kwargs.keys():
            velocity_rotary = kwargs["velocity_rotary"]

        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'mode' param must be type of integer")

        if not isinstance(enable, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'enable' param must be type of integer")

        if self.__bus:
            self.__connection = self.__connections[self.__bus]
        else:
            host = self.__config['host']
            port = self.__config['port']
            timeout = self.__config['timeout']
            # Create modbus client
            if self.__connection is None:
                self.__connection = ModbusClient(host, port=port, timeout=timeout)
                connected = self.__connection.connect()
                if not connected:
                    error_message = "Open channel failed with %s" % self.__config
                    raise AssertError(XIMAGING_ERROR_DHTCP_EXEC, error_message)
                time.sleep(0.5)

        # Modbus queuer
        self.__mq = ModbusQueuer(self.__slave_id, self.__connection)
        # Initialized Modbus queuer
        self.__mq.initialize()

        if velocity is not None:
            self.set_gripper_init_velocity(velocity)

        if velocity_rotary is not None:
            self.set_rotary_init_velocity(velocity_rotary)

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_INITIALIZE, "value": write_int(mode, 8)}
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
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

        start = time.monotonic()
        while True:
            error_status = self.get_error_status()
            if error_status:
                error_message = "DHRGITCP initialization falied with error: %s" % error_status
                raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)
            if self.get_gripper_initialize_status() == GRIPPER_INITIALIZED \
                    and self.get_rotary_initialize_status() == ROTARY_INITIALIZED:
                break
            time.sleep(0.1)
            if time.monotonic() - start > 20:
                error_message = "DHRGITCP initialization timed out"
                raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    def finalize(self):
        """
            Finalize DH gripper, close communication connection.

            :return:
        """
        # Finalze Modbus Queuer
        self.__mq.shutdown()

        if self.__bus is None:
            self.__connection.close()

    @_check_event
    def set_gripper_force(self, force=100):
        """
            Set gripper force, gripper will stop until force match this value in motion.
            Default 100%.

            :param force: Force value (20%-100%)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'force' param must be type of integer")

        if force < GRIPPER_FORCE_MIN or force > GRIPPER_FORCE_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'force' param must be type of integer")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_GRIPPER_FORCE, "value": write_int(force, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set gripper force with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set gripper force with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def set_gripper_position(self, position, block=True):
        """
            Set gripper position, position unit is 1/1000(‰),
            transform to actual position base actual position range.

            :param position: Position value (0‰-1000‰)
            :param block: Is blocked motion

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'position' param must be type of integer")

        if position < GRIPPER_POSITION_MIN or position > GRIPPER_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'position' param is out of range")

        current_position = self.get_gripper_position()
        if current_position != position:
            attempt = 0
            while True:
                try:
                    message = {"cmd": "write_register", "address": ADDRESS_SET_GRIPPER_POSITION,
                               "value": write_int(position, 16)}
                    self.__mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning("Set gripper position with error %s , %s attempt" % (str(err), attempt))
                        continue
                    else:
                        error_message = "Failed to set gripper position with error: %s" % str(err)
                        raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

            # Make sure motion started
            time.sleep(0.5)

            if block:
                while True:
                    status = self.get_gripper_status()
                    if status != GRIPING:
                        break
                    time.sleep(0.01)

    @_check_event
    def set_gripper_velocity(self, velocity):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_VELOCITY_MIN or velocity > GRIPPER_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param is out of range")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_GRIPPER_VELOCITY,
                           "value": write_int(velocity, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set gripper velocity with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set gripper velocity with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def set_rotary_position(self, position, block=True):
        """
            Set rotary position, position unit is degree(°).
            Base rotary positon value is set to adress position low (0x0105),
            rotary position count is set to address position high (0x0106).
            Position range is [-160 * 32768, 160 * 32768]

            :param position: Position value
            :param block: Is blocked motion

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'position' param must be type of integer")

        if position < ROTARY_POSITION_MIN or position > ROTARY_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'position' param is out of range")

        attempt = 0
        position_count = int(position / 32767) if position >= 0 else int(position / 32768)
        position_base = int(position % 32767) if position >= 0 else int(position % 32768 - 32768)
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_ROTARY_POSITION_HIGH,
                           "value": write_int(position_count, 16)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set rotary position high with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set rotary position high with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_ROTARY_POSITION_LOW,
                           "value": write_int(position_base, 16)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set rotary position low with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set rotary position low with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

        # Make sure motion started
        time.sleep(0.1)

        if block:
            while True:
                status = self.get_rotary_status()
                if status != ROTARY_RUNNING:
                    break
                time.sleep(0.01)

    @_check_event
    def set_rotary_velocity(self, velocity):
        """
            Set rotary velocity, rotary will move base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < ROTARY_VELOCITY_MIN or velocity > ROTARY_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param is out of range")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_ROTARY_VELOCITY,
                           "value": write_int(velocity, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set rotary velocity with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set rotary velocity with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def set_rotary_force(self, force):
        """
            Set rotary force, rotary will rotate with this force until blocked.

            :param force: Force value (20%-100%)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'force' param must be type of integer")

        if force < ROTARY_FORCE_MIN or force > ROTARY_FORCE_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'force' param is out of range")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_ROTARY_FORCE,
                           "value": write_int(force, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set rotary force with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set rotary force with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def set_rotary_relative_position(self, position):
        """
            Set rotary relative position, position unit is degree(°).
            Rotary position high will auto clear when rotary positon over range.

            :param position: Relative position value

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'position' param must be type of integer")

        if position < ROTARY_RELATIVE_POSITION_MIN or position > ROTARY_RELATIVE_POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'position' param is out of range")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_ROTARY_RELATIVE_POSITION,
                           "value": write_int(position, 16)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set rotary relative position with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set rotary relative position with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def rotary_stop(self):
        """
            Rotary stop.
            The stop process is a planned stop with a maximum duration of 0.5 seconds.

            :return:
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_ROTARY_STOP,
                           "value": ROTARY_STOP}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Rotary stop with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to rotary stop with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def set_rotary_block_mode(self, mode):
        """
            Set rotary block mode. Rotary is rotated continue or not when rotary is blocked.
            Default rotated continue.

            :param mode: Rotary block mode

            :return:
        """
        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'mode' param must be type of integer")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_ROTARY_BLOCK_MODE,
                           "value": write_int(mode, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set rotary block mode with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set rotary block mode with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def reset_rotary_position(self, mode=ROTARY_RESET_POSITION):
        """
            Reset rotary position whthin one circle.
            Position set to 0~360 while positon is over zero before reset.
            Position set to -360~0 while positon is below zero before reset.

            :param mode: Reset rotary position mode

            :return:
        """
        if not isinstance(mode, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'mode' param must be type of integer")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_RESET_ROTARY_POSITION,
                           "value": write_int(mode, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Reset rotary position with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to reset rotary position with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def get_gripper_initialize_status(self):
        """
            Get gripper initialize status, check gripper is initialized or not.

            :return: Initialize status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_GRIPPER_INITIALIZE_STATUS,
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
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0‰-1000‰)
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_GRIPPER_POSITION, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 16)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper position with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper position with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_GRIPPER_STATUS, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    def get_rotary_position(self):
        """
            Get rotary position.
            Base rotary positon value is read from adress position low (0x0208),
            rotary position count is read from address position high (0x0209).
            Rotary position = rotary low + rotary high * 32768

            :return: Rotary position (-32768~32767)
        """
        attempt = 0
        position_base = 0
        position_count = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_ROTARY_POSITION_LOW, "count": 1}
                response = self.__mq.transmit(message)
                position_base = read_int(response.registers[0], 16)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get rotary position low with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get rotary position low with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_ROTARY_POSITION_HIGH, "count": 1}
                response = self.__mq.transmit(message)
                position_count = read_int(response.registers[0], 16)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get gripper status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get gripper status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

        return position_base + position_count * 32768

    def get_error_status(self):
        """
            Get error status. Get error code message from gripper.

            :return: Error status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_ERROR_STATUS, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get error status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get error status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    def get_rotary_initialize_status(self):
        """
            Get rotary initialize status, check rotary is initialized or not.

            :return: Rotary initialize status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_ROTARY_INITIALIZE_STATUS, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get rotary initialize status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get rotary initialize status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    def get_rotary_status(self):
        """
            Get rotary status, check rotary is rotating or not.

            :return: Rotary status
        """
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": ADDRESS_GET_ROTARY_STATUS, "count": 1}
                response = self.__mq.transmit(message)
                return read_int(response.registers[0], 8)
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Get rotary status with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to get rotary status with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def set_gripper_init_velocity(self, velocity):
        """
            Set gripper initialization velocity, gripper will initialize base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_VELOCITY_MIN or velocity > GRIPPER_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param is out of range")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_GRIPPER_INIT_VELOCITY,
                           "value": write_int(velocity, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set gripper init velocity with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set gripper init velocity with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    @_check_event
    def set_rotary_init_velocity(self, velocity):
        """
            Set rotary initialization velocity, Rotary will initialize base this velocity.

            :param velocity: Velocity value (1%-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < GRIPPER_VELOCITY_MIN or velocity > GRIPPER_VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_DHTCP_ILLPARAM, "'velocity' param is out of range")

        attempt = 0
        while True:
            try:
                message = {"cmd": "write_register", "address": ADDRESS_SET_ROTARY_INIT_VELOCITY,
                           "value": write_int(velocity, 8)}
                self.__mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning("Set rotary init velocity with error %s , %s attempt" % (str(err), attempt))
                    continue
                else:
                    error_message = "Failed to set rotary init velocity with error: %s" % str(err)
                    raise ExecuteError(XIMAGING_ERROR_DHTCP_EXEC, error_message)

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    # Add by sjhuang 20240820
    def check_event(self):
        """
            检查外围设备是否发生异常事件

            :return:
        """
        if self.last_error is not None:
            raise self.last_error

    # Add by sjhuang 20240718
    def peripheral_reset(self):
        """
            外围设备事件重置

            :return:
        """
        pass

    def enable_peripheral_event(self):
        """
            使能事件回调

            :return:
        """
        pass

    def peripheral_event_callback(self, event):
        """
            回调事件，调用注册的回调函数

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
    # Add by sjhuang 20240718 end
