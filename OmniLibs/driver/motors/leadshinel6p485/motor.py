# -*- coding: utf-8 -*-
# Thirdparty
import time
from pymodbus.constants import Endian
from pymodbus.payload import BinaryPayloadBuilder

# Location
from OmniLibs.driver.motors.leadshinel6p485.defines import *

# Utils
from SitePackages import ModbusQueuer

from OmniLibs.driver.motors.motor import MotorBase
from OmniLibs.driver.motors.defines import *
from OmniLibs.utils.tools import write_dint, read_dint

from OmniLibs.utils.error import *

from OmniLibs import logger


# /********************************************************************************************************************/
# /*****************************************      Motor LeadShine L6P 485     *****************************************/
# /********************************************************************************************************************/
class Motor(MotorBase):
    MAX_PVT_COUNT = 0x10  # 0-15 matching PR Path 0-15

    def __init__(self, aid, model, connection, mode=ONLINE, resources=None, config=None):
        MotorBase.__init__(self, aid, model, connection, mode, resources, config)
        # 轴ID (Modbus-ID)
        self.axis_id = self.config.get('id')
        # PVT related variables, 0-15 matching PR Path 0-15
        self.point_count = 0
        # Modbus queuer
        self.mq = ModbusQueuer(self.axis_id, self.connection)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize the motor,
            Opening comm channel, checking variable and register and power on motor.

            :return
        """
        if self.mode == OFFLINE:
            self.enabled = True
            return

        # Initialized Modbus queuer
        self.mq.initialize()

        # 检查控制模式正确性
        control_mode = CONTROL_MODE_POSITION
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": CONTROL_MODE_SETTINGS, "count": 1}
                response = self.mq.transmit(message)
                control_mode = response.registers[0]
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to read control mode, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to read control mode with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        if control_mode != CONTROL_MODE_PR:
            error_message = self.message_filter("can not initialize without PR control mode")
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        # 上使能
        self.power_on()
        self.enabled = True

    def finalize(self):
        """
            Disconnect with driver

            :return:
        """
        if self.mode != OFFLINE:
            # Finalze Modbus Queuer
            self.mq.shutdown()
        # Shutdown motor
        self.shutdown()

    def power_on(self, set_mode=True):
        """
            Set motor power on, and set operation mode to Profile Position Mode
            as the same time, will reset driver fault status

            :param set_mode: Set operation mode to Profile Position Mode or not

            :return:
        """
        if self.mode == OFFLINE:
            time.sleep(0.1)
            return

        # 读取错误状态
        status = self.__read_running_status(times=MAX_ATTEMPT)
        if status & STATUS_ERR:
            error_status = self.__read_error_status()
            logger.warning(self.message_filter("in fault status, Error register: %s" % str(error_status)))
            # 复位错误
            self.reset_fault_status()

        # 读取使能状态
        status = self.__read_running_status(times=MAX_ATTEMPT)
        if not status & STATUS_RUN:
            # 使能电机
            attempt = 0
            while True:
                try:
                    # SIMULATE_IO value changes base Driver setting
                    message = {"cmd": "write_register", "address": SIMULATED_IO, "value": 16}
                    self.mq.transmit(message)
                    time.sleep(0.1)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to power on motor, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to power on motor with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            try:
                start_power_on_time = time.monotonic()
                while True:
                    if time.monotonic() - start_power_on_time > 3:
                        error_message = self.message_filter("Power on motor timed out")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    # 读取使能状态
                    status = self.__read_running_status(times=MAX_ATTEMPT)
                    if status & STATUS_RUN:
                        break
                    time.sleep(0.1)
            except Exception as err:
                error_message = self.message_filter("failed to power on motor with error: %s" % str(err))
                logger.error(error_message)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def power_off(self):
        """
            Set motor power off

            :return:
        """
        if self.mode == OFFLINE:
            time.sleep(0.1)
            return

        # 读取使能状态
        status = self.__read_running_status(times=MAX_ATTEMPT)
        if status & STATUS_RUN:
            # 失能电机
            attempt = 0
            while True:
                try:
                    message = {"cmd": "write_register", "address": SIMULATED_IO, "value": 0}
                    self.mq.transmit(message)
                    time.sleep(0.1)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to power off motor, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to power off motor with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            try:
                start_power_off_time = time.monotonic()
                while True:
                    if time.monotonic() - start_power_off_time > 3:
                        error_message = self.message_filter("Power off motor timed out")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    # 读取使能状态
                    status = self.__read_running_status(times=MAX_ATTEMPT)
                    if not status & STATUS_RUN:
                        break
                    time.sleep(0.1)
            except Exception as err:
                error_message = self.message_filter("failed to power off motor with error: %s" % str(err))
                logger.error(error_message)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    # ///////////////////////////////////////////////////////////
    # Torque control function declarations
    # ///////////////////////////////////////////////////////////
    def release(self):
        """
            Setup torque motion.
            Motor will turn into release status

            :return:
        """
        if not self.is_released:
            self.power_off()
            self.is_released = True

    def hold(self):
        """
            Stop the motion.
            Motor will turn into hold status

            :return:
        """
        if self.is_released:
            self.power_on()
            self.is_released = False

    # ///////////////////////////////////////////////////////////
    # Motion control function declarations
    # ///////////////////////////////////////////////////////////
    def stop(self, set_mode=True):
        """
            Stop the motion

            :param set_mode: Set operation mode to Profile Position Mode or not
            :return:
        """
        if self.mode == OFFLINE:
            self.simulator.stop()
            return

        attempt = 0
        while True:
            try:
                # 急停
                message = {"cmd": "write_register", "address": CONTROL_OPERATION, "value": CONTROL_OPERATION_ESTOP}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to stop motor, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to stop motor with error: %s" % str(err))
                    logger.warning(error_message)
                    # raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def recover(self):
        """
            Recover from error state

            :return:
        """
        self.power_off()
        time.sleep(0.1)
        self.power_on()

    def calibrate(self):
        """
            Motor Homing

            :return:
        """
        if self.mode == OFFLINE:
            return

        calibration_mode = self.config.get('calibration_mode')
        calibration_direction = self.config.get('calibration_direction')
        calibration_factor = self.config.get('calibration_factor')
        calibration_vel1 = self.config.get('calibration_vel1')
        calibration_acc1 = self.config.get('calibration_acc1')
        calibration_vel2 = self.config.get('calibration_vel2')

        velocity_limit_in_deg = self.config.get('velocity_limit')
        if calibration_vel1 is None:
            calibration_vel1 = self.config.get('velocity_in_deg')
        else:
            if calibration_vel1 > velocity_limit_in_deg:
                error_message = self.message_filter("velocity out of range")
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        if calibration_vel2 is None:
            calibration_vel2 = self.config.get('velocity_in_deg')
        else:
            if calibration_vel2 > velocity_limit_in_deg:
                error_message = self.message_filter("velocity out of range")
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        unit_position = int(round(self.deg_to_enc(calibration_factor)))
        unit_velocity1 = abs(self.deg_to_enc(calibration_vel1))
        unit_velocity1 = self.enc_to_viu(unit_velocity1)
        unit_velocity2 = abs(self.deg_to_enc(calibration_vel2))
        unit_velocity2 = self.enc_to_viu(unit_velocity2)
        unit_acceleration1 = self.deg_to_enc(calibration_acc1)
        unit_acceleration1 = abs(self.enc_to_aiu(unit_acceleration1))

        # 检查驱动器事件
        self.__check_error_status()

        attempt = 0
        while True:
            try:
                # 设置高速
                message = {"cmd": "write_register", "address": HIGH_HOMING_VELOCITY, "value": abs(unit_velocity2)}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to set high velocity, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to set high velocity with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        attempt = 0
        while True:
            try:
                # 设置低速
                message = {"cmd": "write_register", "address": LOW_HOMING_VELOCITY, "value": abs(unit_velocity1)}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to set low velocity, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to set low velocity with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        attempt = 0
        while True:
            try:
                # 设置加速度
                message = {"cmd": "write_register", "address": HOMING_ACCELERATION,
                           "value": unit_acceleration1}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to set acceleration, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to set acceleration with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        attempt = 0
        while True:
            try:
                # 设置减速度
                message = {"cmd": "write_register", "address": HOMING_DECELERATION,
                           "value": unit_acceleration1}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to set deceleration, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to set deceleration with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        attempt = 0
        while True:
            try:
                # 设置位置
                message = {"cmd": "write_registers", "address": ZERO_POSITION_H,
                           "values": write_dint(unit_position, reverse=True)}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to set zero position, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to set zero position with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        attempt = 0
        while True:
            try:
                # 设置回零模式
                homing_direction = 1 if calibration_direction == 1 else 0
                homing_is_rest = 0 << 1
                homing_mode = calibration_mode << 2
                homing_z = 0 << 8
                mode = 0
                mode |= homing_direction
                mode |= homing_is_rest
                mode |= homing_mode
                mode |= homing_z
                message = {"cmd": "write_register", "address": HOMING_MODE, "value": mode}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to set set homing mode, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to set set homing mode with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        attempt = 0
        while True:
            try:
                # 触发运动
                message = {"cmd": "write_register", "address": CONTROL_OPERATION, "value": CONTROL_OPERATION_HOMING}
                self.mq.transmit(message)
                break
            except Exception as err:
                if attempt < MAX_ATTEMPT:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to set motion trigger, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to set motion trigger with error: %s" % str(err))
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        try:
            time.sleep(0.2)
            while True:
                running_status = self.__read_running_status(times=MAX_ATTEMPT)
                if running_status & STATUS_INP and running_status & STATUS_HOME_OK:
                    break
                # 检查驱动器事件
                self.__check_error_status()
                time.sleep(0.1)
        except OmniError as err:
            raise ConnError(err.message_code, err.message_text)

    def run_position_trapezoidal(self, position, velocity, acceleration):
        """
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param position: final position of motor in degrees [\xb0].
            :param velocity: final velocity at final position in degrees per second [\xb0/s].
            :param acceleration: time the motor takes to get to the final position in seconds [s].
            :return:
        """
        # Check validity
        velocity_limit_in_deg = self.config.get('velocity_limit')
        acceleration_limit_in_deg = self.config.get('acceleration_limit')
        if velocity is None:
            velocity = self.config.get('velocity_in_deg')
        else:
            if velocity > velocity_limit_in_deg:
                error_message = self.message_filter("velocity out of range")
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        if acceleration is None:
            acceleration = self.config.get('acceleration_in_deg')
        else:
            if acceleration > acceleration_limit_in_deg:
                error_message = self.message_filter("acceleration out of range")
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        # Set operation mode
        self.motion_mode = MOTION_PP
        # Calc motion event variables
        control_error_time = self.config.get('control_error_time')
        motion_complete_ratio = self.config.get('motion_complete_ratio')
        current_position = self.read("read_position")
        self.motion_range = abs(current_position - position)
        motion_time = ((self.motion_range * 2 / abs(velocity))
                       + control_error_time) * motion_complete_ratio
        motion_complete_preview = self.config.get('motion_complete_preview')
        self.motion_complete_advance = self.shift_calc(velocity, acceleration, motion_complete_preview)
        # Unit transform
        if self.mode == OFFLINE:
            unit_position = int(round(self.deg_to_enc(position)))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = abs(self.enc_to_viu(unit_velocity))
            unit_acceleration = self.deg_to_enc(acceleration)
            unit_acceleration = abs(self.enc_to_aiu(unit_acceleration))
            self.simulator.move_absolute(unit_position, unit_velocity, unit_acceleration)
            self.motion_mode = MOTION_PP
        else:
            unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = abs(self.enc_to_viu(unit_velocity))
            unit_acceleration = self.deg_to_enc(acceleration)
            unit_acceleration = abs(self.enc_to_aiu(unit_acceleration))

            # 检查驱动器事件
            self.__check_error_status()

            attempt = 0
            while True:
                try:
                    # 设置位置控制
                    message = {"cmd": "write_register", "address": PR_PATH0_MOTION_MODE,
                               "value": MOTION_MODE_TYPE_POSITION}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set position control mode, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set position control mode "
                                                            "with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 设置位置
                    message = {"cmd": "write_registers", "address": PR_PATH0_POSITION_H,
                               "values": write_dint(unit_position, reverse=True)}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set position, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set position with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 设置速度
                    message = {"cmd": "write_register", "address": PR_PATH0_VELOCITY,
                               "value": unit_velocity}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set velocity, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set velocity with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 设置加速度
                    message = {"cmd": "write_register", "address": PR_PATH0_ACCELERATION,
                               "value": unit_acceleration}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set acceleration, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set acceleration with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 设置减速度
                    message = {"cmd": "write_register", "address": PR_PATH0_DECELERATION,
                               "value": unit_acceleration}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set deceleration, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set deceleration with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        # Set motion event variables
        self.motion_time = motion_time
        self.motion_position = position
        self.motion_mode = MOTION_PP

    def run_position_trigger(self):
        if self.mode != OFFLINE:
            attempt = 0
            while True:
                try:
                    # Trigger Path 0 motion
                    message = {"cmd": "write_register", "address": CONTROL_OPERATION,
                               "value": CONTROL_OPERATION_PATH0}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set motion trigger, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set motion trigger with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            # Wait for MOTION COMPLETE reset
            logger.info(self.message_filter("Wait for MOTION COMPLETE reset, range: %s" % self.motion_range))
            if self.motion_range > self.config.get('motion_complete_limit'):
                timeout = time.monotonic() + 0.5
                while True:
                    event_status = self.read("read_event_status")
                    # MOTION COMPLETE reset
                    if not event_status:
                        logger.info(self.message_filter("MOTION COMPLETE status reset"))
                        break
                    # Timed out
                    if time.monotonic() > timeout:
                        current_position = self.read("read_position")
                        offset = abs(current_position - self.motion_position)
                        error_message = self.message_filter("motion reset timed out, "
                                                            "running status: %s, "
                                                            "target: %s, current: %s"
                                                            % (self.__read_running_status(),
                                                               self.motion_position, current_position))
                        logger.warning(error_message)
                        if offset > self.config.get('motion_complete_limit'):
                            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
                        else:
                            break
                    time.sleep(0.01)
        # Records motion variables
        self.motion_start_time = time.monotonic()

    def run_velocity_trapezoidal(self, velocity, acceleration):
        """
            Profile Velocity Mode.
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param velocity: final velocity at final position in degrees per second [\xb0/s].
            :param acceleration: time the motor takes to get to the final position in seconds [s].
            :return:
        """
        velocity_limit_in_deg = self.config.get('velocity_limit')
        acceleration_limit_in_deg = self.config.get('acceleration_limit')
        if velocity is None:
            velocity = self.config.get('velocity_in_deg')
        else:
            if velocity > velocity_limit_in_deg:
                error_message = self.message_filter("velocity out of range")
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        if acceleration is None:
            acceleration = self.config.get('acceleration_in_deg')
        else:
            if acceleration > acceleration_limit_in_deg:
                error_message = self.message_filter("acceleration out of range")
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        self.motion_mode = MOTION_PV
        unit_velocity = self.deg_to_enc(velocity)
        unit_velocity = self.enc_to_viu(unit_velocity)
        unit_acceleration = self.deg_to_enc(acceleration)
        unit_acceleration = abs(self.enc_to_aiu(unit_acceleration))

        if self.mode == OFFLINE:
            self.simulator.move_velocity(unit_velocity, unit_acceleration)
            self.motion_mode = MOTION_PV
        else:
            # 检查驱动器事件
            self.__check_error_status()

            attempt = 0
            while True:
                try:
                    # 设置速度模式
                    message = {"cmd": "write_register", "address": PR_PATH0_MOTION_MODE,
                               "value": MOTION_MODE_TYPE_VELOCITY}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set velocity control mode, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set velocity control mode "
                                                            "with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 设置速度
                    builder = BinaryPayloadBuilder(byteorder=Endian.Big, wordorder=Endian.Big)
                    builder.reset()
                    builder.add_16bit_int(unit_velocity)
                    payload = builder.to_registers()
                    message = {"cmd": "write_register", "address": PR_PATH0_VELOCITY,
                               "value": payload[0]}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set velocity, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set velocity with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 设置加速度
                    message = {"cmd": "write_register", "address": PR_PATH0_ACCELERATION,
                               "value": unit_acceleration}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set acceleration, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set acceleration with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 设置减速度
                    message = {"cmd": "write_register", "address": PR_PATH0_DECELERATION,
                               "value": unit_acceleration}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set deceleration, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set deceleration with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # 触发运动
                    message = {"cmd": "write_register", "address": CONTROL_OPERATION,
                               "value": CONTROL_OPERATION_PATH0}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set motion trigger, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set motion trigger with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        self.motion_mode = MOTION_PV

    def wait_for_motor(self, io_bit=None, io_status=None, advance=False):
        """
            Wait for motion stop. Only used for Profile Position Mode.

            :param io_bit: List or integer of input bit that are to be waited for.
            :param io_status: List or integer of input bit that are to be matching.
            :param advance: Completed motion in advance.

            :return: Flag on whether motion is stopped.
        """
        try:
            if self.motion_mode != MOTION_PP and self.motion_mode != MOTION_CSP:
                logger.warning(self.message_filter("is unable to wait for motion stop in %s mode" % self.motion_mode))
                return False

            bit_checking = False
            if io_bit is not None and io_status is not None:
                bit_checking = True

            event_status = self.read("read_event_status")
            if event_status:
                time.sleep(0.05)
                event_status = self.read("read_event_status")
                if event_status:
                    if not bit_checking:
                        if self.motion_mode == MOTION_PP:
                            # 检查到位情况，强制作为运动结束的条件保障
                            # time.sleep(0.1)
                            position = self.read("read_position")
                            motion_complete_limit = self.config.get('motion_complete_limit')
                            error = abs(position - self.motion_position)
                            if error > motion_complete_limit:
                                self.motion_event = MOTION_LOST_TIMING
                                error_message = "Failed in wait for motors when Joint %s motion losing timing, " \
                                                "current: %s, target: %s" \
                                                % (str(self.id), position, self.motion_position)
                                logger.error(error_message)
                                raise ExecuteError(XIMAGING_ERROR_DRIVER_MOTION_LOST_TIMING, error_message)
                    logger.info(self.message_filter("motion completed"))
                    return True

            preview_checking = False
            if self.mode != ONLINE:
                if not self.simulator.pvt_start:
                    preview_checking = True
            else:
                if not (self.pvt_motion is not None and self.pvt_motion.pvt_start):
                    preview_checking = True
            if preview_checking and advance:
                motion_complete_preview = self.config.get('motion_complete_preview')
                if motion_complete_preview != 0.0 and not bit_checking:
                    position = self.read("read_position")
                    error = abs(position - self.motion_position)
                    if error < motion_complete_preview:
                        logger.info(self.message_filter("motion completed ahead of schedule: %s" % error))
                        return True

            fault_status = self.read("read_fault_status")
            if fault_status['fault']:
                error_message = "Failed in wait for motors when Joint %s in fault status(%s)" \
                                % (self.id, fault_status)
                self.motion_event = MOTION_FAULT
                raise ExecuteError(XIMAGING_ERROR_DRIVER_MOTION_FAULT, error_message)

            # 超时检查
            if self.motion_mode == MOTION_PP and self.mode != OFFLINE:
                run_time = time.monotonic() - self.motion_start_time
                if run_time > self.motion_time:
                    error_message = "Failed in wait for motors when Joint %s motion timed out, " \
                                    "run_time: %s, motion_time: %s" \
                                    % (str(self.id), run_time, self.motion_time)
                    self.motion_event = MOTION_TIMEOUT
                    raise ExecuteError(XIMAGING_ERROR_DRIVER_MOTION_TIMEOUT, error_message)

            # 检查IO
            if bit_checking:
                result = self.read("read_input")
                bit = int(io_bit)
                status = int(io_status)
                if ((result & (1 << bit)) >> bit) == status:
                    self.stop()
            return False
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("wait for motor failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def reset_fault_status(self):
        """
            Reset fault status on controlboard.

            :return:
        """
        if self.mode == OFFLINE:
            return
        else:
            attempt = 0
            while True:
                try:
                    # 清除错误
                    message = {"cmd": "write_register", "address": AUXILIARY_FUNCTION,
                               "value": AUXILIARY_FUNCTION_RESET_CURRENT_ERROR}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to clear error, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to clear error with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            time.sleep(2)
            # 重新检查驱动器错误
            self.__check_error_status()

    def update_motion(self):
        """
            Update to PVT motion, the PVT motion start.
            Trigger Path 0 (The first PVT point) motion start in LeadShine 485 driver.

            :return:
        """
        if self.mode == OFFLINE:
            self.simulator.update_motion()
        else:
            attempt = 0
            while True:
                try:
                    # Trigger Path 0 motion
                    message = {"cmd": "write_register", "address": CONTROL_OPERATION,
                               "value": CONTROL_OPERATION_PATH0}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set motion trigger, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set motion trigger with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_up_pvt_motion(self, initial_position, position, velocity, duration):
        """
            Setup PVT motion, and add a first PVT point to the path buffer.
            Replacing PVT mode with eight path loops in LeadShine 485 driver.

            :param initial_position: Initial position of the PVT motion [degree].
            :param position: Final position of motor in degrees [degree].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param duration: Time the motor takes to get to the final position in seconds [s].

            :return: flag on whether point was successfully sent.
        """
        # Unit transform
        self.point_count = 0
        if self.mode == OFFLINE:
            unit_initial_position = int(round(self.deg_to_enc(initial_position)))
            unit_position = int(round(self.deg_to_enc(position)))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = abs(self.enc_to_viu(unit_velocity))
            unit_duration = self.sec_to_tiu(duration)
            self.set_buffer_status(0)
            self.simulator.pvt_setup(unit_position, unit_velocity, unit_duration,
                                     self.point_count, unit_initial_position)
            self.motion_mode = MOTION_IP
        else:
            # unit_initial_position = int(round(self.deg_to_enc(initial_position +
            #                                                   self.config.get('mechanical_offset'))))
            unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = abs(self.enc_to_viu(unit_velocity))
            # unit_duration = self.sec_to_tiu(duration)
            self.set_buffer_status(0)
            for i in range(self.MAX_PVT_COUNT):
                attempt = 0
                while True:
                    try:
                        # Set Path motion mode
                        motion_mde = 0
                        # Position Type
                        motion_mde |= MOTION_MODE_TYPE_POSITION
                        # No interrupt
                        motion_mde |= MOTION_MODE_NO_INS
                        # OVLP
                        motion_mde |= MOTION_MODE_OVLP
                        # Absolution position
                        motion_mde |= MOTION_MODE_ABSOLUTE
                        # Path Jump
                        motion_mde |= ((i + 1) << 8) % self.MAX_PVT_COUNT
                        motion_mde |= MOTION_MODE_JUMP
                        message = {"cmd": "write_register", "address": PR_PATH0_MOTION_MODE + i * 8,
                                   "value": motion_mde}
                        self.mq.transmit(message)
                        break
                    except Exception as err:
                        if attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning(self.message_filter("try to set position control mode, "
                                                               "%s attempt" % attempt))
                            continue
                        else:
                            error_message = self.message_filter(
                                "failed to set position control mode with error: %s" % str(err))
                            logger.error(error_message)
                            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

                attempt = 0
                while True:
                    try:
                        # Set path target position
                        message = {"cmd": "write_registers", "address": PR_PATH0_POSITION_H + i * 8,
                                   "values": write_dint(unit_position, reverse=True)}
                        self.mq.transmit(message)
                        break
                    except Exception as err:
                        if attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning(self.message_filter("try to set position, "
                                                               "%s attempt" % attempt))
                            continue
                        else:
                            error_message = self.message_filter("failed to set position with error: %s" % str(err))
                            logger.error(error_message)
                            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

                attempt = 0
                while True:
                    try:
                        # Set velocity
                        message = {"cmd": "write_register", "address": PR_PATH0_VELOCITY + i * 8,
                                   "value": unit_velocity}
                        self.mq.transmit(message)
                        break
                    except Exception as err:
                        if attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning(self.message_filter("try to set velocity, %s attempt" % attempt))
                            continue
                        else:
                            error_message = self.message_filter("failed to set velocity with error: %s" % str(err))
                            logger.error(error_message)
                            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

                attempt = 0
                while True:
                    try:
                        # Set acceleration
                        message = {"cmd": "write_register", "address": PR_PATH0_ACCELERATION + i * 8,
                                   "value": unit_velocity * 1.5}
                        self.mq.transmit(message)
                        break
                    except Exception as err:
                        if attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning(self.message_filter("try to set acceleration, %s attempt" % attempt))
                            continue
                        else:
                            error_message = self.message_filter("failed to set acceleration with error: %s" % str(err))
                            logger.error(error_message)
                            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

                attempt = 0
                while True:
                    try:
                        # Set deceleration
                        message = {"cmd": "write_register", "address": PR_PATH0_DECELERATION + i * 8,
                                   "value": unit_velocity * 1.5}
                        self.mq.transmit(message)
                        break
                    except Exception as err:
                        if attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning(self.message_filter("try to set deceleration, %s attempt" % attempt))
                            continue
                        else:
                            error_message = self.message_filter("failed to set deceleration with error: %s" % str(err))
                            logger.error(error_message)
                            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

                attempt = 0
                while True:
                    try:
                        # Set delay time, no delay
                        message = {"cmd": "write_register", "address": PR_PATH0_DELAY + i * 8,
                                   "value": 0}
                        self.mq.transmit(message)
                        break
                    except Exception as err:
                        if attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning(self.message_filter("try to set delay, %s attempt" % attempt))
                            continue
                        else:
                            error_message = self.message_filter("failed to set delay with error: %s" % str(err))
                            logger.error(error_message)
                            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            self.motion_mode = MOTION_IP
        # Set initial position and path loop success
        self.point_count = (self.point_count + 1) % self.MAX_PVT_COUNT
        return True

    def send_pvt_point(self, position, velocity, duration, count, last=False):
        """
            Add a PVT point to the motor buffer.
            PVT points can be added dynamically, while path is being executed.

            :param position: Final position of motor in degrees [degree].
            :param duration: Time the motor takes to get to the final position in seconds [s].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param count: PVT point count
            :param last: Is last PVT point or not.

            :return: Flag on whether point was successfully sent.
        """
        if duration > 0.5:
            error_message = self.message_filter("pvt duration can not be greater than 0.5 seconds")
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        # Unit transform
        if self.mode == OFFLINE:
            unit_position = int(round(self.deg_to_enc(position)))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = abs(self.enc_to_viu(unit_velocity))
            unit_duration = self.sec_to_tiu(duration)
            self.simulator.send_pvt_point(unit_position, unit_velocity, unit_duration, count, last)
            self.point_count = count
        else:
            unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = abs(self.enc_to_viu(unit_velocity))
            # unit_duration = self.sec_to_tiu(duration)

            if last:
                attempt = 0
                while True:
                    try:
                        # Set Path motion mode
                        motion_mde = 0
                        # Position Type
                        motion_mde |= MOTION_MODE_TYPE_POSITION
                        # No interrupt
                        motion_mde |= MOTION_MODE_NO_INS
                        # OVLP
                        motion_mde |= MOTION_MODE_OVLP
                        # Absolution position
                        motion_mde |= MOTION_MODE_ABSOLUTE
                        # Path Jump
                        motion_mde |= MOTION_MODE_NO_JUMP
                        message = {"cmd": "write_register", "address": PR_PATH0_MOTION_MODE + self.point_count * 8,
                                   "value": motion_mde}
                        self.mq.transmit(message)
                        break
                    except Exception as err:
                        if attempt < MAX_ATTEMPT:
                            time.sleep(0.01)
                            attempt += 1
                            logger.warning(self.message_filter("try to set position control mode, "
                                                               "%s attempt" % attempt))
                            continue
                        else:
                            error_message = self.message_filter("failed to set position control mode "
                                                                "with error: %s" % str(err))
                            logger.error(error_message)
                            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # Set path target position
                    message = {"cmd": "write_registers", "address": PR_PATH0_POSITION_H + self.point_count * 8,
                               "values": write_dint(unit_position, reverse=True)}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set position, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set position with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # Set velocity
                    message = {"cmd": "write_register", "address": PR_PATH0_VELOCITY + self.point_count * 8,
                               "value": unit_velocity}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set velocity, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set velocity with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # Set acceleration
                    message = {"cmd": "write_register", "address": PR_PATH0_ACCELERATION + self.point_count * 8,
                               "value": unit_velocity * 1.5}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set acceleration, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set acceleration with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            attempt = 0
            while True:
                try:
                    # Set deceleration
                    message = {"cmd": "write_register", "address": PR_PATH0_DECELERATION + self.point_count * 8,
                               "value": unit_velocity * 1.5}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set deceleration, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set deceleration with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        # Set next path variables
        self.point_count = (self.point_count + 1) % self.MAX_PVT_COUNT

    # ///////////////////////////////////////////////////////////
    # Setting function declarations
    # ///////////////////////////////////////////////////////////
    def set_position(self, position):
        """
            Changing simultaneously the load position (APOS) and the target position values (TPOS),
            while keeping the same position error.
            Position is measured in ENC.

            :param position: Buffer status
            :return:
        """
        if position != 0.0:
            error_message = self.message_filter("support setting position to zero only")
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

        if self.mode == OFFLINE:
            unit_position = int(round(self.deg_to_enc(position)))
            self.simulator.set_position(unit_position)
        else:
            # unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            attempt = 0
            while True:
                try:
                    # 设置当前位置为零位
                    message = {"cmd": "write_register", "address": CONTROL_OPERATION,
                               "value": CONTROL_OPERATION_MANUAL_HOMING}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set position to zero, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set position to zero with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_buffer_status(self, buffer_status):
        """
            Set buffer status for this motor.

            :param buffer_status: Buffer status

            :return:
        """
        try:
            if self.mode == OFFLINE:
                self.simulator.set_buffer(int(buffer_status))
            else:
                pass
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("set buffer status failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_output(self, signal):
        """
            Set output signal.

            :param signal: Output signal
            :return:
        """
        if self.mode == OFFLINE:
            return
        else:
            attempt = 0
            while True:
                try:
                    message = {"cmd": "write_register", "address": SIMULATED_IO,
                               "value": signal}
                    self.mq.transmit(message)
                    break
                except Exception as err:
                    if attempt < MAX_ATTEMPT:
                        time.sleep(0.01)
                        attempt += 1
                        logger.warning(self.message_filter("try to set output signal, %s attempt" % attempt))
                        continue
                    else:
                        error_message = self.message_filter("failed to set output signal with error: %s" % str(err))
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def read_input(self):
        io_input = 0
        if self.mode == OFFLINE:
            return io_input
        else:
            try:
                # 读取输入
                message = {"cmd": "read_holding_registers", "address": INPUT_IO_STATUS, "count": 1}
                response = self.mq.transmit(message)
                return response.registers[0]
            except Exception as err:
                error_message = self.message_filter("failed to read input with error: %s" % str(err))
                logger.error(error_message)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def read_position(self):
        """
            Get current load position measured in ENC.
            Note that load_position = motor_position / transmission_ratio,
            where transmission_ratio is calculated using parameters read from parameters.cfg.

            :return: Position <float>
        """
        if self.mode == OFFLINE:
            position = self.simulator.get_position()
            position = self.enc_to_deg(position)
            return position
        else:
            try:
                message = {"cmd": "read_holding_registers", "address": MOTOR_POSITION_H, "count": 2}
                response = self.mq.transmit(message)
                position = read_dint(response.registers, reverse=True)
                position = self.enc_to_deg(position) - self.config.get('mechanical_offset')
                return position
            except Exception as err:
                error_message = self.message_filter("failed to read position with error: %s" % str(err))
                logger.error(error_message)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def read_velocity(self):
        """
            Get current load speed measured in ENC.
            Note that load_speed = motor_speed / transmission_ratio,
            where transmission_ratio is calculated using parameters read from parameters.cfg.

            :return : Velocity <float>
        """
        if self.mode == OFFLINE:
            velocity = self.simulator.get_velocity()
            velocity = self.viu_to_enc(velocity)
            velocity = self.enc_to_deg(velocity)
            return velocity
        else:
            # 速度接口
            try:
                message = {"cmd": "read_holding_registers", "address": MOTOR_SPEED_AFTER_FILTER, "count": 1}
                response = self.mq.transmit(message)
                velocity = self.viu_to_enc(response.registers)
                velocity = self.enc_to_deg(velocity)
                return velocity
            except Exception as err:
                error_message = self.message_filter("failed to read velocity with error: %s" % str(err))
                logger.error(error_message)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def read_fault_status(self):
        """
            Get fault status
            fault status is a 15 bit integer

            :return: fault status <integer>
        """
        status = {"fault": 0, 'emergency': 0}
        if self.mode == OFFLINE:
            return status
        else:
            error_status = self.__read_error_status()
            status["fault"] = error_status
            if error_status:
                status["msg"] = self.message_filter("raise an fault, error code: %s" % error_status)
                if error_status == FORCED_ALARM_INPUT_VALID:
                    status["emergency"] = 1
                else:
                    pass
                    # # 读取IO
                    # message = {"cmd": "read_holding_registers", "address": INPUT_IO_STATUS, "count": 1}
                    # response = self.mq.transmit(message)
                    # # 急停信号接入DI2
                    # if response.registers[0] & 2 == 0:
                    #     status["emergency"] = 1
            return status

    def read_buffer_status(self):
        """
            Get buffer status
            it includes much information including the buffer_low condition and the integrity count.

            :return: Buffer status <integer>
        """
        if self.mode == OFFLINE:
            return self.simulator.get_buffer_status()
        else:
            try:
                # Read current path number
                # TODO
                message = {"cmd": "read_holding_registers", "address": CONTROL_OPERATION, "count": 1}
                response = self.mq.transmit(message)
                # Calc offset
                if response.registers[0] & 0x100 > 0:
                    number = response.registers[0] & 0x0F
                    buffer_status = ((self.point_count - number) - 1 + self.MAX_PVT_COUNT) % self.MAX_PVT_COUNT
                    return buffer_status
                else:
                    raise Exception("ran out of point")
            except Exception as err:
                error_message = self.message_filter("failed to read buffer status with error: %s" % repr(err))
                logger.error(error_message)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def read_event_status(self):
        """
            Get event status. Return a flag on whether event has occurred or not

            :return : Event status
        """
        if self.mode == OFFLINE:
            return self.simulator.get_event_status()
        else:
            running_status = self.__read_running_status()
            return int((running_status & STATUS_INP) == STATUS_INP)

    def __read_running_status(self, times=0):
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": DRIVER_OPERATION_STATUS, "count": 1}
                response = self.mq.transmit(message)
                return response.registers[0]
            except Exception as err:
                if attempt < times:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to read running status, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to read running status with error: %s" % str(err))
                    logger.error(error_message)
                    raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def __read_error_status(self, times=0):
        attempt = 0
        while True:
            try:
                message = {"cmd": "read_holding_registers", "address": CURRENT_ALARM, "count": 1}
                response = self.mq.transmit(message)
                return response.registers[0]
            except Exception as err:
                if attempt < times:
                    time.sleep(0.01)
                    attempt += 1
                    logger.warning(self.message_filter("try to read error status, %s attempt" % attempt))
                    continue
                else:
                    error_message = self.message_filter("failed to read error status with error: %s" % repr(err))
                    logger.error(error_message)
                    raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def __check_error_status(self):
        status = self.__read_error_status()
        if status:
            error_message = self.message_filter('%s alarm occurs' % status)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

    # ///////////////////////////////////////////////////////////
    # Unit function declarations
    # ///////////////////////////////////////////////////////////
    # Velocity unit conversion
    def viu_to_enc(self, value):
        """
            Convert speed unit from [Internal Unit] to [enc/s],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert
            :return : The value after convert
        """
        value = self.deg_to_enc(value * 6 / self.config.get('transmission_ratio'))  # rpm to °/s
        value /= self.config.get('mounting_direction')
        return int(value)

    def enc_to_viu(self, value):
        """
            Convert speed unit from [enc/s] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert
            :return : The value after convert
        """
        value = self.config.get('transmission_ratio') * self.enc_to_deg(value) / 6      # °/s to rpm
        value *= self.config.get('mounting_direction')
        ivalue = int(value)
        if abs(ivalue) < 1:
            ivalue = 1 * value / abs(value)
        return int(ivalue)

    # Acceleration/Deceleration unit conversion
    def enc_to_aiu(self, value):
        """
            Convert acceleration unit from [enc/s2] to [ms/1000rpm],

            :param value: The value need to convert
            :return : The value after convert
        """
        value = 10000 / (self.enc_to_deg(value) / 6)  # °/s2 to ms/1000rpm
        value *= self.config.get('mounting_direction')
        if abs(value) > 32767:
            value = 32767 * value / abs(value)
        return int(value)

    # Current/Torque unit conversion
    def ciu_to_amp(self, value):
        """
            Convert current unit from [Internal Unit] to [A].

            :param value: The value need to convert
            :return : The value after convert
        """
        value /= self.config.get('mounting_direction')
        # value /= 32767.0 / self.config.get('i_max_ps')
        return int(value)

    def amp_to_ciu(self, value):
        """
            Convert current unit from [A] to [Internal Unit].

            :param value: The value need to convert
            :return : The value after convert
        """
        value *= self.config.get('mounting_direction')
        # value *= 32767.0 / self.config.get('i_max_ps')
        return int(value)

    # Time unit conversion
    def sec_to_tiu(self, value):
        """
            Convert time from [s] to [Internal Unit].

            :param value: The value need to convert
            :return : The value after convert
        """
        return round(value / self.config.get('ts_s'))

    # Position unit conversion
    def deg_to_enc(self, value, encoder=False):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert
            :param encoder: Convert mode
            :return : The value after convert
        """
        if not encoder:
            value *= self.config.get('epc') / 360.0
        else:
            value *= (self.config.get('encoder_direction') * self.config.get('encoder_epc')) / 360.0
        value *= self.config.get('mounting_direction')
        return int(value)

    def enc_to_deg(self, value, encoder=False):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert
            :param encoder: Convert mode
            :return : The value after convert
        """
        value = int(value)
        if value > 0 and value & 0x80000000 > 0:
            value = value - 0xFFFFFFFF - 1
        if not encoder:
            # 判断补码情况
            value /= self.config.get('epc') / 360.0
        else:
            # 判断补码情况
            value /= (self.config.get('encoder_direction') * self.config.get('encoder_epc')) / 360.0
        value /= self.config.get('mounting_direction')
        return value
