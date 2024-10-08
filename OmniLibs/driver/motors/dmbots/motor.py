# -*- coding: utf-8 -*-
# Thirdparty
import copy
import os
import time
import math

# Location
from OmniLibs.driver.trajectory.trajectory import Trajectory
from OmniLibs.driver.motors.dmbots.dmbotscan import *

# Utils
from OmniLibs.driver.motors.motor import MotorBase
from OmniLibs.driver.motors.defines import *

from OmniLibs.utils.tools import write_multi_float
from OmniLibs.utils.error import *

from OmniLibs import logger


# /********************************************************************************************************************/
# /*********************************************      Motor DMBots      ***********************************************/
# /********************************************************************************************************************/
class Sync(threading.Thread):
    DUTATION = 0.01

    def __init__(self, parent, bus, config):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Motor handle
        self.__motor = parent
        # CAN bus handle
        self.__bus = bus
        self.__config = config
        # Active flag
        self.__is_active = False
        # Function Flag
        self.__is_sync = False
        self.__is_pause = False
        self.__paused = False
        # Motion completed Flag
        self.__motion_completed = True
        # State cache
        self.__status = DriverStatus.DISABLE
        self.__position = 0
        self.__velocity = 0
        self.__torque = 0
        self.__mos_temperature = 0
        self.__motor_coil_temperature = 0
        # Setting variable
        self.__target_position = 0
        self.__target_velocity = 0
        self.__pvts = list()
        # Config variable
        self.__motion_complete_limit = self.__config.get('motion_complete_limit')

    @property
    def bus(self):
        return self.__bus

    @property
    def status(self):
        return self.__status

    @property
    def position(self):
        return self.__position

    @property
    def velocity(self):
        return self.__velocity

    @property
    def torque(self):
        return self.__torque

    @property
    def mos_temperature(self):
        return self.__mos_temperature

    @property
    def motor_coil_temperature(self):
        return self.__motor_coil_temperature

    @property
    def motion_completed(self):
        return self.__motion_completed

    @property
    def target_position(self):
        return self.__target_position

    @property
    def target_velocity(self):
        return self.__target_velocity

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def run(self) -> None:
        """
            Main loop

            :return:
        """
        def uint_to_float(x, x_min, x_max, bits):
            return x * (x_max - x_min) / ((1 << bits) - 1) + x_min

        # def float_to_uint(x, x_min, x_max, bits):
        #     return (x - x_min) * (((1 << bits) - 1) / (x_max - x_min))

        def decode_response_frame(data):
            status = (data[0] & 0x10) >> 4
            position = uint_to_float((data[1] << 8) + data[2], -12.5, 12.5, 16)
            velocity = uint_to_float((data[3] << 4) + (data[4] >> 4), -30, 30, 12)
            torque = uint_to_float(((data[4] & 0x0F) << 8) + data[5], -10, 10, 12)
            mos_temperature = data[6]
            motor_coil_temperature = data[7]
            return status, position, velocity, torque, mos_temperature, motor_coil_temperature

        self.__is_active = True
        self.__is_pause = False
        power_off = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]
        response = self.__bus.transmit(power_off)
        self.__status, self.__position, self.__velocity, \
            self.__torque, self.__mos_temperature, self.__motor_coil_temperature = decode_response_frame(response)
        self.__target_position = self.__position
        self.__target_velocity = self.__velocity
        self.__is_sync = True
        while self.__is_active:
            if self.__is_pause:
                self.__paused = True
            else:
                self.__paused = False
                if len(self.__pvts) > 0:
                    pvt = copy.deepcopy(self.__pvts[0])
                    self.__pvts.pop(0)
                    target_velocity = pvt[1][0]
                    target_position = pvt[0][0]
                else:
                    target_velocity = self.__target_velocity
                    target_position = self.__target_position
                target_position = write_multi_float(target_position, 4, True)
                target_velocity = write_multi_float(target_velocity, 4, True)
                target_position.extend(target_velocity)
                response = self.__bus.transmit(target_position)
                self.__status, self.__position, \
                    self.__velocity, self.__torque, \
                    self.__mos_temperature, self.__motor_coil_temperature = decode_response_frame(response)
                if math.fabs(self.__target_position - self.__position) < self.__motion_complete_limit:
                    self.__motion_completed = True
                else:
                    self.__motion_completed = False
            time.sleep(self.DUTATION)
        self.__is_sync = False

    def initialize(self):
        """
            Sync module Initialization

            :return:
        """
        if not self.__is_active:
            self.start()
            self.__is_sync = False
            while not self.__is_sync:
                time.sleep(0.01)

    def set_position(self, position):
        """
            Set target position to motor

            :param position: Target position

            :return:
        """
        ids = [self.__motor.axis_id]
        jmove = Trajectory("joints")
        jmove.load({"joint_ids": ids})
        points = [[self.__position], [position]]
        jmove.set(points, self.__target_velocity, self.__target_acceleration, self.DUTATION, 1, False)
        pvts = list()
        last_flag = list()
        while True:
            pvt, info = jmove.get()
            if not info.success:
                last_flag[-1] = True
                break
            if pvt is not None:
                p = list()
                v = list()
                for i in range(len(ids)):
                    p.append(pvt[i].position)
                    v.append(pvt[i].velocity)
                pvts.append([p, v, self.DUTATION])
                last_flag.append(False)
            time.sleep(0.001)
        self.__pvts = copy.deepcopy(pvts)
        self.__target_position = position
        self.__motion_completed = False

    def set_velocity(self, velocity):
        """
            Set target velocity to motor

            :param velocity: Target velocity

            :return:
        """
        self.__target_velocity = velocity

    def set_acceleration(self, acceleration):
        """
            Set target acceleration to motor

            :param acceleration: Target acceleration

            :return:
        """
        self.__target_acceleration = acceleration

    def power_on(self):
        """
            Set motor power on

            :return:
        """
        self.__paused = False
        self.__is_pause = True
        while not self.__paused:
            time.sleep(0.01)
        power_on = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC]
        self.__bus.transmit(power_on)
        self.__is_pause = False

    def power_off(self):
        """
            Set motor power off

            :return:
        """
        self.__paused = False
        self.__is_pause = True
        while not self.__paused:
            time.sleep(0.01)
        power_off = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD]
        self.__bus.transmit(power_off)
        self.__is_pause = False

    def save_zero_position(self):
        """
            Set motor power off

            :return:
        """
        self.__paused = False
        self.__is_pause = True
        while not self.__paused:
            time.sleep(0.01)
        save_zero_position = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE]
        self.__bus.transmit(save_zero_position)
        self.__is_pause = False

    def clear_error(self):
        """
            Clear motor error

            :return:
        """
        self.__paused = False
        self.__is_pause = True
        while not self.__paused:
            time.sleep(0.01)
        clear_error = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB]
        self.__bus.transmit(clear_error)
        self.__is_pause = False


class Motor(MotorBase):
    TIMEOUT = 2.0

    def __init__(self, aid, model, connection, mode=ONLINE, resources=None):
        MotorBase.__init__(self, aid, model, connection, mode, resources)
        # 轴ID (Node-ID)
        self.axis_id = self.config.get('id')
        if self.mode != OFFLINE:
            # CAN网络节点句柄
            self.bus = DMBotsCAN(self.axis_id, self.connection['bus'], self.connection['notifier'])
            # Sync Module
            self.sync = Sync(self, self.bus, self.config)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize the motor,
            Checking variable, register and power on motor.

            :return
        """
        try:
            if self.mode == OFFLINE:
                self.enabled = True
                return

            # Initialized CAN Bus custom
            self.bus.initialize()
            # Initialized Sync module
            self.sync.initialize()
            # Check error code
            error_code = self.sync.status
            if error_code in DriverStatus.ErrorStatus:
                error_message = self.message_filter("initialized failed with error code: %s" % error_code)
                logger.warning(error_message)
                time.sleep(0.1)
                # Clear Error
                self.sync.clear_error()
            # Power on motor and set motion to PP mode
            self.power_on()
            self.enabled = True
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("initialized failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def finalize(self):
        """
            Disconnect with driver

            :return:
        """
        try:
            self.shutdown()
            self.power_off()
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("finalized failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def power_on(self, set_mode=True):
        """
            Set motor power on, and set operation mode to Profile Position Mode
            As the same time, will reset driver fault status

            :param set_mode: Set operation mode to Profile Position Mode or not

            :return:
        """
        try:
            if self.mode == OFFLINE:
                time.sleep(0.1)
                return

            if set_mode:
                self.motion_mode = MOTION_PP

            if self.sync.status == DriverStatus.DISABLE:
                # Power on
                self.sync.power_on()
                time.sleep(0.1)
                # Make sure power on
                timeout = time.monotonic() + self.TIMEOUT
                while True:
                    if time.monotonic() > timeout:
                        logger.warning(self.message_filter("power on timed out"))
                        break
                    state = self.sync.status
                    if state == DriverStatus.ENABLE:
                        break
                    time.sleep(0.1)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("power on failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def power_off(self):
        """
            Set motor power off

            :return:
        """
        try:
            if self.mode == OFFLINE:
                time.sleep(0.1)
                return

            # Power off
            self.sync.power_off()
            time.sleep(0.1)
            # Make sure power off
            timeout = time.monotonic() + self.TIMEOUT
            while True:
                if time.monotonic() > timeout:
                    logger.warning(self.message_filter("power off timed out"))
                    break
                state = self.sync.status
                if state == DriverStatus.DISABLE:
                    break
                time.sleep(0.1)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("power off failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def reset_fault_status(self):
        """
            Reset fault status on controlboard.

            :return:
        """
        try:
            if self.mode == OFFLINE:
                return
            else:
                self.sync.clear_error()
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("reset fault status failed with error: %s" % repr(err))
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
            # Setup torque motion
            self.set_up_torque_motion(0)
            self.is_released = True

    def hold(self):
        """
            Stop the motion.
            Motor will turn into hold status

            :return:
        """
        if self.is_released:
            self.stop(set_mode=True)
            self.is_released = False

    def set_up_torque_motion(self, initial):
        """
            Setup torque motion and set initial torque

            :param initial: Initial torque

            :return:
        """
        try:
            if self.mode == OFFLINE:
                self.motion_mode = MOTION_PT
                return
            else:
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, self.message_filter("is not supported to run as PT"))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("set up torque motion failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    # ///////////////////////////////////////////////////////////
    # Motion control function declarations
    # ///////////////////////////////////////////////////////////
    def stop(self, set_mode=False):
        """
            Stop the motion

            :param set_mode: Set operation mode to Profile Position Mode or not

            :return:
        """
        try:
            if self.mode == OFFLINE:
                self.simulator.stop()
                if set_mode:
                    self.motion_mode = MOTION_PP
                return

            # Stop Motion
            if not self.sync.motion_completed:
                current_position = self.read("read_position")
                current_velocity = self.read("read_velocity")
                stop_offset = current_position + current_velocity * 0.2
                target_position = self.deg_to_enc(stop_offset + self.config.get('mechanical_offset'))
                self.sync.set_position(target_position)
                self.wait_for_motor()
            if set_mode:
                self.motion_mode = MOTION_PP
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("stop failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def collision(self):
        """
            Stop the motion by collision mode

            :return:
        """
        try:
            if self.mode == OFFLINE:
                self.simulator.stop()
                return

            # Stop motion
            self.stop(set_mode=True)
            # Power off
            self.power_off()
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("finalized failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def run_position_trapezoidal(self, position, velocity, acceleration):
        """
            Profile Position Mode.
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param position: final position of motor in degrees [degree].
            :param velocity: final velocity at final position in degrees per second [degree/s].
            :param acceleration: time the motor takes to get to the final position in seconds [s].

            :return:
        """
        try:
            velocity_limit_in_deg = self.config.get('velocity_limit')
            acceleration_limit_in_deg = self.config.get('acceleration_limit')
            if velocity is None:
                velocity = self.config.get('velocity_in_deg')
            else:
                if velocity > velocity_limit_in_deg:
                    error_message = self.message_filter("velocity out of range")
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            if acceleration is None:
                acceleration = self.config.get('acceleration_in_deg')
            else:
                if acceleration > acceleration_limit_in_deg:
                    error_message = self.message_filter("acceleration out of range")
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            # Calc motion event variables
            control_error_time = self.config.get('control_error_time')
            motion_complete_ratio = self.config.get('motion_complete_ratio')
            current_position = self.read("read_position")
            self.motion_range = abs(current_position - position)
            motion_time = ((self.motion_range * 2 / abs(velocity))
                           + control_error_time) * motion_complete_ratio
            motion_complete_preview = self.config.get('motion_complete_preview')
            self.motion_complete_advance = self.shift_calc(velocity, acceleration, motion_complete_preview)
            if self.mode == OFFLINE:
                unit_position = self.deg_to_enc(position)
                unit_velocity = abs(self.deg_to_enc(velocity))
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_acceleration = abs(self.deg_to_enc(acceleration))
                unit_acceleration = self.enc_to_aiu(unit_acceleration)
                self.simulator.move_absolute(unit_position, unit_velocity, unit_acceleration)
                self.motion_mode = MOTION_PP
            else:
                unit_position = self.deg_to_enc(position + self.config.get('mechanical_offset'))
                unit_velocity = abs(self.deg_to_enc(velocity))
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_acceleration = abs(self.deg_to_enc(acceleration))
                unit_acceleration = self.enc_to_aiu(unit_acceleration)
                self.power_on()
                # Set velocity
                self.sync.set_acceleration(unit_acceleration)
                # Set velocity
                self.sync.set_velocity(unit_velocity)
                # Set target position
                self.sync.set_position(unit_position)
                # Records motion variables
                self.motion_time = motion_time
                self.motion_position = position
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("run position trapezoidal failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def run_position_trigger(self):
        try:
            if self.mode == ONLINE:
                # Wait for MOTION COMPLETE reset
                logger.info(self.message_filter("Wait for MOTION COMPLETE reset, range: %s" % self.motion_range))
                if self.motion_range > self.config.get('motion_complete_limit'):
                    timeout = time.monotonic() + 0.5
                    while True:
                        # MOTION COMPLETE reset
                        if not self.sync.motion_completed:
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
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("failed to set motion trigger with error: %s" % str(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def run_velocity_trapezoidal(self, velocity, acceleration):
        """
            Profile Velocity Mode.
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param velocity: final velocity at final position in degrees per second [degree/s].
            :param acceleration: time the motor takes to get to the final position in seconds [s].

            :return:
        """
        try:
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, self.message_filter("is not supported to run as PV"))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("run velocity trapezoidal failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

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
                if self.motion_complete_advance != 0.0 and not bit_checking:
                    position = self.read("read_position")
                    error = abs(position - self.motion_position)
                    if error < self.motion_complete_advance:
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

    def update_motion(self):
        """
            Update to PVT motion, the PVT motion start

            :return:
        """
        try:
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, self.message_filter("is not supported to run as CSP"))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("update motion failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_up_pvt_motion(self, initial_position, position, velocity, duration):
        """
            Setup PVT motion
            and add a first PVT point to the motor buffer.

            :param initial_position: Initial position of the PVT motion [degree].
            :param position: Final position of motor in degrees [degree].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param duration: Time the motor takes to get to the final position in seconds [s].

            :return: Flag on whether point was successfully sent.
        """
        try:
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, self.message_filter("is not supported to run as CSP"))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("set up pvt motion failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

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

        try:
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, self.message_filter("is not supported to run as CSP"))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("send pvt point failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    # ///////////////////////////////////////////////////////////
    # Setting function declarations
    # ///////////////////////////////////////////////////////////
    def set_current(self, current):
        """
            Set current in torque motion, this function is only effective in torque motion

            :param current: Current will be setting

            :return:
        """
        try:
            error_message = self.message_filter("set current function is not supported on this driver")
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("set current failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_buffer_status(self, buffer_status):
        """
            Set buffer status for this motor.

            :param buffer_status: Buffer status

            :return:
        """
        try:
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, self.message_filter("is not supported to run as CSP"))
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
        try:
            error_message = self.message_filter("set output function is not supported on this driver")
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("set output failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def read_input(self):
        """
            Get current IO signal state.

            :return : IO signal state
        """
        try:
            error_message = self.message_filter("read input function is not supported on this driver")
            logger.error(error_message)
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("read input failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_position(self):
        """
            Get current load position measured in ENC.
            Note that load_position = motor_position / transmission_ratio,
            where transmission_ratio is calculated using parameters read from parameters.cfg.

            :return: Position <float>
        """
        try:
            if self.mode == OFFLINE:
                position = self.simulator.get_position()
                position = self.enc_to_deg(position)
                return position
            else:
                position = self.enc_to_deg(self.sync.position, encoder=True) - self.config.get('mechanical_offset')
                return position
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("read position failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_velocity(self):
        """
            Get current load speed measured in ENC.

            :return : Velocity
        """
        try:
            if self.mode == OFFLINE:
                velocity = self.simulator.get_velocity()
                velocity = self.viu_to_enc(velocity)
                velocity = self.enc_to_deg(velocity)
                return velocity
            else:
                velocity = self.viu_to_enc(self.sync.velocity)
                velocity = self.enc_to_deg(velocity, encoder=True)
                return velocity
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("read velocity failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_current(self):
        """
            Get current.

            :return: Current
        """
        try:
            current = 0.0
            if self.mode == OFFLINE:
                return current
            else:
                return self.ciu_to_amp(self.sync.torque)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("read current failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_torque(self):
        """
            Get torque value from torque sensor. Unit mN*m

            :return: Torque
        """
        try:
            torque = 0.0
            if self.mode == OFFLINE:
                return torque
            else:
                return self.ciu_to_amp(self.sync.torque)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("read torque failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_fault_status(self):
        """
            Get fault status
            fault status is a 16 bit integer

            :return: fault status
        """
        try:
            status = {"fault": 0, "msg": ""}
            if self.mode == OFFLINE:
                return status
            else:
                state = self.sync.status
                if state in DriverStatus.ErrorStatus:
                    status["msg"] = self.message_filter("raise an fault, error code: %s" % state)
                    status["fault"] = state
                return status
        except Exception as err:
            error_message = self.message_filter("read fault status failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_buffer_status(self):
        """
            Get buffer status
            buffer status is a 15 bit integer
            it includes much information including the buffer_low condition and the integrity count.

            :return: Buffer status <integer>
        """
        try:
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, self.message_filter("is not supported to run as CSP"))
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("read buffer status failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_event_status(self):
        """
            Get event status. Return a flag on whether event has occurred or not

            :return: Event status
        """
        try:
            if self.mode == OFFLINE:
                return self.simulator.get_event_status()
            else:
                return self.sync.motion_completed
        except Exception as err:
            error_message = self.message_filter("read event status failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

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
        return value / self.config.get('ts_s')

    def enc_to_viu(self, value):
        """
            Convert speed unit from [enc/s] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        return value * self.config.get('ts_s')

    # Acceleration/Deceleration unit conversion
    def enc_to_aiu(self, value):
        """
            Convert acceleration unit from [enc/s2] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        ts_s = self.config.get('ts_s')
        return value * ts_s * ts_s

    # Current/Torque unit conversion
    def ciu_to_amp(self, value):
        """
            Convert current unit from [Internal Unit] to [A].

            :param value: The value need to convert

            :return : The value after convert
        """
        value /= self.config.get('mounting_direction')
        value /= 1 / self.config.get('i_max_ps')
        return value

    def amp_to_ciu(self, value):
        """
            Convert current unit from [A] to [Internal Unit].

            :param value: The value need to convert

            :return : The value after convert
        """
        value *= self.config.get('mounting_direction')
        value *= 1 / self.config.get('i_max_ps')
        return value

    # Time unit conversion
    def sec_to_tiu(self, value):
        """
            Convert time from [s] to [Internal Unit].

            :param value: The value need to convert

            :return : The value after convert
        """
        return value / self.config.get('ts_s')

    # Position unit conversion
    def deg_to_enc(self, value, encoder=False):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert
            :param encoder: Convert mode

            :return : The value after convert
        """
        if not encoder:
            value *= self.config.get('epc')
        else:
            value *= (self.config.get('encoder_direction') * self.config.get('encoder_epc'))
        value = math.radians(value)
        value *= self.config.get('mounting_direction')
        return value

    def enc_to_deg(self, value, encoder=False):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert
            :param encoder: Convert mode

            :return : The value after convert
        """
        if not encoder:
            value /= self.config.get('epc')
        else:
            value /= (self.config.get('encoder_direction') * self.config.get('encoder_epc'))
        value = math.degrees(value)
        value /= self.config.get('mounting_direction')
        return value
