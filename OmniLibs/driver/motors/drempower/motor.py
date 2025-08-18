# -*- coding: utf-8 -*-
# Thirdparty
import copy
import os
import time
import math

# Location
from OmniLibs.driver.motors.drempower.drempower import *

# Utils
from OmniLibs.driver.motors.motor import MotorBase
from OmniLibs.driver.motors.defines import *

from OmniLibs.utils.error import *

from OmniLibs import logger


# /********************************************************************************************************************/
# /*********************************************      PVT Motion      *************************************************/
# /********************************************************************************************************************/
class PVT(threading.Thread):
    def __init__(self, motor, max_count, buffer_size):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Motor handle
        self.motor = motor
        # Status
        self.event_status = 1
        self.initial_position = 0
        self.position = 0
        self.velocity = 0
        self.current = 0
        self.torque = 0
        # PVT params
        self.max_count = max_count
        self.buffer_size = buffer_size
        self.queue = queue.Queue()
        self.queue_size = 0
        self.count = 0
        self.status = 0
        # PVT Flag
        self.pvt_start = False
        # Active flag
        self.active = False
        self.start()

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def run(self):
        """
            Main simulation loop
        """
        self.active = True
        while self.active:
            if self.pvt_start:
                # Ran out of points
                if self.queue_size == 0:
                    if self.velocity != 0.0:
                        self.status = self.count | PVT_BUFFER_EMPTY
                    else:
                        self.status = self.count | PVT_BUFFER_EMPTY
                    self.pvt_start = False
                    self.event_status = 1
                else:
                    point = self.queue.get()
                    self.queue_size -= 1
                    if point is not None:
                        position = point[0]
                        velocity = point[1]
                        duration = point[2]
                        # last = point[3]
                        # Set value to driver
                        self.motor.bus.set_angle(position, velocity, (1 / duration) / 2, mode=0)
                        time.sleep(duration)
                        # if self.queue_size >= self.buffer_size:
                        #     self.status = self.count | PVT_BUFFER_FULL
                        # elif 0 <= self.queue_size < int(self.buffer_size / 2):
                        #     self.status = self.count | PVT_BUFFER_LOW
                        # else:
                        #     self.status = self.count
                        if 0 <= self.queue_size < int(self.buffer_size / 2):
                            self.status = self.count | PVT_BUFFER_LOW
                        else:
                            self.status = self.count
                    else:
                        self.status = self.count | PVT_BUFFER_EMPTY
                        self.pvt_start = False
                        self.event_status = 1
            time.sleep(0.001)

    def update_motion(self):
        """
            PVT motion start

            :return:
        """
        self.pvt_start = True
        self.event_status = 0

    def pvt_setup(self, position, velocity, duration, count, initial_position):
        """
            Setup PVT motion and add a first PVT point to the motor buffer.

            :param position: Final position of motor in degrees.
            :param velocity: Final velocity at final position in degrees per second.
            :param duration: Time the motor takes to get to the final position in seconds.
            :param count: Calculator number of PVT point.
            :param initial_position: Initial position of the PVT motion.

            :return:
        """
        self.initial_position = initial_position
        self.queue.queue.clear()
        self.count = count - 1
        self.send_pvt_point(position, velocity, duration, count)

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
        if ((self.count + 1) & MAX_PVT_COUNT) == count:
            # if self.queue_size >= self.buffer_size:
            #     self.status = self.count | PVT_BUFFER_FULL
            # else:
            self.queue.put([position, velocity, duration, count, last])
            self.queue_size += 1
            self.count = (self.count + 1) & MAX_PVT_COUNT
            self.status = self.count
            if 0 <= self.queue_size < int(self.buffer_size / 2):
                self.status = self.status | PVT_BUFFER_LOW

    def set_buffer_length(self, buffer_length):
        """
            Set buffer length for this PVT motion.

            :param buffer_length: Buffer length

            :return:
        """
        self.buffer_size = buffer_length

    def set_buffer(self, buffer_status):
        """
            Set buffer status for this PVT motion.

            :param buffer_status: Buffer status

            :return:
        """
        self.status = buffer_status

    def get_buffer_status(self):
        """
            Get buffer status

            :return: Buffer status
        """
        return self.status

    def get_event_status(self):
        """
            Get event status. Return a flag on whether event has occurred or not

            :return: Event status
        """
        return self.event_status

    def stop(self):
        """
            Stop the motion

            :return:
        """
        if self.pvt_start:
            self.queue.queue.clear()
            self.queue.put(None)

    def finalize(self):
        self.stop()
        self.active = False
        self.join()


# /********************************************************************************************************************/
# /*******************************************      Motor DrEmpower      **********************************************/
# /********************************************************************************************************************/
class Motor(MotorBase):
    TIMEOUT = 2.0

    def __init__(self, aid, model, connection, mode=ONLINE, resources=None):
        MotorBase.__init__(self, aid, model, connection, mode, resources)
        # 轴ID (Node-ID)
        self.axis_id = self.config.get('id')
        if self.mode != OFFLINE:
            # CAN网络节点句柄
            print("DrempowerCAN   id:{0}, bus:{1}, notifier:{2} ".format(self.axis_id, self.connection['bus'], self.connection['notifier']))
            self.bus = DrempowerCAN(self.axis_id, self.connection['bus'], self.connection['notifier'])
            # PVT Motion
            self.pvt_motion = PVT(self, MAX_PVT_COUNT, PVT_BUFFER_SIZE_DEFAULT)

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
            if self.mode != OFFLINE:
                # Finalize PVT motion
                self.pvt_motion.finalize()
            # Shutdown simulator
            self.shutdown()
            # Power off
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

            logger.info(self.message_filter("power on with pid: %s" % self.bus.get_PID()))
            self.bus.set_mode(2)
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

            self.bus.set_mode(1)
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
                self.bus.reboot()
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
                self.bus.set_torque(initial)
                self.motion_mode = MOTION_PT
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
            self.bus.estop()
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
                self.bus.set_angle(unit_position, unit_velocity, unit_acceleration, mode=1)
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
                                                            "target: %s, current: %s"
                                                            % (self.motion_position, current_position))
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

            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_acceleration = abs(self.deg_to_enc(acceleration))
            unit_acceleration = self.enc_to_aiu(unit_acceleration)
            if self.mode == OFFLINE:
                self.simulator.move_velocity(unit_velocity, unit_acceleration)
                self.motion_mode = MOTION_PV
            else:
                self.bus.set_speed()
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
                        if self.motion_mode == MOTION_PP:
                            # 检查到位情况，强制作为运动结束的条件保障
                            position = self.read("read_position")
                            motion_complete_limit = self.config.get('motion_complete_limit')
                            error = abs(position - self.motion_position)
                            if error > motion_complete_limit:
                                self.motion_event = MOTION_LOST_TIMING
                                error_message = "MOTION_PP Failed in wait for motors when Joint %s motion losing timing, " \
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
                error_message = "fault_status Failed in wait for motors when Joint %s in fault status(%s)" \
                                % (self.id, fault_status)
                self.motion_event = MOTION_FAULT
                raise ExecuteError(XIMAGING_ERROR_DRIVER_MOTION_FAULT, error_message)

            # 超时检查
            if self.motion_mode == MOTION_PP and self.mode != OFFLINE:
                run_time = time.monotonic() - self.motion_start_time
                if run_time > self.motion_time:
                    error_message = "time out Failed in wait for motors when Joint %s motion timed out, " \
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
            if self.mode == OFFLINE:
                self.simulator.update_motion()
            else:
                self.pvt_motion.update_motion()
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
            if self.mode == OFFLINE:
                unit_initial_position = int(round(self.deg_to_enc(initial_position)))
                unit_position = int(round(self.deg_to_enc(position)))
                unit_velocity = self.deg_to_enc(velocity)
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_duration = self.sec_to_tiu(duration)
                self.set_buffer_status(0)
                self.simulator.pvt_setup(unit_position, unit_velocity, unit_duration, 0, unit_initial_position)
                self.motion_mode = MOTION_CSP
            else:
                unit_initial_position = int(round(self.deg_to_enc(initial_position +
                                                                  self.config.get('mechanical_offset'))))
                unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
                unit_velocity = self.deg_to_enc(velocity)
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_duration = self.sec_to_tiu(duration)
                # Change Operation mode
                self.motion_mode = MOTION_CSP
                # Clear buffer
                self.set_buffer_status(0)
                self.pvt_motion.pvt_setup(unit_position, unit_velocity, unit_duration, 0, unit_initial_position)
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
        try:
            if self.mode == OFFLINE:
                unit_position = int(round(self.deg_to_enc(position)))
                unit_velocity = self.deg_to_enc(velocity)
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_duration = self.sec_to_tiu(duration)
                self.simulator.send_pvt_point(unit_position, unit_velocity, unit_duration, count, last)
            else:
                unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
                unit_velocity = self.deg_to_enc(velocity)
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_duration = self.sec_to_tiu(duration)
                self.pvt_motion.send_pvt_point(unit_position, unit_velocity, unit_duration, count, last)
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
            if self.mode == OFFLINE:
                return
            else:
                # Set torque
                if self.motion_mode == MOTION_PT:
                    unit_current = self.amp_to_ciu(current)
                    self.bus.set_torque(unit_current)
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
            if self.mode == OFFLINE:
                self.simulator.set_buffer(int(buffer_status))
            else:
                self.pvt_motion.set_buffer(int(buffer_status))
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
                position = self.bus.get_angle()
                position = self.enc_to_deg(position, encoder=True) - self.config.get('mechanical_offset')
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
                velocity = self.bus.get_speed()
                velocity = self.viu_to_enc(velocity)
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
                current = self.bus.get_current()
                return self.ciu_to_amp(current)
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
                torque = self.bus.get_torque()
                return self.ciu_to_amp(torque)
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
                # TODO 没有错误事件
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
            if self.mode == OFFLINE:
                return self.simulator.get_buffer_status()
            else:
                return self.pvt_motion.get_buffer_status()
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
                if self.pvt_motion.pvt_start:
                    return self.pvt_motion.get_event_status()
                else:
                    return self.bus.position_done()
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
        value = self.deg_to_enc(value * 6 / self.config.get('transmission_ratio'))  # rpm to °/s
        value /= self.config.get('mounting_direction')
        return value

    def enc_to_viu(self, value):
        """
            Convert speed unit from [enc/s] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert
            :return : The value after convert
        """
        value = self.config.get('transmission_ratio') * self.enc_to_deg(value) / 6  # °/s to rpm
        value *= self.config.get('mounting_direction')
        if 0 < abs(value) < 1:
            value = 1 * value / abs(value)
        return value

    # Acceleration/Deceleration unit conversion
    def enc_to_aiu(self, value):
        """
            Convert acceleration unit from [enc/s2] to [rpm/2],

            :param value: The value need to convert
            :return : The value after convert
        """
        value = self.config.get('transmission_ratio') * self.enc_to_deg(value) / 6  # °/s2 to rpm/2
        value *= self.config.get('mounting_direction')
        if 0 < abs(value) < 1:
            value = 1 * value / abs(value)
        return value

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
        value /= self.config.get('mounting_direction')
        return value
