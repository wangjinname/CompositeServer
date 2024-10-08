# -*- coding: utf-8 -*-
# Thirdparty
import time
import ast

# Location
from OmniLibs.driver.motors.technosoft import TML_LIB_Python as tp
from OmniLibs.driver.motors.technosoft.callback import Callback
from OmniLibs.driver.motors.technosoft.defines import *

# Utils
from OmniLibs.driver.motors.motor import MotorBase
from OmniLibs.driver.motors.defines import *
from OmniLibs.utils.error import *

from OmniLibs import logger


# /********************************************************************************************************************/
# /*******************************************      Motor Technosoft      *********************************************/
# /********************************************************************************************************************/
def CallbackFunction(wAxisID, wAddress, Value):
    callback = Callback()
    if 0x0863 == wAddress:
        callback.put(wAxisID, RI_BUFFER_STATUS, Value)
    if 0x0228 == wAddress:
        callback.put(wAxisID, RD_POSITION, Value)
    if 0x02B2 == wAddress:
        callback.put(wAxisID, RD_POSITION, Value)
    if 0x022C == wAddress:
        callback.put(wAxisID, RD_VELOCITY, Value)
    if 0x0230 == wAddress:
        callback.put(wAxisID, RD_CURRENT, Value)


class Motor(MotorBase):
    def __init__(self, aid, model, connection, mode=ONLINE, resources=None):
        MotorBase.__init__(self, aid, model, connection, mode, resources)
        # 轴ID (Axis-ID)
        self.axis_id = self.config.get('id')
        # Technosoft config file
        self.file_descriptor = 0
        # Technosoft communication parameters
        self.host_id = 0
        self.baud_rate = 0
        # Technosoft driver version
        self.fwVer = 0x0000
        self.hwVer = 0x0000
        # First power on flag
        self.first_power_on = False
        # PVT related variables
        self.point_count = 0
        # Event callback
        self.callback = Callback()
        # TML_LIB loading
        if self.mode != OFFLINE:
            tp.create()

    def __del__(self):
        # TML_LIB unloading
        if self.mode != OFFLINE:
            tp.destroy()

    def get_last_error_text(self):
        """
            Get last error text from Technosoft Driver
        """
        try:
            return tp.TS_GetLastErrorText()
        except Exception as err:
            return "Get last error text failed(%s)" % repr(err)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize the motor,
            Opening comm channel, checking variable and register and power on motor.

            :return
        """
        buffer_length = 15
        if self.mode == OFFLINE:
            self.simulator.set_buffer_length(buffer_length)
            self.enabled = True
            return

        channel_name = self.connection['channel_name']
        try:
            channel_type = ast.literal_eval('tp.CHANNEL_' + self.connection['channel_type'].upper()) \
                           | ast.literal_eval('tp.PROTOCOL_' + self.connection['protocol'].upper())
        except AttributeError:
            error_message = "chosen protocol '" + str(self.connection['protocol']) + "' does not exist"
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        self.host_id = self.connection['host_id']
        self.baud_rate = self.connection['baud_rate']
        self.file_descriptor = tp.TS_OpenChannel(channel_name, channel_type, self.host_id, self.baud_rate)
        if self.file_descriptor < 0:
            error_message = self.message_filter("could not open channel", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        setup_file = self.config.setup_file
        setup_id = tp.TS_LoadSetup(setup_file)
        if setup_id < 0:
            error_message = self.message_filter("could not load setup", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        if not tp.TS_SetupAxis(self.axis_id, setup_id):
            error_message = self.message_filter("could not set up", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        if not tp.TS_SelectAxis(self.axis_id):
            error_message = self.message_filter("could not select", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        # check
        success, fw = tp.TS_GetLongVariable('fwVer')
        if not success:
            logger.warning(self.message_filter("could not read fwVer variable, set default variable", last_err=True))
            fw = CHECK_CODE
        if (fw & 0xFFFF0000) != CHECK_CODE:
            error_message = self.message_filter("get a illegal fwVer variable")
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)
        self.fwVer = fw & 0x0000FFFF

        success, hw = tp.TS_GetLongVariable('hwVer')
        if not success:
            logger.warning(self.message_filter("could not read hwVer variable, set default variable", last_err=True))
            hw = CHECK_CODE
        if (hw & 0xFFFF0000) != CHECK_CODE:
            error_message = self.message_filter("get a illegal hwVer variable")
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)
        self.hwVer = hw & 0x0000FFFF

        # 检验数据表前添加延迟
        time.sleep(0.5)

        if not tp.TS_DriveInitialisation():
            error_message = self.message_filter("could not execute drive initialization", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        tp.TS_Execute("SRB ICR, 0xFFFF, 0x8400")
        self.power_on()

        success = tp.TS_SetIntVariable('PVTBUFLEN', buffer_length)
        if not success:
            error_message = self.message_filter("could not set buffer length", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        self.first_power_on = False
        if self.config.get('encoder_type') == ABSOLUTE:
            if self.hwVer != 0x0001:
                error_message = self.message_filter("get an wrong hwVer variable")
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

            success, scr = tp.TS_GetIntVariable('SCR')
            if not success:
                error_message = self.message_filter("could not get SCR register", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)
            if (0xFFFF + scr + 1) != 0xA100:
                error_message = self.message_filter("get wrong SCR register")
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

            success, osr = tp.TS_GetIntVariable('OSR')
            if not success:
                error_message = self.message_filter("could not get OSR register", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)
            if osr != 0x608A:
                error_message = self.message_filter("get wrong OSR register")
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

            success, transmission = tp.TS_GetIntVariable('TRANSMISSION')
            if not success:
                error_message = self.message_filter("could not get TRANSMISSION register", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)
            if transmission != 0x0001:
                error_message = self.message_filter("get wrong TRANSMISSION register")
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

            success, init_position = tp.TS_GetLongVariable('initPos')
            if not success:
                error_message = self.message_filter("could not read init position", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

            success, install_position = tp.TS_GetLongVariable('installPos')
            if not success:
                error_message = self.message_filter("could not read install position", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

            success, offset_position = tp.TS_GetLongVariable('offsetPos')
            if not success:
                error_message = self.message_filter("could not read offset position", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

            success, powerUpFlag = tp.TS_GetLongVariable('powerUpFlag')
            if not success:
                error_message = self.message_filter("could not read powerUpFlag", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)
            if powerUpFlag == 0xF0F0:
                self.first_power_on = True
                offset = self.enc_to_deg(int((init_position - install_position) * self.config.get('epc') / 131072))
                success = tp.TS_SetLongVariable('powerUpFlag', 0x0000)
                if not success:
                    error_message = self.message_filter("could not set powerUpFlag", last_err=True)
                    raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)
                # self.set_position(offset)
        else:
            success, powerUpFlag = tp.TS_GetLongVariable('powerUpFlag')
            if success:
                if powerUpFlag == 0xF0F0:
                    self.first_power_on = True
                    success = tp.TS_SetLongVariable('powerUpFlag', 0x0000)
                    if not success:
                        error_message = self.message_filter("could not set powerUpFlag", last_err=True)
                        raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        success = tp.TS_SetTargetPositionToActual()
        if not success:
            error_message = self.message_filter("could not set target position to actual", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_INIT, error_message)

        if self.first_power_on:
            self.stop()

        if self.config.get('host_callback_mode'):
            if not self.callback.register:
                SRH_SRL_Mask = 0x0400
                MER_Mask = 0xFFFF
                tp.TS_SendDataToHost(self.host_id, SRH_SRL_Mask, MER_Mask)
                tp.TS_RegisterHandlerForUnrequestedDriveMessages(CallbackFunction)
                self.callback.register = True
        self.enabled = True

    def finalize(self):
        """
            Disconnect with driver

            :return:
        """
        self.shutdown()
        if self.mode != OFFLINE:
            if tp:
                self.power_off()
                tp.TS_CloseChannel(self.file_descriptor)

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

        success, fault_status = tp.TS_ReadStatus(tp.REG_SRH)
        if not success:
            error_message = self.message_filter("could read SRH register", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        fault_status &= 0x8000
        if fault_status:
            success, mer_status = tp.TS_ReadStatus(tp.REG_MER)
            if not success:
                error_message = self.message_filter("could read MER register", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            logger.warning(self.message_filter("in fault status, MER register: %s" % str(mer_status)))
            self.reset_fault_status()

        if not tp.TS_SetTargetPositionToActual():
            error_message = self.message_filter("could not set target position to actual", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        if not tp.TS_Power(tp.POWER_ON):
            error_message = self.message_filter("could not turn on power", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

        count = 0
        success, sAxiOn_flag = tp.TS_ReadStatus(tp.REG_SRL)
        start = time.monotonic()
        while not success or sAxiOn_flag & 32768 == 0:
            if time.monotonic() - start > 3:
                error_message = self.message_filter("power stage could not be enabled")
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            success, sAxiOn_flag = tp.TS_ReadStatus(tp.REG_SRL)
            time.sleep(0.1)

    def power_off(self):
        """
            Set motor power off

            :return:
        """
        if self.mode == OFFLINE:
            time.sleep(0.1)
            return

        if self.config.get('encoder_type') == ABSOLUTE:
            pass
            # if not tp.TS_Power(tp.POWER_OFF):

    def check_unrequested_messages(self):
        """
            Check the unrequested drive message
            As the same time, the driver will be post message to host
            Check callback function

            :return:
        """
        if self.mode == OFFLINE:
            return
        else:
            if self.config.get('host_callback_mode'):
                tp.TS_CheckForUnrequestedDriveMessages()

    def reset_fault_status(self):
        """
            Reset fault status on controlboard.

            :return:
        """
        if self.mode == OFFLINE:
            return
        else:
            if not tp.TS_Power(tp.POWER_OFF):
                error_message = self.message_filter("could not turn off power", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            success = tp.TS_ResetFault()
            if not success:
                error_message = self.message_filter("could not reset fault", last_err=True)
                logger.warning(error_message)
                # raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            time.sleep(0.1)
            # 检查重置情况
            success, fault_status = tp.TS_ReadStatus(tp.REG_SRH)
            if not success:
                error_message = self.message_filter("could read SRH register", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

            fault_status = fault_status & 0x8000
            if fault_status:
                error_message = self.message_filter("failed to reset fault", last_err=True)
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
            self.set_up_torque_motion(0)
            self.is_released = True

    def hold(self):
        """
            Stop the motion
            Motor will turn into hold status

            :return:
        """
        if self.is_released:
            self.stop()
            self.is_released = False

    def set_up_torque_motion(self, initial_current):
        """
            Setup torque motion and set initial current

            :param initial_current: Initial current

            :return:
        """
        self.motion_mode = MOTION_PT
        if self.mode == OFFLINE:
            return
        else:
            unit_initial_current = self.amp_to_ciu(initial_current)
            if not tp.TS_Execute('EREFT = ' + str(unit_initial_current) + ';'):
                error_message = self.message_filter("could not send initial current", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            if not tp.TS_Execute('EXTREF 0;'):
                error_message = self.message_filter("could not send external reference mode", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            if not tp.TS_Execute('MODE TES;'):
                error_message = self.message_filter("could not set mode to external torque mode", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            if not tp.TS_Execute('UPD;'):
                error_message = self.message_filter("could not update mode", last_err=True)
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
        if self.mode == OFFLINE:
            self.simulator.stop()
            if set_mode:
                self.motion_mode = MOTION_PP
            return

        velocity_limit = self.config.get('velocity_limit')
        velocity = abs(self.deg_to_enc(velocity_limit))
        velocity = self.enc_to_viu(velocity)
        acceleration_limit = self.config.get('acceleration_limit') * 2.0
        acceleration = abs(self.deg_to_enc(acceleration_limit))
        acceleration = self.enc_to_aiu(acceleration)
        if not tp.TS_Execute('CPOS = 0;'):
            error_message = self.message_filter("could not send CPOS", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        if not tp.TS_Execute('CSPD = ' + str(velocity) + ';'):
            error_message = self.message_filter("could not send CSPD", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        if not tp.TS_Execute('CACC = ' + str(acceleration) + ';'):
            error_message = self.message_filter("could not send CACC", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        if not tp.TS_Execute('MODE PP;'):
            error_message = self.message_filter("could not send MODE PP", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        if not tp.TS_Execute('UPD;'):
            error_message = self.message_filter("could not send UPD", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        if not tp.TS_Stop():
            error_message = self.message_filter("could not send stop command", last_err=True)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        if set_mode:
            self.motion_mode = MOTION_PP

    def run_position_trapezoidal(self, position, velocity, acceleration):
        """
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param position: Final position of motor in degrees [degree].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param acceleration: Time the motor takes to get to the final position in seconds [s].

            :return:
        """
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
            unit_position = int(round(self.deg_to_enc(position)))
            unit_velocity = abs(self.deg_to_enc(velocity))
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_acceleration = abs(self.deg_to_enc(acceleration))
            unit_acceleration = self.enc_to_aiu(unit_acceleration)
            self.simulator.move_absolute(unit_position, unit_velocity, unit_acceleration)
        else:
            unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            unit_velocity = abs(self.deg_to_enc(velocity))
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_acceleration = abs(self.deg_to_enc(acceleration))
            unit_acceleration = self.enc_to_aiu(unit_acceleration)
            if not tp.TS_MoveAbsolute(unit_position, unit_velocity, unit_acceleration,
                                      tp.UPDATE_IMMEDIATE, tp.FROM_REFERENCE):
                error_message = self.message_filter("could not send MoveAbsolute command", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            if not tp.TS_SetEventOnMotionComplete(tp.FALSE, tp.TRUE):
                error_message = self.message_filter("could not send SetEventOnMotionComplete command", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        self.motion_time = motion_time
        self.motion_start_time = time.monotonic()
        self.motion_position = position
        self.motion_mode = MOTION_PP

    def run_velocity_trapezoidal(self, velocity, acceleration):
        """
            Profile Velocity Mode.
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param acceleration: Time the motor takes to get to the final position in seconds [s].

            :return:
        """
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
        else:
            if not tp.TS_MoveVelocity(unit_velocity, unit_acceleration, tp.UPDATE_IMMEDIATE, tp.FROM_REFERENCE):
                error_message = self.message_filter("could not send MoveVelocity command", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            if not tp.TS_SetEventOnMotionComplete(tp.FALSE, tp.TRUE):
                error_message = self.message_filter("could not send SetEventOnMotionComplete command", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        self.motion_mode = MOTION_PV

    def run_position_trigger(self):
        if self.mode != OFFLINE:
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
        position_type = tp.ABSOLUTE_POSITION
        self.point_count = 0
        self.set_buffer_status(0)
        self.motion_mode = MOTION_CSP
        if self.mode == OFFLINE:
            unit_initial_position = int(round(self.deg_to_enc(initial_position)))
            unit_position = int(round(self.deg_to_enc(position)))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_duration = self.sec_to_tiu(duration)
            self.simulator.pvt_setup(unit_position, unit_velocity, unit_duration,
                                     self.point_count, unit_initial_position)
        else:
            unit_initial_position = int(round(self.deg_to_enc(initial_position + self.config.get('mechanical_offset'))))
            unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_duration = self.sec_to_tiu(duration)
            if not tp.TS_PVTSetup(tp.TRUE, tp.TRUE, tp.TRUE, tp.TRUE, tp.TRUE, 0, 8):
                logger.warning(self.message_filter("could not setup PVT motion", last_err=True))
                return False
            if not tp.TS_SendPVTFirstPoint(unit_position, unit_velocity, unit_duration, self.point_count,
                                           position_type, initial_position, tp.UPDATE_NONE, tp.FROM_REFERENCE):
                logger.warning(self.message_filter("could not send PVT first point", last_err=True))
                return False
        self.point_count += 1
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
        if self.point_count > 0:
            if self.mode == OFFLINE:
                unit_position = int(round(self.deg_to_enc(position)))
                unit_velocity = self.deg_to_enc(velocity)
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_duration = self.sec_to_tiu(duration)
                self.simulator.send_pvt_point(unit_position, unit_velocity, unit_duration, self.point_count % 128, last)
            else:
                unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
                unit_velocity = self.deg_to_enc(velocity)
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_duration = self.sec_to_tiu(duration)
                if not tp.TS_SendPVTPoint(unit_position, unit_velocity, unit_duration, self.point_count % 128):
                    error_message = self.message_filter("could not send SendPVTPoint command", last_err=True)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            self.point_count += 1
        else:
            return False

    def update_motion(self):
        """
            Update to PVT motion, the PVT motion start

            :return:
        """
        if self.mode == OFFLINE:
            return
        else:
            if not (self.point_count > 0 and tp.TS_UpdateImmediate()):
                error_message = self.message_filter("could not execute PVT motion", last_err=True)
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
        if self.mode == OFFLINE:
            return
        else:
            unit_current = self.amp_to_ciu(current)
            if not tp.TS_Execute('EREFT = ' + str(unit_current) + ';'):
                error_message = self.message_filter("could not set current", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_position(self, position):
        """
            Changing simultaneously the load position (APOS) and the target position values (TPOS),
            while keeping the same position error.
            Position is measured in ENC.

            :param position: Load position value

            :return:
        """
        if self.mode == OFFLINE:
            unit_position = int(round(self.deg_to_enc(position)))
            self.simulator.set_position(unit_position)
        else:
            unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            if not tp.TS_SetPosition(unit_position):
                error_message = self.message_filter("could not set position", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_buffer_status(self, buffer_status):
        """
            Set buffer status for this motor.

            :param buffer_status: Buffer status

            :return:
        """
        if self.mode == OFFLINE:
            self.simulator.set_buffer(int(buffer_status))
        else:
            if not tp.TS_Execute('PVTSTS = ' + str(int(buffer_status)) + ';'):
                error_message = self.message_filter("could not set buffer status", last_err=True)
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
            IO = 1
            if self.config.get('encoder_type') == ABSOLUTE:
                IO = 3

            success, value = tp.TS_SetMultipleOutputs2(IO, signal)
            if not success:
                error_message = self.message_filter("could not setup output", last_err=True)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def read_input(self):
        IO_input = 0
        if self.mode == OFFLINE:
            return IO_input
        else:
            (success, IO_input) = tp.TS_GetMultipleInputs('IN')
            if not success:
                error_message = self.message_filter("could not read IO input", last_err=True)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)
            status = IO_input
            # status = IO_input & 31
            # if self.config.get('encoder_type') == ABSOLUTE:
            #     status = IO_input & 111
            return status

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
            if not self.config.get('host_callback_mode'):
                success, position = tp.TS_GetLongVariable('APOS')
                if success:
                    if self.config.get('loop_control') == CLOSE:
                        position = self.enc_to_deg(position - self.config.get('mechanical_offset'))
                    else:
                        position = self.enc_to_deg(position - self.config.get('mechanical_offset'), encoder=True)
                    return position
                error_message = self.message_filter("could not read position", last_err=True)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)
            else:
                try:
                    if self.config.get('loop_control') == CLOSE:
                        position = self.enc_to_deg(self.callback.get(self.axis_id, RD_POSITION)) \
                                   - self.config.get('mechanical_offset')
                    else:
                        position = self.enc_to_deg(self.callback.get(self.axis_id, RD_POSITION), encoder=True) \
                                   - self.config.get('mechanical_offset')
                    return position
                except Exception as err:
                    error_message = self.message_filter("could not read position from callback")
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
            if not self.config.get('host_callback_mode'):
                (success, tmp) = tp.TS_GetFixedVariable('ASPD')
                if success:
                    tmp_msb = (tmp & 0xFFFF0000) >> 16
                    tmp_lsb = (tmp & 0xFFFF)
                    if tmp >= 0:
                        velocity = tmp_msb
                    else:
                        velocity = tmp_msb - 0xFFFF
                    if self.config.get('loop_control') == CLOSE:
                        velocity = self.viu_to_enc(velocity)
                        velocity = self.enc_to_deg(velocity)
                    else:
                        velocity = self.viu_to_enc(velocity)
                        velocity = self.enc_to_deg(velocity, encoder=True)
                    return velocity
                error_message = self.message_filter("could not read velocity", last_err=True)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)
            else:
                try:
                    tmp = self.callback.get(self.axis_id, RD_VELOCITY)
                    tmp_msb = (tmp & 0xFFFF0000) >> 16
                    tmp_lsb = (tmp & 0xFFFF)
                    if tmp >= 0:
                        velocity = tmp_msb
                    else:
                        velocity = tmp_msb - 0xFFFF
                    if self.config.get('loop_control') == CLOSE:
                        velocity = self.viu_to_enc(velocity)
                        velocity = self.enc_to_deg(velocity)
                    else:
                        velocity = self.viu_to_enc(velocity)
                        velocity = self.enc_to_deg(velocity, encoder=True)
                    return velocity
                except Exception as err:
                    error_message = self.message_filter("could not read velocity from callback")
                    raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def read_current(self):
        """
            Get current. Return None if not successful.

            :return: Current <float>
        """
        current = 0.0
        if self.mode == OFFLINE:
            return current
        else:
            if not self.config.get('host_callback_mode'):
                (success, current) = tp.TS_GetIntVariable('IQ')
                if success:
                    return self.ciu_to_amp(current)
                error_message = self.message_filter("could not read current", last_err=True)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)
            else:
                try:
                    current = self.ciu_to_amp(self.callback.get(self.axis_id, RD_CURRENT))
                    return current
                except Exception as err:
                    error_message = self.message_filter("could not read current from callback")
                    raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def read_fault_status(self):
        """
            Get fault status
            fault status is a 15 bit integer

            :return: fault status <integer>
        """
        status = {"fault": 0, "mer": 0, "der": 0, "der2": 0}
        if self.mode == OFFLINE:
            return status
        else:
            fault_status = 0
            success, fault_status = tp.TS_ReadStatus(tp.REG_SRH)
            if not success:
                error_message = self.message_filter("could read SRH register", last_err=True)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)
            else:
                fault_status = (fault_status & 0x8000) >> 15
                if fault_status:
                    success, mer_status = tp.TS_ReadStatus(tp.REG_MER)
                    success, der_status = tp.TS_ReadStatus(tp.REG_DER)
                    success, der2_status = tp.TS_ReadStatus(tp.REG_DER2)
                    status["msg"] = self.message_filter("raise an fault, mer: %s, der: %s, der2: %s"
                                                        % (mer_status, der_status, der2_status))
                    status['mer'] = mer_status
                    status['der'] = der_status
                    status['der2'] = der2_status
                    status["fault"] = 1
                return status

    def read_buffer_status(self):
        """
            Get buffer status
            buffer status is a 15 bit integer
            it includes much information including the buffer_low condition and the integrity count.

            :return: Buffer status <integer>
        """
        if self.mode == OFFLINE:
            return self.simulator.get_buffer_status()
        else:
            if not self.config.get('host_callback_mode'):
                success, buffer_status = tp.TS_GetIntVariable('PVTSTS')
                if success:
                    return buffer_status
                error_message = self.message_filter("could not read buffer status", last_err=True)
                raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)
            else:
                try:
                    return self.callback.get(self.axis_id, RI_BUFFER_STATUS)
                except Exception as err:
                    error_message = self.message_filter("could not read buffer status from callback")
                    raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

    def read_event_status(self):
        """
            Get event status. Return a flag on whether event has occurred or not

            :return : Event status
        """
        if self.mode == OFFLINE:
            return self.simulator.get_event_status()
        else:
            success, event_status = tp.TS_CheckEvent()
            if success:
                return bool(event_status)
            error_message = self.message_filter("could not read event status", last_err=True)
            raise CommError(XIMAGING_ERROR_DRIVER_COMM, error_message)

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
        return int(value / self.config.get('ts_s'))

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
        value /= 32767.0 / self.config.get('i_max_ps')
        return value

    def amp_to_ciu(self, value):
        """
            Convert current unit from [A] to [Internal Unit].

            :param value: The value need to convert

            :return : The value after convert
        """
        value *= self.config.get('mounting_direction')
        value *= 32767.0 / self.config.get('i_max_ps')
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
        return value

    def enc_to_deg(self, value, encoder=False):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert
            :param encoder: Convert mode

            :return : The value after convert
        """
        value = int(value)
        # 判断补码情况
        if value > 0 and value & 0x80000000 > 0:
            value = value - 0xFFFFFFFF
        if not encoder:
            value /= self.config.get('epc') / 360.0
        else:
            value /= (self.config.get('encoder_direction') * self.config.get('encoder_epc')) / 360.0
        value /= self.config.get('mounting_direction')
        return value
