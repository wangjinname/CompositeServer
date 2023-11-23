# Thirdparty
import os
import time

# Location
from OmniLibs.driver.motors.zeroerr.profile_zeroerr import *

# Utils
from OmniLibs.driver.motors.motor import MotorBase
from OmniLibs.driver.motors.defines import *
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages.canopen import Network


# /********************************************************************************************************************/
# /*********************************************      Motor ZeroErr      **********************************************/
# /********************************************************************************************************************/
class Motor(MotorBase):
    def __init__(self, aid, model, connection, mode=ONLINE, resources=None):
        MotorBase.__init__(self, aid, model, connection, mode, resources)
        # 轴ID (Node-ID)
        self.axis_id = self.config.get('id')
        # 创建CAN-Open网络
        self.canopen = Network(self.connection['bus'], self.connection['notifier'])
        # CAN网络节点句柄
        self.__eds_file = os.path.join(self.config.motor_config_path,
                                       self.config.get('motor'), "ZeroErr Driver_V1.5.eds")
        self.node = BaseNodeZeroErr(self.axis_id, self.__eds_file)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self):
        """
            Initialize the motor,
            Opening comm channel, checking variable and register and power on motor.

            :return
        """
        try:
            if self.mode == OFFLINE:
                self.enabled = True
                return

            # region Initialize CAN-Open node
            self.canopen.connect()
            self.canopen.check()
            self.canopen.add_node(self.node)

            # Reset NMT communication node
            self.node.nmt.state = 'RESET COMMUNICATION'
            # Wait for MNT bootup, NMT Heartbeat actived.
            try:
                self.node.nmt.wait_for_bootup(15)
            except Exception as err:
                logger.warning(self.message_filter(str(err)))
            # Set NMT to operational, All data exchanges including SDOs and PDOs are allowed
            self.node.nmt.state = 'OPERATIONAL'
            logger.debug("Set Motor %s NMT to operational, Current NMT state: %s, "
                         "All data exchanges including SDOs and PDOs are allowed."
                         % (self.axis_id, self.node.nmt.state))

            # Check error log
            (index, subindex) = ODZeroErr.OD_PREDEFINED_ERROR_FIELD
            error_log = self.node.sdo[index]
            logger.debug(self.message_filter("checking error log from CAN-Open network"))
            for error in error_log.values():
                logger.warning(self.message_filter("error {0} was found in the log".format(error.raw)))

            # Load eds configuration
            self.node.load_configuration()

            # # Set Communication cycle period
            # (index, subindex) = ODZeroErr.OD_COMMUNICATION_CYCLE_PERIOD
            # self.node.sdo[index].raw = 1
            # # Set Guard time
            # (index, subindex) = ODZeroErr.OD_GUARD_TIME
            # self.node.sdo[index].raw = 100
            # # Set Life time factor
            # (index, subindex) = ODZeroErr.OD_LIFE_TIME_FACTOR
            # self.node.sdo[index].raw = 3
            # # Set COB-ID EMCY
            # (index, subindex) = ODZeroErr.OD_COBID_EMCY
            # self.node.sdo[index].raw = 0x80 + int(self.axis_id, 16)  # COB-ID = 0x80 + Node-ID
            # # Reset error log
            # (index, subindex) = ODZeroErr.OD_PREDEFINED_ERROR_FIELD
            # self.node.sdo[index][subindex].raw = 0

            # Read PDO configuration from node
            self.node.tpdo.read()
            # Re-map TxPDO1
            self.node.tpdo[1].clear()
            self.node.tpdo[1].cob_id = 0x180 + self.axis_id
            (index, subindex) = ODZeroErr.OD_STATUS_WORD
            self.node.tpdo[1].add_variable(index)
            (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION_DISPLAY
            self.node.tpdo[1].add_variable(index)
            (index, subindex) = ODZeroErr.OD_ERROR_CODE
            self.node.tpdo[1].add_variable(index)
            self.node.tpdo[1].trans_type = 1
            self.node.tpdo[1].event_timer = 0
            self.node.tpdo[1].enabled = True
            if self.config.get('host_callback_mode'):
                # Set TPDO2
                self.node.tpdo[2].clear()
                self.node.tpdo[2].cob_id = 0x280 + self.axis_id
                (index, subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                self.node.tpdo[2].add_variable(index)
                (index, subindex) = ODZeroErr.OD_TORQUE_SENSOR
                self.node.tpdo[2].add_variable(index)
                self.node.tpdo[2].trans_type = 1
                self.node.tpdo[2].event_timer = 0
                self.node.tpdo[2].enabled = True
                # Set TPDO3
                self.node.tpdo[3].clear()
                self.node.tpdo[3].cob_id = 0x380 + self.axis_id
                (index, subindex) = ODZeroErr.OD_ACTUAL_VELOCITY
                self.node.tpdo[3].add_variable(index)
                (index, subindex) = ODZeroErr.OD_MOTOR_ACTUAL_CUEENT
                self.node.tpdo[3].add_variable(index)
                self.node.tpdo[3].trans_type = 1
                self.node.tpdo[3].event_timer = 0
                self.node.tpdo[3].enabled = True
            # Save new Read PDO configuration to node
            self.node.tpdo.save()

            # Write PDO configuration from node
            self.node.rpdo.read()
            # Re-map RxPDO1
            self.node.rpdo[1].clear()
            self.node.rpdo[1].cob_id = 0x200 + self.axis_id
            (index, subindex) = ODZeroErr.OD_CONTROL_WORD
            self.node.rpdo[1].add_variable(index)
            (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
            self.node.rpdo[1].add_variable(index)
            self.node.rpdo[1].trans_type = 0xFF
            # self.node.rpdo[1].event_timer = 0
            self.node.rpdo[1].enabled = True
            # Save new Write PDO configuration to node
            self.node.rpdo.save()

            # Transmit SYNC every 100 ms
            try:
                self.canopen.sync.start(0.05)
            except Exception as err:
                logger.warning(self.message_filter(str(err)))
            # Setup ZeroErr Driver state machine
            self.node.setup_ZeroErr_state_machine()
            # Make sure to load SYNC data
            time.sleep(0.5)

            # Power on motor
            self.power_on()
            # Set motion to PP mode
            # endregion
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

            if self.node.state == "FAULT":
                (index, subindex) = ODZeroErr.OD_ERROR_CODE
                error_code = self.node.sdo[index].raw
                logger.warning(self.message_filter("Errorcode Register(0x603F) is %s" % error_code))
                self.node.reset_from_fault()
                logger.info(self.message_filter("reset from fault state"))
            # Avoid fake Operation Enable state
            self.node.state = 'SWITCH ON DISABLED'
            # Make sure switch to SWITCH ON DISABLED state
            time.sleep(1)
            if set_mode:
                # Make sure switching in the OPERATION ENABLED state
                # Before switching from another operation mode to position mode (PP, CSP)
                # Assign the actual position to the target position
                (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                self.node.sdo[target_index].raw = self.node.sdo[actual_index].raw
                # Switch operation mode in the PROFILED POSITION mode
                self.node.op_mode = 'PROFILED POSITION'
                self.motion_mode = MOTION_PP
            # Power on
            self.node.state = 'OPERATION ENABLED'
            time.sleep(0.5)
            logger.info(self.message_filter("power on, current statusword: %s" % self.node.statusword))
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
            self.node.state = 'SWITCH ON DISABLED'
            # Make sure switch to SWITCH ON DISABLED state
            time.sleep(1)
            logger.info(self.message_filter("power off, current statusword: %s" % self.node.statusword))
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
                self.node.reset_from_fault()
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
                return
            else:
                # Operation mode not match
                if self.node.op_mode != 'PROFILED TORQUE':
                    # Make sure switching in the SWITCH ON DISABLED state
                    # The target torque takes effect once the drive is switched to OPERATION ENABLED state
                    self.node.state = 'SWITCH ON DISABLED'
                    time.sleep(0.5)
                    # Switch operation mode in the PROFILED TORQUE mode
                    self.node.op_mode = 'PROFILED TORQUE'
                    # Before switching from another operation mode to PT mode
                    # Assign the target torque to 0 plus/s
                    (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                    self.node.sdo[index].raw = 0
                    # Switch to OPERATION ENABLED state
                    self.node.state = 'OPERATION ENABLED'
                    self.motion_mode = MOTION_PT
                # Set initial torque
                unit_initial = self.amp_to_ciu(initial)
                (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                self.node.sdo[index].raw = int(unit_initial)
                # Wait for reaching target torque
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateZeroErr.SW_MASK['INTERNAL LIMIT ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("exseeds internal limit")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                    if statusword & mask == bits:
                        break
                    time.sleep(0.01)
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
                return

            (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
            if not bool(self.node.check_statusword() & mask == bits):
                # Quick stop
                self.node.state = 'QUICK STOP ACTIVE'
                # Make sure quick stop, and auto switch to SWITCH ON DISABLE state
                time.sleep(1)
                # # Make sure quick stop is done
                # # TODO 需要判断急停是否结束
                # while True:
                #     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                #     if bool(self.node.check_statusword() & mask == bits):
                #         break
                #     time.sleep(0.1)
                # Clear target position
                (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                self.node.sdo[target_index].raw = self.node.sdo[actual_index].raw
                # Clear target velocity
                (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
                self.node.sdo[index].raw = 0
                # Clear target torque
                (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                self.node.sdo[index].raw = 0
                # re power on
                self.power_on(set_mode)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("finalized failed with error: %s" % repr(err))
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

            (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
            if not bool(self.node.check_statusword() & mask == bits):
                # Quick stop
                self.node.state = 'QUICK STOP ACTIVE'
                # Make sure quick stop, and auto switch to SWITCH ON DISABLE state
                time.sleep(1)
                # # Make sure quick stop is done
                # # TODO 需要判断急停是否结束
                # while True:
                #     (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                #     if bool(self.node.check_statusword() & mask == bits):
                #         break
                #     time.sleep(0.1)
                # Clear target position
                (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                self.node.sdo[target_index].raw = self.node.sdo[actual_index].raw
                # Clear target velocity
                (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
                self.node.sdo[index].raw = 0
                # Clear target torque
                (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                self.node.sdo[index].raw = 0
                # re power on
                # self.power_on(set_mode)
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

            :param position: Final position of motor in degrees [degree].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param acceleration: Time the motor takes to get to the final position in seconds [s].

            :return:
        """
        try:
            # velocity_limit_in_deg = self.config.get('velocity_limit')
            # acceleration_limit_in_deg = self.config.get('acceleration_limit')
            # if velocity is None:
            #     velocity = self.config.get('velocity_in_deg')
            # else:
            #     if velocity > velocity_limit_in_deg:
            #         error_message = self.message_filter("velocity out of range")
            #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            # if acceleration is None:
            #     acceleration = self.config.get('acceleration_in_deg')
            # else:
            #     if acceleration > acceleration_limit_in_deg:
            #         error_message = self.message_filter("acceleration out of range")
            #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            control_error_time = self.config.get('control_error_time')
            motion_complete_ratio = self.config.get('motion_complete_ratio')
            current_position = self.read("read_position")
            self.motion_range = abs(current_position - position)
            motion_time = ((self.motion_range * 2 / abs(velocity))
                           + control_error_time) * motion_complete_ratio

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
                # Operation mode not match
                if self.node.op_mode != 'PROFILED POSITION':
                    # Make sure switching in the OPERATION ENABLED state
                    self.node.state = 'OPERATION ENABLED'
                    # Before switching from another operation mode to position mode (PP, CSP)
                    # Assign the actual position to the target position
                    (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                    (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                    self.node.sdo[target_index].raw = node.sdo[actual_index].raw
                    # Switch operation mode in the PROFILED POSITION mode
                    self.node.op_mode = 'PROFILED POSITION'
                    self.motion_mode = MOTION_PP
                # Clear Command Trigger
                self.node.controlword = StateZeroErr.CW_OPERATION_ENABLED
                # Set motion parameters
                (index, subindex) = ODZeroErr.OD_TARGET_POSITION
                self.node.sdo[index].raw = unit_position
                (index, subindex) = ODZeroErr.OD_PROFILE_VELOCITY
                self.node.sdo[index].raw = unit_velocity
                (index, subindex) = ODZeroErr.OD_PROFILE_ACCELERATION
                self.node.sdo[index].raw = unit_acceleration
                (index, subindex) = ODZeroErr.OD_PROFILE_DECELERATION
                self.node.sdo[index].raw = unit_acceleration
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
                # Motion start (Set new point and Immediate update)
                time.sleep(0.05)
                self.node.controlword = StateZeroErr.CW_OPERATION_ENABLED \
                    | StateZeroErr.CW_PP_NEW_SET_POINT
                # Wait for Target value acknowledge
                timeout = time.monotonic() + 2.0
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateZeroErr.SW_MASK['INTERNAL LIMIT ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("exseeds internal limit")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateZeroErr.SW_MASK['TARGET VALUE ACKNOWLEDGE']
                    if statusword & mask == bits:
                        break
                    if time.monotonic() > timeout:
                        logger.warning(self.message_filter("wait for TARGET VALUE ACKNOWLEDGE timed out"))
                        break
                    time.sleep(0.01)
                # Clear Command Trigger
                time.sleep(0.1)
                self.node.controlword = StateZeroErr.CW_OPERATION_ENABLED
                # Wait for MOTION COMPLETE reset
                if self.motion_range > 0.1:
                    timeout = time.monotonic() + 0.1
                    while True:
                        statusword = self.node.check_statusword()
                        (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                        if statusword & mask == 0x00:
                            break
                        if time.monotonic() > timeout:
                            logger.warning(self.message_filter("motion reset timed out"))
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

            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param acceleration: Time the motor takes to get to the final position in seconds [s].

            :return:
        """
        try:
            velocity_limit_in_deg = self.config.get('velocity_limit')
            acceleration_limit_in_deg = self.config.get('acceleration_limit')
            if velocity is None:
                velocity = self.config.get('velocity_in_deg')
            else:
                if velocity > velocity_limit_in_deg:
                    error_message = self.message_filter("velocity out of range", last_err=False)
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            if acceleration is None:
                acceleration = self.config.get('acceleration_in_deg')
            else:
                if acceleration > acceleration_limit_in_deg:
                    error_message = self.message_filter("acceleration out of range", last_err=False)
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_acceleration = abs(self.deg_to_enc(acceleration))
            unit_acceleration = self.enc_to_aiu(unit_acceleration)
            if self.mode == OFFLINE:
                self.simulator.move_velocity(unit_velocity, unit_acceleration)
            else:
                # Operation mode not match
                if self.node.op_mode != 'PROFILED VELOCITY':
                    # Make sure switching in the SWITCH ON DISABLED state
                    # The target velocity takes effect once the drive is switched to OPERATION ENABLED state
                    self.node.state = 'SWITCH ON DISABLED'
                    time.sleep(0.5)
                    # Switch operation mode in the PROFILED VELOCITY mode
                    self.node.op_mode = 'PROFILED VELOCITY'
                    # Before switching from another operation mode to PV mode
                    # Assign the target velocity to 0 plus/s
                    (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
                    self.node.sdo[index].raw = 0
                    # Switch to OPERATION ENABLED state
                    self.node.state = 'OPERATION ENABLED'
                    self.motion_mode = MOTION_PV
                (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
                self.node.sdo[index].raw = unit_velocity
                (index, subindex) = ODZeroErr.OD_PROFILE_ACCELERATION
                self.node.sdo[index].raw = unit_acceleration
                (index, subindex) = ODZeroErr.OD_PROFILE_DECELERATION
                self.node.sdo[index].raw = unit_acceleration
                # Wait for accelerating to target velocity
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateZeroErr.SW_MASK['INTERNAL LIMIT ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("exseeds internal limit")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                    if statusword & mask == bits:
                        break
                    time.sleep(0.01)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("run velocity trapezoidal failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def wait_for_motor(self, io_bit=None, io_status=None):
        """
            Wait for motion stop. Only used for Profile Position Mode.

            :param io_bit: List or integer of input bit that are to be waited for.
            :param io_status: List or integer of input bit that are to be matching.

            :return: Flag on whether motion is stopped.
        """
        try:
            if self.motion_mode != MOTION_PP:
                logger.warning(self.message_filter("is unable to wait for motion stop in %s mode" % self.motion_mode))
                return False

            bit_checking = False
            if io_bit is not None and io_status is not None:
                bit_checking = True

            event_status = self.read("read_event_status")
            if event_status:
                if not bit_checking:
                    # check control error in open loop
                    if self.config.get('loop_control') == OPEN:
                        position = self.read("read_position")
                        motion_complete_limit = self.config.get('motion_complete_limit')
                        error = abs(position - self.motion_position)
                        if error > motion_complete_limit:
                            error_message = "Failed in wait for motors when Joint %s motion losing timing, " \
                                            "current: %s, target: %s" \
                                            % (str(self.id), position, self.motion_position)
                            self.motion_event = MOTION_LOST_TIMING
                            raise ExecuteError(XIMAGING_ERROR_DRIVER_MOTION_LOST_TIMING, error_message)
                return True

            fault_status = self.read("read_fault_status")
            if fault_status['fault']:
                error_message = "Failed in wait for motors when Joint %s in fault status(%s)" \
                                % (self.id, fault_status)
                self.motion_event = MOTION_FAULT
                raise ExecuteError(XIMAGING_ERROR_DRIVER_MOTION_FAULT, error_message)

            # 超时检查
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
                unit_current = self.amp_to_ciu(current)
                (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                self.node.sdo[index].raw = int(unit_current)
                # Wait for reaching target torque
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateZeroErr.SW_MASK['INTERNAL LIMIT ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("exseeds internal limit")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                    if statusword & mask == bits:
                        break
                    time.sleep(0.01)
        except Exception as err:
            error_message = self.message_filter("set current failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def set_output(self, signal):
        """
            Set output signal.

            :param signal: Output signal

            :return:
        """
        try:
            if self.mode == OFFLINE:
                return
            else:
                if signal > 3:
                    error_message = self.message_filter("signal out of range")
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

                (index, subindex) = ODZeroErr.OD_DIGITAL_OUTPUTS
                self.node.sdo[index].raw = signal << 16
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
            IO_input = 0
            if self.mode == OFFLINE:
                return IO_input
            else:
                (index, subindex) = ODZeroErr.OD_DIGITAL_INPUTS
                IO_input = self.node.sdo[index].raw >> 16
                return IO_input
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
                (index, subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                if not self.config.get('host_callback_mode'):
                    position = self.node.sdo[index].raw
                    position = self.enc_to_deg(position, encoder=True) - self.config.get('mechanical_offset')
                else:
                    position = self.node.tpdo_value[index]
                    position = self.enc_to_deg(position, encoder=True) - self.config.get('mechanical_offset')
                return position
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
                (index, subindex) = ODZeroErr.OD_ACTUAL_VELOCITY
                if not self.config.get('host_callback_mode'):
                    velocity = self.node.sdo[index].raw
                    velocity = self.viu_to_enc(velocity)
                    velocity = self.enc_to_deg(velocity, encoder=True)
                else:
                    velocity = self.node.tpdo_value[index]
                    velocity = self.viu_to_enc(velocity)
                    velocity = self.enc_to_deg(velocity, encoder=True)
                return velocity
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
                (index, subindex) = ODZeroErr.OD_MOTOR_ACTUAL_CUEENT
                if not self.config.get('host_callback_mode'):
                    current = self.node.sdo[index].raw
                    return self.ciu_to_amp(current)
                else:
                    current = self.node.tpdo_value[index]
                    return self.ciu_to_amp(current)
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
                (index, subindex) = ODZeroErr.OD_TORQUE_SENSOR
                if not self.config.get('host_callback_mode'):
                    torque = self.node.sdo[index].raw
                    return torque
                else:
                    torque = self.node.tpdo_value[index]
                    return torque
        except Exception as err:
            error_message = self.message_filter("read torque failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def read_fault_status(self):
        """
            Get fault status
            fault status is a 16 bit integer

            :return: fault status <integer>
        """
        status = {"fault": 0, "mer": 0, "der": 0, "der2": 0}
        if self.mode == OFFLINE:
            return status
        else:
            (index, subindex) = ODZeroErr.OD_ERROR_CODE
            error_status = self.node.tpdo_value[index]
            status["fault"] = error_status
            return status

    def read_event_status(self):
        """
            Get event status. Return a flag on whether event has occurred or not

            :return: Event status
        """
        try:
            if self.mode == OFFLINE:
                return self.simulator.get_event_status()
            else:
                (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                return bool(self.node.check_statusword() & mask == bits)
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
        return int(value / self.config.get('ts_s'))

    def enc_to_viu(self, value):
        """
            Convert speed unit from [enc/s] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        return int(value * self.config.get('ts_s'))

    # Acceleration/Deceleration unit conversion
    def enc_to_aiu(self, value):
        """
            Convert acceleration unit from [enc/s2] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        ts_s = self.config.get('ts_s')
        return int(value * ts_s * ts_s)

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
        # 判断补码情况
        if value > 0 and value & 0x80000000 > 0:
            value = value - 0xFFFFFFFF
        if not encoder:
            value /= self.config.get('epc') / 360.0
        else:
            value /= (self.config.get('encoder_direction') * self.config.get('encoder_epc')) / 360.0
        value /= self.config.get('mounting_direction')
        return value
