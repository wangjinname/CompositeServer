# -*- coding: utf-8 -*-
# Thirdparty
import os
import time
import threading
from queue import Queue

# Location
from OmniLibs.driver.motors.jmciess.profile_iess import *

# Utils
from OmniLibs.driver.motors.motor import MotorBase
from OmniLibs.driver.motors.defines import *
from OmniLibs.utils.error import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /***********************************************      PVT Motion      ***********************************************/
# /********************************************************************************************************************/
class PVT(threading.Thread):
    interval = 0.01

    def __init__(self, motor):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        self.motor = motor

        # params
        self.initial_position = 0.0
        self.position = 0.0
        self.velocity = 0.0
        self.acceleration = 0.0
        # Target params
        self.event_status = True
        # PVT params
        self.point_buffer_size = PVT_BUFFER_SIZE_DEFAULT
        self.point_queue = Queue()
        self.point_queue_size = 0
        self.point_count = 0
        self.point_status = 0
        self.pvt_start = False
        # Active flag
        self.active = False
        self.start()

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def run(self):
        """
            Main loop
        """
        self.active = True
        while self.active:
            # Cyclic Synchronous Position Mode
            if self.motor.motion_mode == MOTION_CSP:
                if self.pvt_start:
                    self.event_status = False
                    if self.point_queue_size == 0:
                        if self.velocity != 0.0:
                            self.point_status = self.point_count | PVT_BUFFER_EMPTY
                        else:
                            self.point_status = self.point_count | PVT_BUFFER_EMPTY
                        self.velocity = 0.0
                        self.acceleration = 0.0
                        self.pvt_start = False
                        self.event_status = True
                    else:
                        point = self.point_queue.get()
                        self.point_queue_size -= 1
                        if point is not None:
                            self.position = point[0]
                            self.velocity = point[1]
                            time.sleep(point[2])
                            # if self.point_queue_size >= self.point_buffer_size:
                            #     self.point_status = self.point_count | PVT_BUFFER_FULL
                            # elif 0 <= self.point_queue_size < int(self.point_buffer_size / 2):
                            #     self.point_status = self.point_count | PVT_BUFFER_LOW
                            # else:
                            #     self.point_status = self.point_count
                            if 0 <= self.point_queue_size < int(self.point_buffer_size / 2):
                                self.point_status = self.point_count | PVT_BUFFER_LOW
                            else:
                                self.point_status = self.point_count
                        else:
                            self.velocity = 0.0
                            self.acceleration = 0.0
                            self.pvt_start = False
                            self.event_status = True
                # time.sleep(0.01)
            time.sleep(0.01)

    def update_motion(self):
        """
            Update to PVT motion, the PVT motion start

            :return:
        """
        self.pvt_start = True
        self.event_status = False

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
        self.point_queue.queue.clear()
        self.point_count = count - 1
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
        if ((self.point_count + 1) & MAX_PVT_COUNT) == count:
            # if self.point_queue_size >= self.point_buffer_size:
            #     self.point_status = self.point_count | PVT_BUFFER_FULL
            # else:
            self.point_queue.put([position, velocity, duration, count, last])
            self.point_queue_size += 1
            self.point_count = (self.point_count + 1) & MAX_PVT_COUNT
            self.point_status = self.point_count
            if 0 <= self.point_queue_size < int(self.point_buffer_size / 2):
                self.point_status = self.point_status | PVT_BUFFER_LOW

    def set_position(self, position):
        """
            Changing simultaneously the load position,
            Position is measured in ENC.

            :param position: Load position value

            :return:
        """
        self.position = position

    def set_buffer_length(self, buffer_length):
        """
            Set buffer length for this pvt motion.

            :param buffer_length: Buffer length

            :return:
        """
        self.point_buffer_size = buffer_length

    def set_buffer(self, buffer_status):
        """
            Set buffer status for this pvt motion.

            :param buffer_status: Buffer status

            :return:
        """
        self.point_status = buffer_status

    def get_buffer_status(self):
        """
            Get buffer status

            :return: Buffer status
        """
        return self.point_status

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
        self.velocity = 0.0
        self.acceleration = 0.0
        self.event_status = 1
        self.point_queue.queue.clear()
        self.point_queue.put(None)

    def finalize(self):
        """
            pvt motion finalize

            :return:
        """
        if self.pvt_start:
            self.stop()
        self.active = False
        self.join()


# /********************************************************************************************************************/
# /*********************************************      Motor JMC IESS      *********************************************/
# /********************************************************************************************************************/
class Motor(MotorBase):
    def __init__(self, aid, model, connection, mode=ONLINE, resources=None):
        MotorBase.__init__(self, aid, model, connection, mode, resources)
        # 轴ID (Node-ID)
        self.axis_id = self.config.get('id')
        # 创建CAN-Open网络
        self.canopen = self.connection['canopen']
        # CAN网络节点句柄
        self.__eds_file = os.path.join(self.config.motor_config_path,
                                       self.config.get('motor'), "%s.eds" % self.config.get('motor'))
        self.node = BaseNodeJMCIESS(self.axis_id, self.__eds_file)
        # PVT Motion
        self.pvt_motion = PVT(self)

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

            # Load eds configuration
            self.node.load_configuration()

            # Read PDO configuration from node
            self.node.tpdo.read()
            # Re-map TxPDO1
            self.node.tpdo[1].clear()
            self.node.tpdo[1].cob_id = 0x180 + self.axis_id
            (index, subindex) = ODJMCIESS.OD_STATUS_WORD
            self.node.tpdo[1].add_variable(index)
            (index, subindex) = ODJMCIESS.OD_MODES_OF_OPERATION_DISPLAY
            self.node.tpdo[1].add_variable(index)
            (index, subindex) = ODJMCIESS.OD_ERROR_REGISTER
            self.node.tpdo[1].add_variable(index)
            self.node.tpdo[1].trans_type = 1
            self.node.tpdo[1].event_timer = 0
            self.node.tpdo[1].enabled = True
            if self.config.get('host_callback_mode'):
                # Set TPDO2
                self.node.tpdo[2].clear()
                self.node.tpdo[2].cob_id = 0x280 + self.axis_id
                (index, subindex) = ODJMCIESS.OD_ACTUAL_POSITION_VALUE
                self.node.tpdo[2].add_variable(index)
                # (index, subindex) = ODJMCIESS.OD_TORQUE_ACTUAL_VALUE
                # self.node.tpdo[2].add_variable(index)
                self.node.tpdo[2].trans_type = 1
                self.node.tpdo[2].event_timer = 0
                self.node.tpdo[2].enabled = True
                # Set TPDO3
                self.node.tpdo[3].clear()
                self.node.tpdo[3].cob_id = 0x380 + self.axis_id
                (index, subindex) = ODJMCIESS.OD_ACTUAL_VELOCITY
                self.node.tpdo[3].add_variable(index)
                self.node.tpdo[3].trans_type = 1
                self.node.tpdo[3].event_timer = 0
                self.node.tpdo[3].enabled = True
            # Save new Read PDO configuration to node
            self.node.tpdo.save()

            # # Write PDO configuration from node
            self.node.rpdo.read()
            # Re-map RxPDO1
            self.node.rpdo[1].clear()
            self.node.rpdo[1].cob_id = 0x200 + self.axis_id
            (index, subindex) = ODJMCIESS.OD_CONTROL_WORD
            self.node.rpdo[1].add_variable(index)
            (index, subindex) = ODJMCIESS.OD_MODES_OF_OPERATION
            self.node.rpdo[1].add_variable(index)
            self.node.rpdo[1].trans_type = 0xFF
            # self.node.rpdo[1].event_timer = 0
            self.node.rpdo[1].enabled = True
            # Save new Write PDO configuration to node
            self.node.rpdo.save()

            # Sync Control word state to rpdo
            (index, subindex) = ODJMCIESS.OD_CONTROL_WORD
            self.node.rpdo[1][index].raw = StateJMCIESS.CW_OPERATION_ENABLED
            (index, subindex) = ODJMCIESS.OD_MODES_OF_OPERATION
            self.node.rpdo[1][index].raw = OperationMode.PROFILED_POSITION

            # Setup JMC IESS Driver state machine
            self.node.setup_state_machine()
            # Make sure to load SYNC data
            self.node.tpdo[1].wait_for_reception()
            # # Avoid fake Operation Enable state
            # self.node.state = 'READY TO SWITCH ON'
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

            # Check Error Code
            (index, subindex) = ODJMCIESS.OD_ERROR_REGISTER
            error_code = self.node.sdo[index].raw & 0x7F  # bit0~6 valid
            if error_code != DeviceError.DE_READY_TO_SWITCH_ON:
                logger.warning(self.message_filter("Errorcode Register(0x1001) is %s" % error_code))
                self.node.reset_from_fault()
                logger.info(self.message_filter("reset from fault state"))

            if set_mode:
                # Make sure switching in the OPERATION ENABLED state
                # Before switching from another operation mode to position mode (PP, CSP)
                # Assign the actual position to the target position
                (target_index, target_subindex) = ODJMCIESS.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODJMCIESS.OD_ACTUAL_POSITION_VALUE
                self.node.sdo[target_index].raw = self.node.sdo[actual_index].raw
                # Switch operation mode in the PROFILED POSITION mode
                self.node.op_mode = 'PROFILED POSITION'
                self.motion_mode = MOTION_PP
            # Power on
            self.node.state = 'OPERATION ENABLED'
            time.sleep(0.1)
            logger.info(self.message_filter("power on, current statusword: %s" % self.node.statusword))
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
            self.node.state = 'SWITCH ON DISABLED'
            # Make sure switch to SWITCH ON DISABLED state
            # time.sleep(1)
            logger.info(self.message_filter("power off, current statusword: %s" % self.node.statusword))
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
                self.node.reset_from_fault()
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
            initial = self.read("read_current")
            self.set_up_torque_motion(initial * 0.95)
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
                # Set torque slope
                (index, subindex) = ODJMCIESS.OD_TORQUE_SLOPE
                self.node.sdo[index].raw = int(30000)
                # Set initial torque
                unit_initial = self.amp_to_ciu(initial)
                (index, subindex) = ODJMCIESS.OD_TARGET_TORQUE
                self.node.sdo[index].raw = int(unit_initial)
                # Change Operation mode
                self.set_op_mode(MOTION_PT)
                # Check Power State
                self.power_on(set_mode=False)
                # Wait for reaching target torque
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateJMCIESS.SW_MASK['FAULT']
                    if statusword & mask == bits:
                        error_message = self.message_filter("in fault state")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateJMCIESS.SW_MASK['FAULT REACTION ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("in fault reaction active state")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateJMCIESS.SW_MASK['MOTION COMPLETED']
                    if statusword & mask == bits:
                        break
                    time.sleep(0.01)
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

            (mask, bits) = StateJMCIESS.SW_MASK['MOTION COMPLETED']
            if not bool(self.node.check_statusword() & mask == bits) and self.node.state == 'OPERATION ENABLED':
                # self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED | StateJMCIESS.CW_HALT
                # # Quick stop
                (quick_stop_index, quick_stop_subindex) = ODJMCIESS.OD_QUICK_STOP_OPTION_CODE
                self.node.sdo[quick_stop_index].raw = OptionQuickStop.BRAKING_FAST_AND_TURN_DISABLE
                self.node.state = 'QUICK STOP ACTIVE'

                (index, subindex) = ODJMCIESS.OD_MODES_OF_OPERATION
                self.node.sdo[index].raw = OperationMode.NO_MODE

                # Make sure quick stop is done
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateJMCIESS.SW_MASK['FAULT']
                    if statusword & mask == bits:
                        error_message = self.message_filter("in fault state")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateJMCIESS.SW_MASK['FAULT REACTION ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("in fault reaction active state")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateJMCIESS.SW_MASK['MOTION RUNNING']
                    if bool(statusword & mask != bits):
                        break
                    time.sleep(0.05)
                # Power on
                # self.power_on(set_mode)

                time.sleep(0.5)
                (index, subindex) = ODJMCIESS.OD_ACTUAL_POSITION_VALUE
                position = self.node.tpdo_value[index]
                (index, subindex) = ODJMCIESS.OD_TARGET_POSITION
                self.node.sdo[index].raw = position
                self.run_position_trigger()

            if set_mode:
                self.set_op_mode(MOTION_PP)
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

            # Quick stop
            (quick_stop_index, quick_stop_subindex) = ODJMCIESS.OD_QUICK_STOP_OPTION_CODE
            self.node.sdo[quick_stop_index].raw = OptionQuickStop.BRAKING_FAST_AND_TURN_DISABLE
            self.node.state = 'QUICK STOP ACTIVE'
            # Make sure quick stop is done
            while True:
                statusword = self.node.check_statusword()
                (mask, bits) = StateJMCIESS.SW_MASK['FAULT']
                if statusword & mask == bits:
                    error_message = self.message_filter("in fault state")
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                (mask, bits) = StateJMCIESS.SW_MASK['FAULT REACTION ACTIVE']
                if statusword & mask == bits:
                    error_message = self.message_filter("in fault reaction active state")
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                (mask, bits) = StateJMCIESS.SW_MASK['MOTION COMPLETED']
                if bool(statusword & mask == bits):
                    break
                time.sleep(0.05)
            # Power on
            # self.power_on(set_mode)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("collision failed with error: %s" % repr(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def calibrate(self):
        """
            Motor Homing

            :return:
        """
        calibration_mode = self.config.get('calibration_mode')
        # calibration_direction = self.config.get('calibration_direction')
        calibration_factor = self.config.get('calibration_factor')
        calibration_vel1 = self.config.get('calibration_vel1')
        # calibration_vel2 = self.config.get('calibration_vel2')

        velocity_limit_in_deg = self.config.get('velocity_limit')
        if calibration_vel1 is None:
            calibration_vel1 = self.config.get('velocity_in_deg')
        else:
            if calibration_vel1 > velocity_limit_in_deg:
                error_message = self.message_filter("velocity out of range")
                logger.error(error_message)
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        # if calibration_vel2 is None:
        #     calibration_vel2 = self.config.get('velocity_in_deg')
        # else:
        #     if calibration_vel2 > velocity_limit_in_deg:
        #         error_message = self.message_filter("velocity out of range")
        #         logger.error(error_message)
        #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        if self.mode == OFFLINE:
            self.motion_mode = MOTION_HOMING
            return

        unit_position = int(round(self.deg_to_enc(calibration_factor)))
        unit_velocity1 = abs(self.deg_to_enc(calibration_vel1))
        unit_velocity1 = self.enc_to_viu(unit_velocity1)
        # unit_velocity2 = abs(self.deg_to_enc(calibration_vel2))
        # unit_velocity2 = self.enc_to_viu(unit_velocity2)
        # Change Operation mode
        self.set_op_mode(MOTION_HOMING)
        # Check Power State
        if self.node.state != 'OPERATION ENABLED':
            self.power_on(set_mode=False)
        # Clear Command Trigger
        self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED
        # # Set Homing offset
        (index, subindex) = ODJMCIESS.OD_HOME_OFFSET
        self.node.sdo[index].raw = unit_position
        # Set Homing mechanical origin speed
        (index, subindex) = ODJMCIESS.OD_HOMING_MECHANICAL_ORIGIN_VELOCITY
        self.node.sdo[index][subindex].raw = unit_velocity1
        # Set Homing speed
        (index, subindex) = ODJMCIESS.OD_HOMING_VELOCITY
        self.node.sdo[index][subindex].raw = unit_velocity1
        # Set Homing acceleration
        (index, subindex) = ODJMCIESS.OD_HOMING_ACCELERATION
        self.node.sdo[index].raw = int(unit_velocity1 * 1.5)
        # Set Homing mode
        (index, subindex) = ODJMCIESS.OD_HOMING_METHOD
        self.node.sdo[index].raw = calibration_mode
        # # Set to homing mode
        # self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED | StateJMCIESS.CW_HOMING_START
        # time.sleep(0.01)
        # self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED
        # time.sleep(0.01)
        # Start homing
        self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED | StateJMCIESS.CW_HOMING_START
        time.sleep(0.01)
        # Wait for HOMING COMPLETE
        while True:
            statusword = self.node.check_statusword()
            (mask, bits) = StateJMCIESS.SW_MASK['FAULT']
            if statusword & mask == bits:
                error_message = self.message_filter("in fault state")
                logger.error(error_message)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            (mask, bits) = StateJMCIESS.SW_MASK['FAULT REACTION ACTIVE']
            if statusword & mask == bits:
                error_message = self.message_filter("in fault reaction active state")
                logger.error(error_message)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            (mask, bits) = StateJMCIESS.SW_MASK['HOMING ERROR']
            if statusword & mask == bits:
                error_message = self.message_filter("homing error")
                logger.error(error_message)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            (mask, bits) = StateJMCIESS.SW_MASK['HOMING COMPLETED']
            if bool(self.node.check_statusword() & mask == bits):
                break
            time.sleep(0.1)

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
                unit_acceleration = self.deg_to_enc(acceleration)
                unit_acceleration = abs(self.enc_to_aiu(unit_acceleration))
                self.simulator.move_absolute(unit_position, unit_velocity, unit_acceleration)
                self.motion_mode = MOTION_PP
            else:
                unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
                unit_velocity = abs(self.deg_to_enc(velocity))
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_acceleration = self.deg_to_enc(acceleration)
                unit_acceleration = abs(self.enc_to_aiu(unit_acceleration))
                # Change Operation mode
                self.set_op_mode(MOTION_PP)
                # Check Power State
                if self.node.state != 'OPERATION ENABLED':
                    self.power_on(set_mode=False)
                # Clear Command Trigger
                self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED \
                    | StateJMCIESS.CW_PP_CHANGE_SET_IMMEDIATELY \
                    | StateJMCIESS.CW_PP_CONTINUOUS
                # Set motion parameters
                (index, subindex) = ODJMCIESS.OD_TARGET_POSITION
                self.node.sdo[index].raw = unit_position
                (index, subindex) = ODJMCIESS.OD_PROFILE_VELOCITY
                self.node.sdo[index].raw = unit_velocity
                (index, subindex) = ODJMCIESS.OD_PROFILE_ACCELERATION
                self.node.sdo[index].raw = unit_acceleration
                (index, subindex) = ODJMCIESS.OD_PROFILE_DECELERATION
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
        """
            Profile Position Mode.
            Move with trapezoidal speed profile.
            Trigger motion starting

            :return:
        """
        try:
            if self.mode == ONLINE:
                # Motion start (Set new point and Immediate update)
                self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED \
                    | StateJMCIESS.CW_PP_NEW_SET_POINT \
                    | StateJMCIESS.CW_PP_CHANGE_SET_IMMEDIATELY \
                    | StateJMCIESS.CW_PP_CONTINUOUS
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
                            error_message = self.message_filter("motion reset timed out, target: %s, current: %s"
                                                                % (self.motion_position, current_position))
                            logger.warning(error_message)
                            if offset > self.config.get('motion_complete_limit'):
                                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
                            else:
                                break
                        time.sleep(0.01)
                self.node.controlword = StateJMCIESS.CW_OPERATION_ENABLED \
                    | StateJMCIESS.CW_PP_CHANGE_SET_IMMEDIATELY \
                    | StateJMCIESS.CW_PP_CONTINUOUS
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
            unit_acceleration = self.deg_to_enc(acceleration)
            unit_acceleration = abs(self.enc_to_aiu(unit_acceleration))
            if self.mode == OFFLINE:
                self.simulator.move_velocity(unit_velocity, unit_acceleration)
                self.motion_mode = MOTION_PV
            else:
                # Change Operation mode
                self.set_op_mode(MOTION_PV)
                # Check Power State
                if self.node.state != 'OPERATION ENABLED':
                    self.power_on(set_mode=False)
                (index, subindex) = ODJMCIESS.OD_PROFILE_VELOCITY
                self.node.sdo[index].raw = unit_velocity
                (index, subindex) = ODJMCIESS.OD_PROFILE_ACCELERATION
                self.node.sdo[index].raw = unit_acceleration
                (index, subindex) = ODJMCIESS.OD_PROFILE_DECELERATION
                self.node.sdo[index].raw = unit_acceleration
                # Wait for accelerating to target velocity
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateJMCIESS.SW_MASK['FAULT']
                    if statusword & mask == bits:
                        error_message = self.message_filter("in fault state")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateJMCIESS.SW_MASK['FAULT REACTION ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("in fault reaction active state")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateJMCIESS.SW_MASK['MOTION COMPLETED']
                    if statusword & mask == bits:
                        break
                    time.sleep(0.01)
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
                self.set_buffer_status(0)
                self.pvt_motion.pvt_setup(unit_position, unit_velocity, unit_duration, 0, unit_initial_position)
                self.motion_mode = MOTION_CSP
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
                if self.motion_mode == MOTION_PT and current is not None:
                    unit_current = self.amp_to_ciu(current)
                    (index, subindex) = ODJMCIESS.OD_TARGET_TORQUE
                    self.node.sdo[index].raw = int(unit_current)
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
            error_message = self.message_filter("read output function is not supported on this driver")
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
                (index, subindex) = ODJMCIESS.OD_ACTUAL_POSITION_VALUE
                if not self.config.get('host_callback_mode'):
                    position = self.node.sdo[index].raw
                    position = self.enc_to_deg(position, encoder=True) - self.config.get('mechanical_offset')
                else:
                    position = self.node.tpdo_value[index]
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
                (index, subindex) = ODJMCIESS.OD_ACTUAL_VELOCITY
                if not self.config.get('host_callback_mode'):
                    velocity = self.node.sdo[index].raw
                    velocity = self.viu_to_enc(velocity)
                    velocity = self.enc_to_deg(velocity, encoder=True)
                else:
                    velocity = self.node.tpdo_value[index]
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
                (index, subindex) = ODJMCIESS.OD_TORQUE_ACTUAL_VALUE
                if not self.config.get('host_callback_mode'):
                    current = self.node.sdo[index].raw
                    return self.ciu_to_amp(current)
                else:
                    current = self.node.tpdo_value[index]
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
                (index, subindex) = ODJMCIESS.OD_TORQUE_ACTUAL_VALUE
                if not self.config.get('host_callback_mode'):
                    torque = self.node.sdo[index].raw
                    return self.ciu_to_amp(torque)
                else:
                    torque = self.node.tpdo_value[index]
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

            :return: fault status <integer>
        """
        try:
            status = {"fault": 0, 'collision': 0, "msg": ""}
            if self.mode == OFFLINE:
                return status
            else:
                (index, subindex) = ODJMCIESS.OD_ERROR_REGISTER
                error_status = self.node.tpdo_value[index]
                status["fault"] = error_status
                if error_status != DeviceError.DE_READY_TO_SWITCH_ON:
                    status["msg"] = self.message_filter("raise an fault, error code: %s" % error_status)
                    if error_status == DeviceError.DE_CONTROL_ERROR:
                        status["collision"] = 1
                return status
        except OmniError as err:
            raise err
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
                if self.motion_mode == MOTION_CSP:
                    return self.pvt_motion.get_event_status()
                else:
                    (mask, bits) = StateJMCIESS.SW_MASK['MOTION COMPLETED']
                    return bool(self.node.check_statusword() & mask == bits)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = self.message_filter("read event status failed with error: %s" % repr(err))
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    # ///////////////////////////////////////////////////////////
    # Operation Mode Change function declarations
    # ///////////////////////////////////////////////////////////
    def set_op_mode(self, mode):
        if mode == MOTION_PP:
            # Operation mode not match
            if self.node.op_mode != 'PROFILED POSITION':
                # Make sure switching in the OPERATION ENABLED state
                self.node.state = 'OPERATION ENABLED'
                # Before switching from another operation mode to position mode (PP, CSP)
                # Assign the actual position to the target position
                (target_index, target_subindex) = ODJMCIESS.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODJMCIESS.OD_ACTUAL_POSITION_VALUE
                self.node.sdo[target_index].raw = self.node.sdo[actual_index].raw
                # Switch operation mode in the PROFILED POSITION mode
                self.node.op_mode = 'PROFILED POSITION'
            self.motion_mode = MOTION_PP
        if mode == MOTION_PV:
            if self.node.op_mode != 'PROFILED VELOCITY':
                # Make sure switching in the SWITCH ON DISABLED state
                # The target velocity takes effect once the drive is switched to OPERATION ENABLED state
                self.node.state = 'SWITCH ON DISABLED'
                time.sleep(0.3)
                # Before switching from another operation mode to PV mode
                # Assign the target velocity to 0 plus/s
                (index, subindex) = ODJMCIESS.OD_PROFILE_VELOCITY
                self.node.sdo[index].raw = 0
                # Switch operation mode in the PROFILED VELOCITY mode
                self.node.op_mode = 'PROFILED VELOCITY'
            self.motion_mode = MOTION_PV
        if mode == MOTION_PT:
            if self.node.op_mode != 'PROFILED TORQUE':
                # # Make sure switching in the SWITCH ON DISABLED state
                # # The target torque takes effect once the drive is switched to OPERATION ENABLED state
                # self.node.state = 'SWITCH ON DISABLED'
                # time.sleep(0.3)
                # # Before switching from another operation mode to PT mode
                # # Assign the target torque to 0 plus/s
                # (index, subindex) = ODLD2CAN7010.OD_TARGET_TORQUE
                # self.node.sdo[index].raw = 0
                # Switch operation mode in the PROFILED TORQUE mode
                self.node.op_mode = 'PROFILED TORQUE'
            self.motion_mode = MOTION_PT
        if mode == MOTION_HOMING:
            # Operation mode not match
            if self.node.op_mode != 'HOMING':
                # Make sure switching in the OPERATION ENABLED state
                self.node.state = 'OPERATION ENABLED'
                # Switch operation mode in the HOMING mode
                self.node.op_mode = 'HOMING'
            self.motion_mode = MOTION_HOMING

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
        value = value / self.config.get('ts_s')
        value = self.deg_to_enc(value * 360 / self.config.get('transmission_ratio'))
        value /= self.config.get('mounting_direction')
        return value  # rps * 0.1 to °/s

    def enc_to_viu(self, value):
        """
            Convert speed unit from [enc/s] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        value = self.config.get('transmission_ratio') * self.enc_to_deg(value) / 360
        value *= self.config.get('mounting_direction')
        ivalue = int(value * self.config.get('ts_s'))
        if abs(ivalue) < 1:
            ivalue = 1 * value / abs(value)
        return int(ivalue)  # °/s to rps * 0.1

    # Acceleration/Deceleration unit conversion
    def enc_to_aiu(self, value):
        """
            Convert acceleration unit from [enc/s2] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        value = self.config.get('transmission_ratio') * self.enc_to_deg(value) / 360
        value *= self.config.get('mounting_direction')
        ivalue = int(value * self.config.get('ts_s'))
        if abs(ivalue) < 1:
            ivalue = 1 * value / abs(value)
        return int(ivalue)  # °/s to rps * 0.1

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
        return value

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
            value -= 0xFFFFFFFF
        if not encoder:
            value /= self.config.get('epc') / 360.0
        else:
            value /= (self.config.get('encoder_direction') * self.config.get('encoder_epc')) / 360.0
        value /= self.config.get('mounting_direction')
        return value
