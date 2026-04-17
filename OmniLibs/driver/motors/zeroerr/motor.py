# -*- coding: utf-8 -*-
# Thirdparty
import os
import sys
import threading
import time
from queue import Queue

# Location
from OmniLibs.driver.motors.zeroerr.profile_zeroerr import *
# Custom
from OmniLibs.driver.motors.zeroerr.zeroerr_custom import CANBusCustom, OD, TargetReachState

# Utils
from SitePackages import PcanError

from OmniLibs.driver.motors.motor import MotorBase
from OmniLibs.driver.motors.defines import *
from OmniLibs.utils.error import *
from OmniLibs import logger


# /********************************************************************************************************************/
# /***********************************************      PVT Motion      ***********************************************/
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
        # Record
        self.last_position = 0
        self.last_velocity = 0
        # PVT params
        self.max_count = max_count
        self.buffer_size = buffer_size
        self.queue = Queue()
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
        (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
        (cw_index, cw_subindex) = ODZeroErr.OD_CONTROL_WORD

        if sys.version_info > (3, 10):
            msg_due_time = time.perf_counter_ns()
            period = int(round(PVT_DURATION * 1e9))
            NANOSECONDS_IN_SECOND: Final[int] = 1_000_000_000
        else:
            msg_due_time = time.perf_counter()
            period = PVT_DURATION
            NANOSECONDS_IN_SECOND = None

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
                        # Wait for sync
                        # self.motor.canopen.sync.wait_for_reception(duration * 1.1)
                        # Set value to CSP rpdo
                        self.motor.node.rpdo[1][target_index].raw = position
                        self.motor.node.rpdo[1][cw_index].raw = StateZeroErr.CW_OPERATION_ENABLED \
                            | StateZeroErr.CW_PP_NEW_SET_POINT
                        # if not self.motor.node.rpdo[1].is_periodic:
                        self.motor.node.rpdo[1].transmit()
                        self.last_position = position
                        self.last_velocity = velocity
                        # time.sleep(duration)
                        # if self.motor.node.state != "OPERATION ENABLED":
                        #     self.stop()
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
                        # time.sleep(duration)
                        # continue
                        if sys.version_info > (3, 10):
                            period = int(round(duration * 1e9))
                        else:
                            period = duration
                    else:
                        # self.status = self.count | PVT_BUFFER_EMPTY
                        self.pvt_start = False
                        self.event_status = 1
            # time.sleep(0.001)
            # Compensate for the time it takes to send the message
            if sys.version_info > (3, 10):
                msg_due_time += period
                delay_ns = msg_due_time - time.perf_counter_ns()
                if delay_ns > 0:
                    time.sleep(delay_ns / NANOSECONDS_IN_SECOND)
            else:
                delay = period - (time.perf_counter() - msg_due_time)
                if delay > 0:
                    time.sleep(delay)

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
        self.queue_size = 0
        self.count = count - 1
        self.status = 0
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
            if not self.status & PVT_BUFFER_EMPTY:
                self.status = self.count
                if 0 <= self.queue_size < int(self.buffer_size / 2):
                    self.status = self.status | PVT_BUFFER_LOW

        if self.motor.node.state != "OPERATION ENABLED":
            self.stop()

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
            # self.status = self.count | PVT_BUFFER_EMPTY
            self.queue.put(None)
            # self.pvt_start = False
            # self.event_status = 1

    def finalize(self):
        self.stop()
        self.active = False
        self.join()


# /********************************************************************************************************************/
# /*********************************************      Motor ZeroErr      **********************************************/
# /********************************************************************************************************************/
class Motor(MotorBase):
    TIMEOUT = 2.0

    def __init__(self, aid, model, connection, mode=ONLINE, resources=None):
        MotorBase.__init__(self, aid, model, connection, mode, resources)
        # 轴ID (Node-ID)
        self.axis_id = self.config.get('id')
        if self.mode != OFFLINE:
            # 创建CAN-Open网络
            self.canopen = self.connection['canopen']
            # CAN网络节点句柄
            self.__eds_file = os.path.join(self.config.motor_config_path,
                                           self.config.get('motor'), "ZeroErr Driver_V1.5_M.eds")
            self.node = BaseNodeZeroErr(self.axis_id, self.__eds_file)
            # PVT Motion
            self.pvt_motion = PVT(self, MAX_PVT_COUNT, PVT_BUFFER_SIZE_DEFAULT)
            # CAN网络节点句柄  用于web示教器上关节停止时不报错
            self.bus = CANBusCustom(self.axis_id, self.connection['bus'], self.connection['notifier'])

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
                error_message = self.message_filter(str(err))
                logger.error(error_message)
                raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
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
                (index, subindex) = ODZeroErr.OD_MOTOR_ACTUAL_CURRENT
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
            (index, subindex) = ODZeroErr.OD_TARGET_POSITION
            self.node.rpdo[1].add_variable(index)
            self.node.rpdo[1].trans_type = 0xFF
            # self.node.rpdo[1].event_timer = 0
            self.node.rpdo[1].enabled = True

            # Re-map RxPDO2
            self.node.rpdo[2].clear()
            self.node.rpdo[2].cob_id = 0x300 + self.axis_id
            (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
            self.node.rpdo[2].add_variable(index)
            self.node.rpdo[2].trans_type = 0xFF
            # self.node.rpdo[2].event_timer = 0
            self.node.rpdo[2].enabled = True
            # Save new Write PDO configuration to node
            self.node.rpdo.save()

            # Sync rpdo
            (index, subindex) = ODZeroErr.OD_CONTROL_WORD
            self.node.rpdo[1][index].raw = StateZeroErr.CW_SWITCH_ON_DISABLED
            (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
            (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
            actual_value = self.node.sdo[actual_index].raw
            self.node.rpdo[1][target_index].raw = actual_value
            (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
            self.node.rpdo[2][index].raw = OperationMode.PROFILED_POSITION

            # Setup ZeroErr Driver state machine
            self.node.setup_ZeroErr_state_machine()
            # Make sure to load SYNC data
            self.node.tpdo[1].wait_for_reception()
            # # Avoid fake Operation Enable state
            # self.node.state = 'SWITCH ON DISABLED'
            # # Make sure switch to SWITCH ON DISABLED state
            # time.sleep(0.5)
            # # Check Error Code
            # (index, subindex) = ODZeroErr.OD_ERROR_CODE
            # error_code = self.node.sdo[index].raw
            # if error_code != DeviceError.DE_READY_TO_SWITCH_ON:
            #     error_message = self.message_filter("Errorcode Register(0x603F) is %s" % error_code)
            #     if error_code in DeviceError.FATAL_ERROR:
            #         logger.error(error_message)
            #         raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            #     elif error_code == DeviceError.DE_STO_IS_ACTIVATED:
            #         (index, subindex) = ODZeroErr.OD_DIGITAL_INPUTS
            #         signal = self.node.sdo[index].raw
            #         if signal & 0x10000 == 0:
            #             error_message = self.message_filter("STO is actived")
            #             logger.error(error_message)
            #             raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
            #     logger.warning(error_message)
            #     self.node.reset_from_fault()
            #     logger.info(self.message_filter("reset from fault state"))

            # Initialized CAN Bus custom
            self.bus.initialize()
            # Power on motor
            self.power_on()
            # endregion
            self.enabled = True
        except OmniError as err:
            raise err
        except PcanError as err:
            error_message = self.message_filter("initialized failed with communication bus error: %s" % str(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        except SdoCommunicationError as err:
            error_message = self.message_filter("initialized failed with communication error: %s" % str(err))
            logger.error(error_message)
            raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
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

            # Check Error Code
            (index, subindex) = ODZeroErr.OD_ERROR_CODE
            error_code = self.node.sdo[index].raw
            if error_code != DeviceError.DE_READY_TO_SWITCH_ON:
                error_message = self.message_filter("Errorcode Register(0x603F) is %s, detail: %s"
                                                    % (error_code, DeviceError.MESSAGE_REPORT[error_code]))
                if error_code in DeviceError.FATAL_ERROR:
                    logger.error(error_message)
                    raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                elif error_code == DeviceError.DE_STO_IS_ACTIVATED:
                    (index, subindex) = ODZeroErr.OD_DIGITAL_INPUTS
                    signal = self.node.sdo[index].raw
                    if signal & 0x10000 == 0:
                        error_message = self.message_filter("STO is actived, Emergency stop")
                        logger.error(error_message)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                logger.warning(error_message)
                self.node.reset_from_fault()
                logger.info(self.message_filter("reset from fault state"))

            # Set to default mode
            if set_mode:
                self.set_op_mode(MOTION_PP)
            # Power on
            if self.node.state != 'OPERATION ENABLED':
                self.node.state = 'OPERATION ENABLED'
                time.sleep(0.3)
            # logger.info(self.message_filter("power on, current statusword: %s" % self.node.statusword))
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
            # time.sleep(0.2)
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
            self.set_up_torque_motion(initial)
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
                # Change Operation mode
                self.set_op_mode(MOTION_PT)
                # Set initial torque
                unit_initial = self.amp_to_ciu(initial)
                (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                self.node.sdo[index].raw = int(unit_initial)
                # Check Power State
                self.power_on(set_mode=False)
                # Wait for reaching target torque
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateZeroErr.SW_MASK['INTERNAL LIMIT ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("exseeds internal limit")
                        logger.error(error_message)
                        self.power_off()
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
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

            # Stop pvt motion
            if self.motion_mode == MOTION_CSP:
                self.pvt_motion.stop()
            else:
                if not self.read_event_status() and self.node.state == 'OPERATION ENABLED':
                    # # Quick stop
                    # # (quick_stop_index, quick_stop_subindex) = ODZeroErr.OD_QUICK_STOP_OPTION_CODE
                    # # self.node.sdo[quick_stop_index].raw = OptionQuickStop.BRAKING_FAST_AND_ENERGIZED
                    # try:
                    #     self.node.state = 'QUICK STOP ACTIVE'
                    # except Exception as err:
                    #     logger.warning(self.message_filter(str(err)))
                    # # # Make sure quick stop, and auto switch to SWITCH ON DISABLE state
                    # # timeout = time.monotonic() + 0.2
                    # # while True:
                    # #     if self.node.state == 'SWITCH ON DISABLE':
                    # #         break
                    # #     if time.monotonic() > timeout:
                    # #         logger.warning(self.message_filter("stop, wait for QUICK STOP ACTIVE timed out"))
                    # #         break
                    # #     time.sleep(0.05)
                    # # Clear target position
                    # (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                    # (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                    # actual_value = self.node.sdo[actual_index].raw
                    # self.node.sdo[target_index].raw = actual_value
                    # self.node.rpdo[1][target_index].raw = actual_value
                    # # Clear target velocity
                    # (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
                    # self.node.sdo[index].raw = 0
                    # # Clear target torque
                    # (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                    # self.node.sdo[index].raw = 0
                    # # Power on
                    # # self.node.state = 'OPERATION ENABLED'
                    # # time.sleep(0.2)
                    # self.power_off()

                    # Custom
                    # Quick stop
                    default_dec = 262144  # 90 degree/s
                    self.bus.transmit(OD.OD_PROFILE_DECELERATION, default_dec)
                    self.bus.transmit(OD.OD_MOTION_STOP)
                    # Make sure quick stop is done
                    # TODO 需要判断急停是否结束
                    timeout = time.monotonic() + self.TIMEOUT
                    while True:
                        if time.monotonic() > timeout:
                            break
                        state = self.bus.transmit(OD.OD_TARGET_REACH_STATE)
                        if state != TargetReachState.RUNNING:
                            break
                        time.sleep(0.01)
                    # Power off
                    self.power_off()

            if set_mode:
                self.set_op_mode(MOTION_PP)
        except OmniError as err:
            logger.warning(err.message)
            # raise err
        except Exception as err:
            error_message = self.message_filter("stop failed with error: %s" % repr(err))
            logger.warning(error_message)
            # raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def collision(self):
        """
            Stop the motion by collision mode

            :return:
        """
        try:
            if self.mode == OFFLINE:
                self.simulator.stop()
                return

            if self.motion_mode == MOTION_CSP:
                self.pvt_motion.stop()
            # Quick stop
            # (quick_stop_index, quick_stop_subindex) = ODZeroErr.OD_QUICK_STOP_OPTION_CODE
            # self.node.sdo[quick_stop_index].raw = OptionQuickStop.BRAKING_FAST_AND_TURN_DISABLE
            try:
                self.node.state = 'QUICK STOP ACTIVE'
            except Exception as err:
                logger.warning(self.message_filter(str(err)))
            # # Make sure quick stop, and auto switch to SWITCH ON DISABLE state
            # timeout = time.monotonic() + 0.5
            # while True:
            #     (mask, bits) = StateZeroErr.SW_MASK['SWITCH ON DISABLED']
            #     if bool(self.node.check_statusword() & mask == bits):
            #         break
            #     if time.monotonic() > timeout:
            #         logger.warning(self.message_filter("collision, wait for QUICK STOP ACTIVE timed out"))
            #         break
            #     time.sleep(0.05)
            # Clear target position
            (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
            (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
            actual_value = self.node.sdo[actual_index].raw
            self.node.sdo[target_index].raw = actual_value
            self.node.rpdo[1][target_index].raw = actual_value
            # Clear target velocity
            (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
            self.node.sdo[index].raw = 0
            # Clear target torque
            (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
            self.node.sdo[index].raw = 0
            # Power on
            # self.node.state = 'OPERATION ENABLED'
            # time.sleep(0.2)
            # Release brake
            if self.config.get("collision_brake_release"):
                time.sleep(0.2)
                self.node.state = 'SWITCH ON DISABLED'
                time.sleep(0.3)
                (index, subindex) = ODZeroErr.OD_RELEASE_BRAKE
                self.node.sdo[index].raw = 1
                time.sleep(0.3)
        except OmniError as err:
            logger.warning(err.message)
            # raise err
        except Exception as err:
            error_message = self.message_filter("collision failed with error: %s" % repr(err))
            logger.error(error_message)
            # raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)

    def recover(self):
        """
            Recover from error state

            :return:
        """
        # if self.mode != OFFLINE:
        #     # Hold brake
        #     if self.config.get("collision_brake_release"):
        #         (index, subindex) = ODZeroErr.OD_RELEASE_BRAKE
        #         self.node.sdo[index].raw = 0
        #         time.sleep(0.3)

        self.power_on()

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
                unit_acceleration = abs(self.deg_to_enc(acceleration))
                unit_acceleration = self.enc_to_aiu(unit_acceleration)
                self.simulator.move_absolute(unit_position, unit_velocity, unit_acceleration)
                self.motion_mode = MOTION_PP
            else:
                unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
                unit_velocity = abs(self.deg_to_enc(velocity))
                unit_velocity = self.enc_to_viu(unit_velocity)
                unit_acceleration = abs(self.deg_to_enc(acceleration))
                unit_acceleration = self.enc_to_aiu(unit_acceleration)
                # Change Operation mode
                self.set_op_mode(MOTION_PP)
                # Check Power State
                # if self.node.state != 'OPERATION ENABLED':
                self.power_on(set_mode=False)
                # Clear Command Trigger
                # self.node.controlword = StateZeroErr.CW_OPERATION_ENABLED | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
                (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                self.node.sdo[index].raw = StateZeroErr.CW_OPERATION_ENABLED | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
                # Set motion parameters
                (index, subindex) = ODZeroErr.OD_TARGET_POSITION
                self.node.sdo[index].raw = unit_position
                self.node.rpdo[1][index].raw = unit_position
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
                # self.node.controlword = StateZeroErr.CW_OPERATION_ENABLED \
                #     | StateZeroErr.CW_PP_NEW_SET_POINT | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
                (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                self.node.sdo[index].raw = StateZeroErr.CW_OPERATION_ENABLED \
                    | StateZeroErr.CW_PP_NEW_SET_POINT | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
                # Wait for Target value acknowledge
                timeout = time.monotonic() + 0.5
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateZeroErr.SW_MASK['INTERNAL LIMIT ACTIVE']
                    if statusword & mask == bits:
                        error_message = self.message_filter("exseeds internal limit")
                        logger.error(error_message)
                        self.power_off()
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
                    (mask, bits) = StateZeroErr.SW_MASK['TARGET VALUE ACKNOWLEDGE']
                    if statusword & mask == bits:
                        break
                    if time.monotonic() > timeout:
                        logger.warning(self.message_filter("wait for TARGET VALUE ACKNOWLEDGE timed out, "
                                                           "Current statusword: %s" % statusword))
                        # self.power_off()
                        # raise ConnError(XIMAGING_ERROR_DRIVER_CONN,
                        #                 self.message_filter("wait for TARGET VALUE ACKNOWLEDGE timed out"))
                        break
                    time.sleep(0.01)
                # Clear Command Trigger
                time.sleep(0.05)
                # self.node.controlword = StateZeroErr.CW_OPERATION_ENABLED | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
                (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                self.node.sdo[index].raw = StateZeroErr.CW_OPERATION_ENABLED | StateZeroErr.CW_PP_CHANGE_SET_IMMEDIATELY
                # Wait for MOTION COMPLETE reset
                logger.info(self.message_filter("Wait for MOTION COMPLETE reset, range: %s, option mode: %s"
                                                % (self.motion_range, self.node.op_mode)))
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
                                self.power_off()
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
            unit_acceleration = abs(self.deg_to_enc(acceleration))
            unit_acceleration = self.enc_to_aiu(unit_acceleration)
            if self.mode == OFFLINE:
                self.simulator.move_velocity(unit_velocity, unit_acceleration)
                self.motion_mode = MOTION_PV
            else:
                # Change Operation mode
                self.set_op_mode(MOTION_PV)
                # Check Power State
                # if self.node.state != 'OPERATION ENABLED':
                self.power_on(set_mode=False)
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
                        self.power_off()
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
                    position = self.read("read_position")
                    error_message = "Failed in wait for motors when Joint %s motion timed out, " \
                                    "position: %s" % (str(self.id), position)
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
                # Motion start (Set new point and Immediate update)
                # if self.node.state == "FAULT":
                #     (index, subindex) = ODZeroErr.OD_ERROR_CODE
                #     error_code = self.node.sdo[index].raw
                #     logger.warning(self.message_filter("Errorcode Register(0x603F) is %s" % error_code))
                #     self.node.reset_from_fault()
                #     logger.info(self.message_filter("reset from fault state"))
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
                self.set_op_mode(MOTION_CSP)
                # Check Power State
                # if self.node.state != 'OPERATION ENABLED':
                self.power_on(set_mode=False)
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
                if self.motion_mode == MOTION_PT and current is not None:
                    unit_current = self.amp_to_ciu(current)
                    (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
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
            if self.mode == OFFLINE:
                return
            else:
                if signal > 3:
                    error_message = self.message_filter("signal out of range")
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

                (index, subindex) = ODZeroErr.OD_DIGITAL_OUTPUTS
                self.node.sdo[index].raw = signal << 16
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
            io_input = 0
            if self.mode == OFFLINE:
                return io_input
            else:
                (index, subindex) = ODZeroErr.OD_DIGITAL_INPUTS
                io_input = self.node.sdo[index].raw >> 16
                return io_input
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
                (index, subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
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
                (index, subindex) = ODZeroErr.OD_MOTOR_ACTUAL_CURRENT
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
                (index, subindex) = ODZeroErr.OD_TORQUE_SENSOR
                if not self.config.get('host_callback_mode'):
                    torque = self.node.sdo[index].raw
                    return self.tiu_to_tqe(torque)
                else:
                    torque = self.node.tpdo_value[index]
                    return self.tiu_to_tqe(torque)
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
            status = {"fault": 0, "emergency": 0, "msg": ""}
            if self.mode == OFFLINE:
                return status
            else:
                (index, subindex) = ODZeroErr.OD_ERROR_CODE
                error_status = self.node.tpdo_value[index]
                status["fault"] = error_status
                if error_status != DeviceError.DE_READY_TO_SWITCH_ON:
                    status["msg"] = self.message_filter("raise an fault, error code: %s, detail: %s"
                                                        % (error_status, DeviceError.MESSAGE_REPORT[error_status]))
                    if error_status == DeviceError.DE_STO_IS_ACTIVATED:
                        status["emergency"] = 1
                    else:
                        (index, subindex) = ODZeroErr.OD_DIGITAL_INPUTS
                        signal = self.node.sdo[index].raw
                        if signal & 0x10000 == 0:
                            status["emergency"] = 1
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
                if self.pvt_motion.pvt_start:
                    return self.pvt_motion.get_event_status()
                else:
                    status = self.node.check_statusword()
                    if self.node.state == 'OPERATION ENABLED':
                        (mask, bits) = StateZeroErr.SW_MASK['MOTION COMPLETED']
                        return bool(status & mask == bits)
                    else:
                        return True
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
            if self.node.op_mode != 'PROFILED POSITION':
                # # Stop rpdo
                # self.node.rpdo[1].stop()
                # # Write PDO configuration from node
                # self.node.rpdo.read()
                # # Re-map RxPDO1
                # self.node.rpdo[1].clear()
                # self.node.rpdo[1].cob_id = 0x200 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                # self.node.rpdo[1].add_variable(index)
                # self.node.rpdo[1].trans_type = 0xFF
                # # self.node.rpdo[1].event_timer = 0
                # self.node.rpdo[1].enabled = True
                # # Re-map RxPDO2
                # self.node.rpdo[2].clear()
                # self.node.rpdo[2].cob_id = 0x300 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
                # self.node.rpdo[2].add_variable(index)
                # self.node.rpdo[2].trans_type = 0xFF
                # # self.node.rpdo[2].event_timer = 0
                # self.node.rpdo[2].enabled = True
                # # Save new Write PDO configuration to node
                # self.node.rpdo.save()
                # Before switching from another operation mode to position mode (PP, CSP)
                # Assign the actual position to the target position
                (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                actual_value = self.node.sdo[actual_index].raw
                self.node.sdo[target_index].raw = actual_value
                self.node.rpdo[1][target_index].raw = actual_value
                # Switch operation mode in the PROFILED POSITION mode
                while self.node.op_mode != 'PROFILED POSITION':
                    self.node.op_mode = 'PROFILED POSITION'
                    time.sleep(0.05)
            self.motion_mode = MOTION_PP
        if mode == MOTION_PV:
            if self.node.op_mode != 'PROFILED VELOCITY':
                # # Stop rpdo
                # self.node.rpdo[1].stop()
                # # Write PDO configuration from node
                # self.node.rpdo.read()
                # # Re-map RxPDO1
                # self.node.rpdo[1].clear()
                # self.node.rpdo[1].cob_id = 0x200 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                # self.node.rpdo[1].add_variable(index)
                # self.node.rpdo[1].trans_type = 0xFF
                # # self.node.rpdo[1].event_timer = 0
                # self.node.rpdo[1].enabled = True
                # # Re-map RxPDO2
                # self.node.rpdo[2].clear()
                # self.node.rpdo[2].cob_id = 0x300 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
                # self.node.rpdo[2].add_variable(index)
                # self.node.rpdo[2].trans_type = 0xFF
                # # self.node.rpdo[2].event_timer = 0
                # self.node.rpdo[2].enabled = True
                # # Save new Write PDO configuration to node
                # self.node.rpdo.save()
                # Before switching from another operation mode to PV mode
                # Assign the target velocity to 0 plus/s
                (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
                self.node.sdo[index].raw = 0
                # Switch operation mode in the PROFILED VELOCITY mode
                while self.node.op_mode != 'PROFILED VELOCITY':
                    self.node.op_mode = 'PROFILED VELOCITY'
                    time.sleep(0.05)
            self.motion_mode = MOTION_PV
        if mode == MOTION_PT:
            if self.node.op_mode != 'PROFILED TORQUE':
                # # Stop rpdo
                # self.node.rpdo[1].stop()
                # # Write PDO configuration from node
                # self.node.rpdo.read()
                # # Re-map RxPDO1
                # self.node.rpdo[1].clear()
                # self.node.rpdo[1].cob_id = 0x200 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                # self.node.rpdo[1].add_variable(index)
                # self.node.rpdo[1].trans_type = 0xFF
                # # self.node.rpdo[1].event_timer = 0
                # self.node.rpdo[1].enabled = True
                # # Re-map RxPDO2
                # self.node.rpdo[2].clear()
                # self.node.rpdo[2].cob_id = 0x300 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
                # self.node.rpdo[2].add_variable(index)
                # self.node.rpdo[2].trans_type = 0xFF
                # # self.node.rpdo[2].event_timer = 0
                # self.node.rpdo[2].enabled = True
                # # Save new Write PDO configuration to node
                # self.node.rpdo.save()
                # Before switching from another operation mode to PT mode
                # Assign the target torque to 0 plus/s
                (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                self.node.sdo[index].raw = 0
                # Switch operation mode in the PROFILED TORQUE mode
                while self.node.op_mode != 'PROFILED TORQUE':
                    self.node.op_mode = 'PROFILED TORQUE'
                    time.sleep(0.05)
            self.motion_mode = MOTION_PT
        if mode == MOTION_CSP:
            if self.node.op_mode != 'CYCLIC SYNCHRONOUS POSITION':
                # # # Make sure switching in the SWITCH ON DISABLED state
                # # self.node.state = 'SWITCHED ON'
                # # time.sleep(0.05)
                # self.node.rpdo.read()
                # # Re-map RxPDO1
                # self.node.rpdo[1].clear()
                # self.node.rpdo[1].cob_id = 0x200 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                # self.node.rpdo[1].add_variable(index)
                # (index, subindex) = ODZeroErr.OD_TARGET_POSITION
                # self.node.rpdo[1].add_variable(index)
                # self.node.rpdo[1].trans_type = 0xFF
                # # self.node.rpdo[1].event_timer = 0
                # self.node.rpdo[1].enabled = True
                # # Re-map RxPDO2
                # self.node.rpdo[2].clear()
                # self.node.rpdo[2].cob_id = 0x300 + self.axis_id
                # (index, subindex) = ODZeroErr.OD_MODES_OF_OPERATION
                # self.node.rpdo[2].add_variable(index)
                # self.node.rpdo[2].trans_type = 0xFF
                # # self.node.rpdo[2].event_timer = 0
                # self.node.rpdo[2].enabled = True
                # # Save new Write PDO configuration to node
                # self.node.rpdo.save()
                # Sync Control word state to rpdo
                # (index, subindex) = ODZeroErr.OD_CONTROL_WORD
                # self.node.rpdo[1][index].raw = StateZeroErr.CW_OPERATION_ENABLED
                # Before switching from another operation mode to position mode (PP, CSP)
                # Assign the actual position to the target position
                (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODZeroErr.OD_ACTUAL_POSITION_VALUE
                actual_value = self.node.sdo[actual_index].raw
                self.node.sdo[target_index].raw = actual_value
                self.node.rpdo[1][target_index].raw = actual_value
                # Clear target velocity
                (index, subindex) = ODZeroErr.OD_TARGET_VELOCITY
                self.node.sdo[index].raw = 0
                # Clear target torque
                (index, subindex) = ODZeroErr.OD_TARGET_TORQUE
                self.node.sdo[index].raw = 0
                (index, subindex) = ODZeroErr.OD_PROFILE_VELOCITY
                # self.node.sdo[index].raw = 262144
                self.node.sdo[index].raw = 262144
                (index, subindex) = ODZeroErr.OD_PROFILE_ACCELERATION
                # self.node.sdo[index].raw = 262144
                self.node.sdo[index].raw = 262144
                (index, subindex) = ODZeroErr.OD_PROFILE_DECELERATION
                # self.node.sdo[index].raw = 262144
                self.node.sdo[index].raw = 262144
                # Set Initial value to CSP rpdo
                self.node.rpdo[1][target_index].raw = actual_value
                # (velocity_index, velocity_subindex) = ODZeroErr.OD_VELOCITY_OFFSET
                # self.node.rpdo[2][velocity_index].raw = 0
                # Make sure to load SYNC data
                # self.node.tpdo[1].wait_for_reception()
                # Start rpdo
                # self.node.rpdo[1].start()
                # time.sleep(0.01)
                # Switch operation mode in the CYCLIC SYNCHRONOUS POSITION mode
                while self.node.op_mode != 'CYCLIC SYNCHRONOUS POSITION':
                    self.node.op_mode = 'CYCLIC SYNCHRONOUS POSITION'
                    time.sleep(0.05)
                # # Make sure switching in the OPERATION ENABLED state
                # self.node.state = 'OPERATION ENABLED'
            self.motion_mode = MOTION_CSP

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

    # Current/Torque unit conversion
    def tiu_to_tqe(self, value):
        """
            Convert torque unit from [Internal Unit] to [Nm].

            :param value: The value need to convert

            :return : The value after convert
        """
        value /= self.config.get('mounting_direction')
        return value

    def tqe_to_tiu(self, value):
        """
            Convert torque unit from [Nm] to [Internal Unit].

            :param value: The value need to convert

            :return : The value after convert
        """
        value *= self.config.get('mounting_direction')
        return int(value)

    # ///////////////////////////////////////////////////////////
    # Test function declarations
    # ///////////////////////////////////////////////////////////
    def move_robot_j(self, pvts):
        import datetime

        if self.mode == ONLINE:
            # Change Operation mode
            self.set_op_mode(MOTION_CSP)
            # Check Power State
            # if self.node.state != 'OPERATION ENABLED':
            self.power_on(set_mode=False)

        for point in pvts:
            position = point[0]
            velocity = point[1]
            duration = point[2]

            unit_position = int(round(self.deg_to_enc(position + self.config.get('mechanical_offset'))))
            unit_velocity = self.deg_to_enc(velocity)
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_duration = self.sec_to_tiu(duration)

            if self.mode == ONLINE:
                # Wait for sync
                self.canopen.sync.wait_for_reception()
                # Set value to CSP rpdo
                (target_index, target_subindex) = ODZeroErr.OD_TARGET_POSITION
                self.node.rpdo[1][target_index].raw = unit_position
                (cw_index, cw_subindex) = ODZeroErr.OD_CONTROL_WORD
                self.node.rpdo[1][cw_index].raw = StateZeroErr.CW_OPERATION_ENABLED | StateZeroErr.CW_PP_NEW_SET_POINT
                # self.node.controlword = StateZeroErr.CW_OPERATION_ENABLED | StateZeroErr.CW_PP_NEW_SET_POINT
                # if not self.node.rpdo[1].is_periodic:
                self.node.rpdo[1].transmit()
                # if self.node.state != "OPERATION ENABLED":
                #     print("节点状态错误：%s" % self.node.state)
                #     break
                print(self.message_filter(datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')))
