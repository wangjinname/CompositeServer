# -*- coding: utf-8 -*-
# Thirdparty
import os
import threading
import time

# Location
from OmniLibs.driver.EOAT.modules.SIGCAN.defines import *
from OmniLibs.driver.EOAT.modules.SIGCAN.profile_smodule import *

# Utils
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages import can
from SitePackages import canopen

from resources import HOME_PATH


# /********************************************************************************************************************/
# /*********************************************      Motor SModule      **********************************************/
# /********************************************************************************************************************/
class TorqueController(threading.Thread):
    # Filter Counts
    COUNTS = 10

    # Status
    STEADY = 0x00
    OPEN_PEAK = 0x01
    CLOSE_PEAK = 0x02
    FALLING_PEAK = 0x03

    def __init__(self, parent, current_limit, open_loss, open_threshold, close_loss, close_threshold):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Parent
        self.__parent = parent
        # Limit
        self.__current_limit = current_limit
        self.__open_loss = open_loss
        self.__open_threshold = open_threshold
        self.__close_loss = close_loss
        self.__close_threshold = close_threshold
        # Status
        self.__status = self.STEADY
        self.__target_torque = TORQUE_MAX / TORQUE_MAX
        # Average filter
        self.__filter = list()
        self.__avg = list()
        # Flag
        self.__detect = False
        self.__actived = False

        # self.txt_file = open(os.path.join(HOME_PATH, "SIGCAN.txt"), "w")

    def run(self) -> None:
        self.__actived = True
        timestamp = 0
        while self.__actived:
            (index, subindex) = ODSModule.OD_ERROR_CODE
            error_code = self.__parent.node.tpdo_value[index]
            if error_code == DeviceError.DE_READY_TO_SWITCH_ON:
                lower = self.__close_threshold \
                    - (self.__current_limit - abs(self.__close_threshold)) * self.__target_torque
                upper = self.__open_threshold \
                    + (self.__current_limit - abs(self.__open_threshold)) * self.__target_torque
                if self.__detect:
                    (mask, bits) = StateSModule.SW_MASK['MOTION COMPLETED']
                    motion_status = bool(self.__parent.node.statusword & mask == bits)
                    if not motion_status:
                        if self.__status == self.STEADY:
                            current = self.__parent.read_current()
                            self.__filter.append(current)
                            if len(self.__filter) > self.COUNTS:
                                self.__filter.pop(0)
                            average = sum(self.__filter) / len(self.__filter)
                            self.__avg.append(average)
                            cnt = len(self.__avg)
                            if cnt > self.COUNTS:
                                loss = self.__avg[-1] - self.__avg[-self.COUNTS]
                                if loss < self.__close_loss:
                                    print("Current: %s, %s, %s" % (self.CLOSE_PEAK, current, average))
                                    self.__status = self.CLOSE_PEAK
                                    self.__parent.stop()
                                    # self.__parent.power_on()
                                    self.__filter.clear()
                                    self.__avg.clear()
                                    continue
                                # if loss > self.__open_loss:
                                #     print("Current: %s, %s, %s" % (self.OPEN_PEAK, current, average))
                                #     self.__status = self.OPEN_PEAK
                                #     self.__parent.stop()
                                #     # self.__parent.power_on()
                                #     self.__filter.clear()
                                #     self.__avg.clear()
                                #     continue
                            timestamp += 1
                            # print("Current: %s, %s, %s" % (timestamp, current, average))
                            # self.txt_file.write("%s|%s|%s\n" % (timestamp, current, average))
                    else:
                        if self.__status == self.CLOSE_PEAK:
                            current = self.__parent.read_current()
                            self.__filter.append(current)
                            if len(self.__filter) > self.COUNTS:
                                self.__filter.pop(0)
                            average = sum(self.__filter) / len(self.__filter)
                            if average > lower * 0.4:
                                print("Current: %s, %s, %s" % (self.FALLING_PEAK, current, average))
                                self.__status = self.FALLING_PEAK
                                self.__detect = False
                            timestamp += 1
                            # print("Current: %s, %s, %s" % (timestamp, current, average))
                            # self.txt_file.write("%s|%s|%s\n" % (timestamp, current, average))
                        elif self.__status == self.OPEN_PEAK:
                            current = self.__parent.read_current()
                            self.__filter.append(current)
                            if len(self.__filter) > self.COUNTS:
                                self.__filter.pop(0)
                            average = sum(self.__filter) / len(self.__filter)
                            if average < upper * 0.4:
                                print("Current: %s, %s, %s" % (self.FALLING_PEAK, current, average))
                                self.__status = self.FALLING_PEAK
                                self.__detect = False
                            timestamp += 1
                            # print("Current: %s, %s, %s" % (timestamp, current, average))
                            # self.txt_file.write("%s|%s|%s\n" % (timestamp, current, average))
                        else:
                            self.__filter.clear()
                            self.__avg.clear()
                            self.__detect = False
                time.sleep(0.01)
            else:
                time.sleep(0.5)

    def clear(self):
        self.__filter.clear()
        self.__avg.clear()

    def start_detect(self, torque):
        """
            Start Torque Controller detection.

            :return:
        """
        self.__target_torque = torque
        self.__status = self.STEADY
        self.__detect = True
        self.clear()

    def stop_detect(self):
        """
            Stop Torque Controller detection.

            :return:
        """
        self.__status = self.STEADY
        self.__detect = False

    def get_status(self):
        """
            Get Torque Controller status.

            :return:
        """
        return self.__status

    def shutdown(self):
        """
            Finalize Torque Controller.

            :return:
        """
        # Set Flag
        self.__actived = False
        # Wait for thread stop
        self.join()


# /********************************************************************************************************************/
# /*********************************************      Motor SModule      **********************************************/
# /********************************************************************************************************************/
class SIGCAN(object):
    SYNC_DUTATION = 0.05

    def __init__(self, bus, config, connections, parameters):
        self.__bus = bus
        self.__config = config
        self.__parameters = parameters
        if connections is not None:
            self.__connection = connections[bus]['bus']
            self.__notifier = connections[bus]['notifier']
            self.__canopen = connections[bus]['canopen']
        else:
            channel = config['channel_name']
            interface = config['interface']
            bitrate = config['baud_rate']
            # Create CAN client
            self.__connection = can.interface.Bus(channel=channel, interface=interface, bitrate=bitrate)
            self.__notifier = can.Notifier(self.__connection, [])
            time.sleep(0.5)
            # Initialize CANOpen
            self.__canopen = canopen.Network(self.__connection, self.__notifier)
            self.__canopen.connect()
            self.__canopen.check()
            # Transmit SYNC every 50 ms
            self.__canopen.sync.start(self.SYNC_DUTATION)
        self.__can_id = config['can_id']
        # 获取配置
        self.velocity_limit = float(self.__parameters['velocity_limit'])
        self.current_limit = float(self.__parameters['current_limit'])
        self.close_loss = float(self.__parameters['close_loss'])
        self.close_threshold = float(self.__parameters['close_threshold'])
        self.open_loss = float(self.__parameters['open_loss'])
        self.open_threshold = float(self.__parameters['open_threshold'])
        self.zero_offset = float(self.__parameters['zero_offset'])
        self.trip = float(self.__parameters['trip'])
        self.transmission_ratio = float(self.__parameters['transmission_ratio'])
        self.resolution = float(self.__parameters['resolution'])
        self.i_max_ps = float(self.__parameters['i_max_ps'])
        self.ts_s = float(self.__parameters['ts_s'])
        # CAN网络节点句柄
        self.__eds_file = os.path.join(os.path.abspath(os.path.dirname(__file__)),
                                       "DBL_SModule_CANOPEN_%s.eds" % self.__parameters['version'])
        self.node = BaseNodeSModule(self.__can_id, self.__eds_file)
        # Variable
        self.__velocity = self.velocity_limit * VELOCITY_MAX / 100
        self.__torque = VELOCITY_MAX / 100
        # Torque controller
        self.__torque_controller = None
        # Flag
        self.__initialized = False

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def initialize(self, mode=ALL_INITIALIZE):
        """
            Initialize SIGCAN gripper.

            :return:
        """
        try:
            if not self.__initialized:
                # region Initialize CAN-Open node
                self.__canopen.add_node(self.node)

                # Reset NMT communication node
                self.node.nmt.state = 'RESET COMMUNICATION'
                # Wait for MNT bootup, NMT Heartbeat actived.
                try:
                    self.node.nmt.wait_for_bootup(15)
                except Exception as err:
                    logger.warning(str(err))
                # Set NMT to operational, All data exchanges including SDOs and PDOs are allowed
                self.node.nmt.state = 'OPERATIONAL'
                logger.debug("Set Motor %s NMT to operational, Current NMT state: %s, "
                             "All data exchanges including SDOs and PDOs are allowed."
                             % (self.__can_id, self.node.nmt.state))
                time.sleep(1)

                # Check Error Code
                (index, subindex) = ODSModule.OD_ERROR_CODE
                error_code = self.node.sdo[index].raw
                if error_code != DeviceError.DE_READY_TO_SWITCH_ON:
                    logger.warning("Errorcode Register(0x603F) is %s" % error_code)
                    self.node.reset_from_fault()
                    logger.info("reset from fault state")

                # Load eds configuration
                self.node.load_configuration()

                # Read PDO configuration from node
                self.node.tpdo.read()
                # Re-map TxPDO1
                self.node.tpdo.clear()
                self.node.tpdo[1].cob_id = 0x180 + self.__can_id
                (index, subindex) = ODSModule.OD_STATUS_WORD
                self.node.tpdo[1].add_variable(index)
                (index, subindex) = ODSModule.OD_MODES_OF_OPERATION_DISPLAY
                self.node.tpdo[1].add_variable(index)
                (index, subindex) = ODSModule.OD_ERROR_CODE
                self.node.tpdo[1].add_variable(index)
                # self.node.tpdo[1].trans_type = 0
                # self.node.tpdo[1].event_timer = self.SYNC_DUTATION
                self.node.tpdo[1].enabled = True
                # Re-map TxPDO2
                self.node.tpdo[2].cob_id = 0x280 + self.__can_id
                (index, subindex) = ODSModule.OD_ACTUAL_POSITION_VALUE
                self.node.tpdo[2].add_variable(index)
                (index, subindex) = ODSModule.OD_MOTOR_ACTUAL_CUEENT
                self.node.tpdo[2].add_variable(index)
                # self.node.tpdo[2].trans_type = 0
                # self.node.tpdo[2].event_timer = self.SYNC_DUTATION
                self.node.tpdo[2].enabled = True
                # Re-map TxPDO3
                self.node.tpdo[3].enabled = False
                # Re-map TxPDO4
                self.node.tpdo[4].enabled = False
                # Save new Read PDO configuration to node
                self.node.tpdo.save()

                # Write PDO configuration from node
                self.node.rpdo.read()
                # Re-map RxPDO1
                self.node.rpdo.clear()
                self.node.rpdo[1].cob_id = 0x200 + self.__can_id
                (index, subindex) = ODSModule.OD_CONTROL_WORD
                self.node.rpdo[1].add_variable(index)
                (index, subindex) = ODSModule.OD_MODES_OF_OPERATION
                self.node.rpdo[1].add_variable(index)
                self.node.rpdo[1].trans_type = 0xFF
                # self.node.rpdo[1].event_timer = 0
                self.node.rpdo[1].enabled = True
                # Re-map RxPDO2
                self.node.rpdo[2].enabled = False
                # Re-map RxPDO3
                self.node.rpdo[3].enabled = False
                # Re-map RxPDO4
                self.node.rpdo[4].enabled = False
                # Save new Write PDO configuration to node
                self.node.rpdo.save()

                # Setup SModule Driver state machine
                self.node.setup_state_machine()
                # Make sure to load SYNC data
                self.node.tpdo[1].wait_for_reception()
                # Power on motor and Set motion to PP mode
                self.power_on()
                # Active torque controller
                if self.__torque_controller is None:
                    self.__torque_controller = TorqueController(self,
                                                                self.current_limit,
                                                                self.open_loss, self.open_threshold,
                                                                self.close_loss, self.close_threshold)
                    self.__torque_controller.start()
                # Initialize
                if mode == ALL_INITIALIZE:
                    self.calibrate()
                    self.set_gripper_position(block=True)
                elif mode == OPEN_INITIALIZE:
                    self.set_gripper_position(block=True)
                elif mode == CLOSE_INITIALIZE:
                    self.set_gripper_position(POSITION_MIN, block=True)
                else:
                    error_message = "Unsupported initialization mode"
                    raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)
                self.__initialized = True
            # endregion
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Initialized failed with error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def unload(self):
        """
            Finalize SIGCAN gripper, close communication connection.

            :return:
        """
        try:
            if self.__initialized:
                if self.__torque_controller is not None:
                    self.__torque_controller.shutdown()
                self.power_off()
                # Stop NMT communication node
                self.node.nmt.state = 'STOPPED'
                if self.__bus is None:
                    # Shutdown CAN bus
                    if self.__notifier is not None:
                        self.__notifier.stop()
                    if self.__connection is not None:
                        self.__connection.shutdown()
                self.__initialized = False
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Finalized failed with error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def calibrate(self):
        """
            Calibrate SIGCAN gripper.

            :return:
        """
        # Homing
        # 设置速度加速度
        unit_velocity = abs(self.deg_to_enc(self.velocity_limit / 2))
        unit_velocity = self.enc_to_viu(unit_velocity)
        unit_acceleration = abs(self.deg_to_enc(self.velocity_limit))
        unit_acceleration = self.enc_to_aiu(unit_acceleration)
        (index, subindex) = ODSModule.OD_HOMING_VELOCITY
        self.node.sdo[index].raw = unit_velocity
        (index, subindex) = ODSModule.OD_HOMING_ACCELERATION
        self.node.sdo[index].raw = unit_acceleration

        # 零点为负机械限位位置
        (index, subindex) = ODSModule.OD_HOMING_METHOD
        self.node.sdo[index].raw = HomingMethod.HomingMethod_36
        # Stop torque controller
        self.__torque_controller.stop_detect()
        # Start homing
        (index, subindex) = ODSModule.OD_RSTSTART
        self.node.sdo[index][subindex].raw = 1
        # Wait for HOME ATTAINED reset
        start = time.monotonic()
        while True:
            statusword = self.node.check_statusword()
            (mask, bits) = StateSModule.SW_MASK['HOME ATTAINED']
            if statusword & mask == 0x00:
                break
            if time.monotonic() - start > 0.1:
                break
            time.sleep(0.001)

        while True:
            (index, subindex) = ODSModule.OD_ERROR_CODE
            error_code = self.node.tpdo_value[index]
            if error_code != DeviceError.DE_READY_TO_SWITCH_ON:
                raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC,
                                   "Errorcode Register(0x603F) is %s" % error_code)
            (mask, bits) = StateSModule.SW_MASK['HOME ATTAINED']
            if bool(self.node.check_statusword() & mask == bits):
                break

    def set_gripper_force(self, force=TORQUE_MAX):
        """
            Set gripper force, gripper will stop until force match this value in motion.

            :param force: Force value (1-100%)

            :return:
        """
        if isinstance(force, float) or isinstance(force, str):
            force = int(force)

        if not isinstance(force, int):
            raise ParamError(XIMAGING_ERROR_SIGCAN_ILLPARAM, "'force' param must be type of integer")

        if force < TORQUE_MIN or force > TORQUE_MAX:
            raise ParamError(XIMAGING_ERROR_SIGCAN_ILLPARAM, "'force' param must be in range [%s: %s]"
                             % (TORQUE_MIN, TORQUE_MAX))

        self.__torque = force / 100

    def set_gripper_position(self, position=POSITION_MAX, block=False):
        """
            Set gripper position,
            transform to actual position base actual position range.

            :param position: Position value (0-100%)
            :param block: Wait for motion stop

            :return:
        """
        if isinstance(position, float) or isinstance(position, str):
            position = int(position)

        if not isinstance(position, int):
            raise ParamError(XIMAGING_ERROR_SIGCAN_ILLPARAM, "'position' param must be type of integer")

        if position < POSITION_MIN or position > POSITION_MAX:
            raise ParamError(XIMAGING_ERROR_SIGCAN_ILLPARAM, "'position' param must be in range [%s: %s]"
                             % (POSITION_MIN, POSITION_MAX))

        try:
            current_position = self.get_gripper_position()
            unit_position = int(round(self.deg_to_enc(self.zero_offset + position * self.trip / 100)))
            unit_velocity = abs(self.deg_to_enc(self.__velocity))
            unit_velocity = self.enc_to_viu(unit_velocity)
            unit_acceleration = abs(self.deg_to_enc(self.velocity_limit))
            unit_acceleration = self.enc_to_aiu(unit_acceleration)
            print(current_position, position, self.get_gripper_status())
            if self.get_gripper_status() == STATUS_CLOSE_CATCHED:
                if position < current_position:
                    return
            elif self.get_gripper_status() == STATUS_OPEN_CATCHED:
                if position > current_position:
                    return
            # Check Power State
            if self.node.state != 'OPERATION ENABLED':
                self.power_on(set_mode=False)
            # Clear Command Trigger
            self.node.controlword = StateSModule.CW_OPERATION_ENABLED
            # Set motion parameters
            (index, subindex) = ODSModule.OD_TARGET_POSITION
            self.node.sdo[index].raw = unit_position
            (index, subindex) = ODSModule.OD_PROFILE_VELOCITY
            self.node.sdo[index].raw = unit_velocity
            (index, subindex) = ODSModule.OD_PROFILE_ACCELERATION
            self.node.sdo[index].raw = unit_acceleration
            (index, subindex) = ODSModule.OD_PROFILE_DECELERATION
            self.node.sdo[index].raw = unit_acceleration
            # Motion start (Set new point and Immediate update)
            self.node.controlword = StateSModule.CW_OPERATION_ENABLED \
                | StateSModule.CW_PP_NEW_SET_POINT
            if abs(current_position - position) > 0.1:
                # Wait for MOTION COMPLETE reset
                start = time.monotonic()
                while True:
                    statusword = self.node.check_statusword()
                    (mask, bits) = StateSModule.SW_MASK['MOTION COMPLETED']
                    if statusword & mask == 0x00:
                        break
                    if time.monotonic() - start > 2.0:
                        break
                    time.sleep(0.01)
            # Start torque controller
            self.__torque_controller.start_detect(self.__torque)
            if block:
                while True:
                    if self.get_gripper_status() != STATUS_TARGETING:
                        break
                    time.sleep(0.05)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Failed to set gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def set_gripper_velocity(self, velocity=VELOCITY_MAX):
        """
            Set gripper velocity, gripper will move base this velocity.

            :param velocity: Velocity value (1-100%)

            :return:
        """
        if isinstance(velocity, float) or isinstance(velocity, str):
            velocity = int(velocity)

        if not isinstance(velocity, int):
            raise ParamError(XIMAGING_ERROR_SIGCAN_ILLPARAM, "'velocity' param must be type of integer")

        if velocity < VELOCITY_MIN or velocity > VELOCITY_MAX:
            raise ParamError(XIMAGING_ERROR_SIGCAN_ILLPARAM, "'velocity' param must be in range [%s: %s]"
                             % (VELOCITY_MIN, VELOCITY_MAX))

        ratio = 0.4
        self.__velocity = self.velocity_limit * (ratio + velocity * (1 - ratio) / 100)
        # self.__velocity = velocity * self.velocity_limit / 100

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def get_gripper_initialize_status(self):
        """
            Get gripper initialize status, check gripper is initialized or not.

            :return: Initialize status
        """
        try:
            return self.__initialized
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Failed to get gripper initialize status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def get_gripper_position(self):
        """
            Get gripper position.

            :return: Gripper position (0-255)
        """
        try:
            position = self.read_position()
            return (position - self.zero_offset) * 100 / self.trip
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Failed to get gripper position with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def get_gripper_status(self):
        """
            Get gripper status.
            This status could be used to check object is catched or not and falling.

            :return: Gripper status
        """
        try:
            (index, subindex) = ODSModule.OD_ERROR_CODE
            error_code = self.node.tpdo_value[index]
            if error_code != DeviceError.DE_READY_TO_SWITCH_ON:
                raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, "Errorcode Register(0x603F) is %s" % error_code)
            # Get Gripper status
            (mask, bits) = StateSModule.SW_MASK['MOTION COMPLETED']
            if bool(self.node.statusword & mask == bits):
                if self.__torque_controller.get_status() == TorqueController.OPEN_PEAK:
                    return STATUS_OPEN_CATCHED
                elif self.__torque_controller.get_status() == TorqueController.CLOSE_PEAK:
                    return STATUS_CLOSE_CATCHED
                elif self.__torque_controller.get_status() == TorqueController.FALLING_PEAK:
                    return STATUS_FALLING
                else:
                    return STATUS_UNCATCHED
            else:
                if self.__torque_controller.get_status() == TorqueController.OPEN_PEAK:
                    return STATUS_OPEN_CATCHED
                elif self.__torque_controller.get_status() == TorqueController.CLOSE_PEAK:
                    return STATUS_CLOSE_CATCHED
                elif self.__torque_controller.get_status() == TorqueController.FALLING_PEAK:
                    return STATUS_FALLING
                else:
                    return STATUS_TARGETING
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Failed to get gripper status with error: %s" % str(err)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def get_error_status(self):
        """
            Get error status. Get error code message from gripper.

            :return: Error status
        """
        return False

    # ///////////////////////////////////////////////////////////
    # Other function declarations
    # ///////////////////////////////////////////////////////////
    def power_on(self, set_mode=True):
        """
            Set motor power on, and set operation mode to Profile Position Mode
            As the same time, will reset driver fault status

            :param set_mode: Set operation mode to Profile Position Mode or not

            :return:
        """
        try:
            (index, subindex) = ODSModule.OD_ERROR_CODE
            error_code = self.node.sdo[index].raw
            if error_code != DeviceError.DE_READY_TO_SWITCH_ON:
                logger.warning("Errorcode Register(0x603F) is %s" % error_code)
                self.node.reset_from_fault()
                logger.info("Reset from fault state")

            if set_mode:
                # Make sure switching in the OPERATION ENABLED state
                # Before switching from another operation mode to position mode (PP, CSP)
                # Assign the actual position to the target position
                (target_index, target_subindex) = ODSModule.OD_TARGET_POSITION
                (actual_index, actual_subindex) = ODSModule.OD_ACTUAL_POSITION_VALUE
                self.node.sdo[target_index].raw = self.node.sdo[actual_index].raw
                # Switch operation mode in the PROFILED POSITION mode
                self.node.op_mode = 'PROFILED POSITION'
            # Avoid fake Operation Enable state
            time.sleep(0.05)
            self.node.check_statusword()
            # Power on
            self.node.state = 'OPERATION ENABLED'
            logger.info("Power on, current statusword: %s" % self.node.statusword)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Power on failed with error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def power_off(self):
        """
            Set motor power off

            :return:
        """
        try:
            # Power off
            self.node.state = 'SWITCH ON DISABLED'
            # Make sure switch to SWITCH ON DISABLED state
            # time.sleep(1)
            logger.info("Power off, current statusword: %s" % self.node.statusword)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Power off failed with error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def stop(self):
        """
            Stop the motion

            :return:
        """
        try:
            (mask, bits) = StateSModule.SW_MASK['MOTION COMPLETED']
            if not bool(self.node.check_statusword() & mask == bits) and self.node.state == 'OPERATION ENABLED':
                # Quick stop
                # (quick_stop_index, quick_stop_subindex) = ODSModule.OD_QUICK_STOP_OPTION_CODE
                # self.node.sdo[quick_stop_index].raw = OptionQuickStop.BRAKING_SLOW_AND_TURN_DISABLE
                try:
                    self.node.state = 'QUICK STOP ACTIVE'
                except Exception as err:
                    logger.warning(str(err))
                # Make sure quick stop is done
                time.sleep(0.1)
                self.node.state = 'OPERATION ENABLED'
                # Clear Command Trigger
                self.node.controlword = StateSModule.CW_OPERATION_ENABLED
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Stop failed with error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def reset_fault_status(self):
        """
            Reset fault status on controlboard.

            :return:
        """
        try:
            self.node.reset_from_fault()
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Reset fault status failed with error: %s" % repr(err)
            logger.error(error_message)
            raise ExecuteError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def read_position(self):
        """
            Get current load position measured in ENC.
            Note that load_position = motor_position / transmission_ratio,
            where transmission_ratio is calculated using parameters read from parameters.cfg.

            :return: Position
        """
        try:
            # (index, subindex) = ODSModule.OD_ACTUAL_POSITION_VALUE
            # position = self.node.sdo[index].raw
            (index, subindex) = ODSModule.OD_ACTUAL_POSITION_VALUE
            position = self.node.tpdo_value[index]
            position = self.enc_to_deg(position)
            return position
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Read Position failed with error: %s" % repr(err)
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def read_velocity(self):
        """
            Get current load speed measured in ENC.

            :return : Velocity
        """
        try:
            # (index, subindex) = ODSModule.OD_ACTUAL_VELOCITY
            # velocity = self.node.tpdo_value[index]
            (index, subindex) = ODSModule.OD_ACTUAL_VELOCITY
            velocity = self.node.sdo[index].raw
            velocity = self.viu_to_enc(velocity)
            velocity = self.enc_to_deg(velocity)
            return velocity
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Read velocity failed with error: %s" % repr(err)
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

    def read_current(self):
        """
            Get current.

            :return: Current
        """
        try:
            (index, subindex) = ODSModule.OD_MOTOR_ACTUAL_CUEENT
            current = self.node.tpdo_value[index]
            return self.ciu_to_amp(current)
        except OmniError as err:
            raise err
        except Exception as err:
            error_message = "Read current failed with error: %s" % repr(err)
            logger.error(error_message)
            raise CommError(XIMAGING_ERROR_SIGCAN_EXEC, error_message)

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
        value = self.deg_to_enc(value * 6 / 10 / self.transmission_ratio)  # 0.1 rpm to °/s
        return int(value)

    def enc_to_viu(self, value):
        """
            Convert speed unit from [enc/s] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        value = self.transmission_ratio * 10 * self.enc_to_deg(value) / 6      # °/s to 0.1 rpm
        ivalue = int(value)
        if abs(ivalue) < 1:
            ivalue = 1 * value / abs(value)
        return int(ivalue)

    # Acceleration/Deceleration unit conversion
    def enc_to_aiu(self, value):
        """
            Convert acceleration unit from [enc/s2] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        value = 1000 / (self.enc_to_deg(value) / 6)  # °/s2 to ms/1000rpm
        return int(value)

    # Current/Torque unit conversion
    def ciu_to_amp(self, value):
        """
            Convert current unit from [Internal Unit] to [A].

            :param value: The value need to convert

            :return : The value after convert
        """
        value /= 1 / self.i_max_ps
        return value

    def amp_to_ciu(self, value):
        """
            Convert current unit from [A] to [Internal Unit].

            :param value: The value need to convert

            :return : The value after convert
        """
        value *= 1 / self.i_max_ps
        return int(value)

    # Time unit conversion
    def sec_to_tiu(self, value):
        """
            Convert time from [s] to [Internal Unit].

            :param value: The value need to convert

            :return : The value after convert
        """
        return value / self.ts_s

    # Position unit conversion
    def deg_to_enc(self, value):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert

            :return : The value after convert
        """
        value *= self.transmission_ratio * self.resolution / 360.0
        return int(value)

    def enc_to_deg(self, value):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert

            :return : The value after convert
        """
        value = int(value)
        # 判断补码情况
        if value > 0 and value & 0x80000000 > 0:
            value -= 0xFFFFFFFF
        value /= self.transmission_ratio * self.resolution / 360.0
        return value
