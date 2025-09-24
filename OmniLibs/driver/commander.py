# -*- coding: utf-8 -*-
# Thirdparty
import copy
import os
import importlib
import threading
import time
import math
import datetime

from pymodbus.client.sync import ModbusSerialClient as ModbusClient
from queue import Queue
from threading import get_ident

# Location
from OmniLibs.driver.motors.motor import MotorConfig
from OmniLibs.driver.motors.defines import *

# Utils
from OmniLibs.driver.context import Context
from OmniLibs.driver.event import *
from OmniLibs.utils.error import *
from OmniLibs import logger

# Local Thirdparty
from SitePackages import can
from SitePackages import canopen


# /********************************************************************************************************************/
# /***********************************************      Commander      ************************************************/
# /********************************************************************************************************************/
DISCONNECT_TIME = 3


def check_context(func):
    """
        Prior decorator, checking context event.
    """
    def _wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], Commander):
            error_message = 'Functions that use the handle parameter wrapper need "self" as the first statement.'
            raise AssertError(XIMAGING_ERROR_ASSERT, error_message)

        _self = args[0]
        if _self.context.event is not None:
            raise AssertError(XIMAGING_ERROR_DRIVER_EXECUTE, _self.context.event.content)
        ans = func(*args, **kwargs)
        return ans
    return _wrapped_func


def format_parameters(func):
    """
         Prior decorator, convert joint_ids parameter into set
     """
    def convert_joint_ids_into_set(self, joint_ids):
        """
            Convert joint_ids parameter into set.
        """
        if isinstance(joint_ids, dict):
            error_message = "'joint_ids' can not be type of dict"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        # Check validily, contain at least one value and match valid joint ids
        if not isinstance(joint_ids, set):
            if not isinstance(joint_ids, list):
                joint_ids = [joint_ids]

            joint_ids_source = self.get_joint_ids()
            joint_ids_length = len(joint_ids)
            for i in range(joint_ids_length):
                if isinstance(joint_ids[i], int):
                    joint_ids[i] = str(joint_ids[i])
                if not isinstance(joint_ids[i], str):
                    error_message = "Each joint id must either be an integer or a string"
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
                if joint_ids[i] not in joint_ids_source:
                    error_message = "'%s' is not an existing joint id" % str(joint_ids[i])
                    raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

            joint_ids = set(joint_ids)
            if joint_ids_length != len(joint_ids):
                error_message = "Every joint id can only be used once in joint_ids"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        return joint_ids

    def wrapped_func(*args, **kwargs):
        if len(args) < 1 or not isinstance(args[0], Commander):
            assertion_message = "Functions that use the handle parameter wrapper need to be instancemethods " \
                                "and therefore need 'self' as the first statement"
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, assertion_message)

        _self = args[0]
        if len(args) < 2:
            _joint_ids = _self.get_joint_ids()
        else:
            _joint_ids = args[1]
        _joint_ids_set = convert_joint_ids_into_set(_self, _joint_ids)
        args = args[:1] + (_joint_ids_set,) + args[2:]
        ans = func(*args, **kwargs)
        return ans
    return wrapped_func


class PVTMotion(threading.Thread):
    def __init__(self, commander, joint_ids):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        # Command handle
        self.__commander = commander
        # PVT point cache
        self.__pvt_points = Queue()
        self.__pvt_cache = list()
        # Count
        # Current count
        self.__cindex = 0
        # Next count
        self.__ncount = 0
        # Error
        self.__err = None
        # Flag
        self.__running = False
        self.__actived = False
        # IDs
        if joint_ids is not None:
            self.__joint_ids = joint_ids
        else:
            self.__joint_ids = self.__commander.get_joint_ids()

    @property
    def actived(self):
        return self.__actived

    @property
    def running(self):
        return self.__running

    @property
    def err(self):
        return self.__err

    @staticmethod
    def check_buffer(joint_ids, buffer_status, state, flag):
        value = state
        for aid in joint_ids:
            status = buffer_status[aid]
            value &= status if flag else ~status
        return value > 0

    def run(self) -> None:
        # Set Flag
        self.__actived = True
        try:
            # Check commander
            if self.__commander is None:
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, "Invalid Commander")
            if not self.__commander.enabled:
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, "Commander is not enabled")
            # Set PVT Motion buffer size
            function_arguments = dict()
            for aid in self.__joint_ids:
                function_arguments[aid] = (PVT_BUFFER_SIZE_DEFAULT,)
            self.__commander.append_command(set(self.__joint_ids), 'set_buffer_status', function_arguments, sync=False)
            # Get initialized node
            points = self.__pvt_points.get()
            self.__pvt_cache.append(points)
            self.__ncount += 1
            # Send initialized node
            function_arguments = dict()
            for aid in self.__joint_ids:
                function_arguments[aid] = (0.0, points[0][aid], points[1][aid], points[2])
            self.__commander.append_command(set(self.__joint_ids), 'set_up_pvt_motion', function_arguments, sync=False)
            self.__cindex += 1
            # Add primary nodes, until queue is full
            # while self.__actived:
            #     # # Get buffer status directly
            #     # buffer_status = {}
            #     # for aid in set(self.__joint_ids):
            #     #     # self.__commander.joints[aid].check_unrequested_messages()
            #     #     buffer_status[aid] = self.__commander.joints[aid].read_buffer_status()
            #     # # Check buffer status, check queue is full or not
            #     # if not self.check_buffer(self.__joint_ids, buffer_status, PVT_BUFFER_FULL, 0):
            #     #     break
            #     # Update PVT point to motor
            #     if not self.update(self.__joint_ids):
            #         break
            #     time.sleep(0.001)
            for i in range(PVT_BUFFER_SIZE_DEFAULT):
                self.update(self.__joint_ids)
                time.sleep(0.001)
            # Update PVT Motion
            self.__commander.append_command(set(self.__joint_ids), 'update_motion', sync=False)
            logger.info("Update Motion")
            self.__running = True
            while self.__actived:
                # Wait for chance to update PVT point
                # Get buffer status directly
                buffer_status = {}
                for aid in set(self.__joint_ids):
                    self.__commander.joints[aid].check_unrequested_messages()
                    buffer_status[aid] = self.__commander.joints[aid].read_buffer_status()
                # All of buffer is full
                if self.check_buffer(self.__joint_ids, buffer_status, PVT_BUFFER_FULL, 1):
                    # # Synchronization
                    # index = list()
                    # for aid in self.__joint_ids:
                    #     index.append(buffer_status[aid] & MAX_PVT_COUNT)
                    # count = min(index)
                    # cur = self.__cindex % (MAX_PVT_COUNT + 1)
                    # offset = cur - count
                    # if offset < 0:
                    #     offset = offset + MAX_PVT_COUNT + 1
                    # self.__cindex -= offset
                    time.sleep(0.001)
                    continue
                # One of buffer is empty
                if not self.check_buffer(self.__joint_ids, buffer_status, PVT_BUFFER_EMPTY, 0):
                    if not self.__pvt_points.empty():
                        logger.warning("PVT motion ran out of points")
                        self.__err = AssertError(XIMAGING_ERROR_DRIVER_EXECUTE, "PVT motion ran out of points")
                        break
                    else:
                        logger.warning("PVT motion cache is empty")
                        # self.__err = AssertError(XIMAGING_ERROR_DRIVER_EXECUTE, "PVT motion cache is empty")
                        self.__actived = False
                        break
                # Check PVT Motion
                if not self.__actived or self.__err is not None:
                    break
                # Update PVT point to motor
                self.update(self.__joint_ids)
                time.sleep(0.001)
            self.__running = False
        except OmniError as err:
            self.__err = err
            logger.error(self.__err.message)
        except Exception as err:
            self.__err = ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, repr(err))
            logger.error(self.__err.message)
        finally:
            # PVT point cache
            self.__pvt_points = Queue()
            self.__pvt_cache = list()
            # Count
            self.__cindex = 0
            self.__ncount = 0
            # Flag
            self.__running = False
            self.__actived = False

    def update(self, joint_ids):
        """
            Update PVT point to motor
        """
        # Get PVT point from buffer
        if self.__cindex == self.__ncount:
            if not self.__pvt_points.empty():
                points = self.__pvt_points.get()
                self.__pvt_cache.append(points)
                self.__ncount += 1
            else:
                return False

        if self.__ncount >= self.__cindex + 1:
            # Get None, PVT Motion stop
            if self.__pvt_cache[self.__cindex] is None:
                # Get last PVT point
                last = self.__cindex - 1
                if last < 0:
                    last = 0
                last = self.__pvt_cache[last]
                # Send PVT point
                function_arguments = dict()
                for aid in joint_ids:
                    function_arguments[aid] = (last[0][aid], last[1][aid], last[2],
                                               self.__cindex % (MAX_PVT_COUNT + 1), True)
                self.__commander.append_command(set(joint_ids), 'send_pvt_point', function_arguments, sync=False)
                logger.info("Finishing PVT motion")
                self.__actived = False
                return True
            # Get next PVT point
            point = self.__pvt_cache[self.__cindex]
            is_last_point = point[3]
            # Send PVT point
            function_arguments = dict()
            for aid in joint_ids:
                function_arguments[aid] = (point[0][aid], point[1][aid], point[2],
                                           self.__cindex % (MAX_PVT_COUNT + 1), is_last_point)
            self.__commander.append_command(set(joint_ids), 'send_pvt_point', function_arguments, sync=False)
            self.__cindex += 1
            return True if not is_last_point else False

    def add(self, points):
        """
            Add PVT point into PVT Motion buffer
        """
        self.__pvt_points.put(points)

    def stop(self):
        """
            Stop PVT Motion

            :return:
        """
        self.__queue_clear(self.__pvt_points)
        self.__pvt_points.put(None)

    def __queue_clear(self, queue):
        while not queue.empty():
            data = queue.get()

    def wait_for_motion(self):
        """
            Wait for PVT Motion stopped

            :return:
        """
        while self.running:
            time.sleep(0.05)

    def get_buffer_status(self):
        """
            Get current PVT Motion buffer status, PVT Motion buffer queue is full or not.

            return: PVT Motion buffer status
        """
        return self.__pvt_points.qsize() >= PVT_BUFFER_SIZE_DEFAULT


class Commander:
    DEFAULT_PARAMETERS = {CANTECHNOSOFT: {'channel_name': '/dev/pcanusb32', 'channel_type': 'PEAK_SYS_PCAN_USB',
                                          'protocol': 'TMLCAN', 'host_id': 10, 'baud_rate': 500000},
                          MODBUS: {'port': '/dev/ttyLSBus', 'baudrate': 115200,
                                   'bytesize': 8, 'parity': 'N', 'stopbits': 1, 'timeout': 3},
                          CAN: {'channel_name': 'PCAN_USBBUS1', 'interface': 'pcan',
                                'baud_rate': 1000000, 'canopen': 1}}

    def __init__(self, mode=ONLINE,
                 parameters=None, resource=None,
                 motion_status=None, safety_io=None,
                 disconnect_time=DISCONNECT_TIME):
        # Load Parameters
        if parameters is None:
            self.__parameters = self.DEFAULT_PARAMETERS
        else:
            self.__parameters = parameters
        # Load setup parameters
        self.__mode = mode
        self.__resource = resource
        # Motion Status handle
        self.__motion_status = motion_status
        # Safety IO handle
        self.__safety_io = safety_io
        # Disconnect time
        self.__disconnect_time = disconnect_time if disconnect_time is not None else DISCONNECT_TIME
        # Joint variable
        self.__joints = {}
        self.__joint_ids = []
        self.__error_list = []
        # Communication bus
        self.__connections = {}
        # Base context (Joint state monitor)
        self.__context = Context(self)
        # PVT Motion handle
        self.__pvt_motion = None
        # Flag
        self.__enabled = False
        logger.info("Loading in mode %s with parameters: %s"
                    % ('ONLINE' if self.__mode == ONLINE else 'OFFLINE', str(self.__parameters)))

    @property
    def enabled(self):
        """
            Commander enabled state
        """
        return self.__enabled

    @property
    def joints(self):
        """
            Motor instances
        """
        return self.__joints

    @property
    def context(self):
        """
            Context handle
        """
        return self.__context

    @property
    def connections(self):
        """
            Communication bus or parameters
        """
        return self.__connections

    @property
    def motion_status(self):
        """
            Motion Status
        """
        return self.__motion_status

    @property
    def safety_io(self):
        """
            Safety IO
        """
        return self.__safety_io

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def get_joint_ids(self):
        """
            Get current joint ids

            :return Joint ids
        """
        return copy.deepcopy(self.__joint_ids)

    def add_joints(self, name):
        """
            Add joints in to Commander

            :param name: Joint names

            :return
        """
        # Convert to list
        if isinstance(name, str):
            name = [name]
        new_ids = []
        aid = len(self.__joint_ids)
        # Adding joint by different motor version, create different communication connection
        for joint in name:
            aid += 1
            try:
                # Load joint config
                config = MotorConfig(joint, self.__resource).load()
                # Get joint version
                version = config.get('version')
                # Check joint version, create communication connection
                # Technosoft
                if COMMUNICATION_MAPS[version] == CANTECHNOSOFT:
                    self.__connections[CANTECHNOSOFT] = self.__parameters[CANTECHNOSOFT]
                # LeadShine CL2C 485 or LeadShine L6P 485
                elif COMMUNICATION_MAPS[version] == MODBUS:
                    if self.__mode == ONLINE:
                        if MODBUS not in self.__connections.keys():
                            port = self.__parameters[MODBUS]['port']
                            baudrate = self.__parameters[MODBUS]['baudrate']
                            bytesize = self.__parameters[MODBUS]['bytesize']
                            parity = self.__parameters[MODBUS]['parity']
                            stopbits = self.__parameters[MODBUS]['stopbits']
                            timeout = self.__parameters[MODBUS]['timeout']
                            # Create modbus client
                            connection = ModbusClient(port=port, baudrate=baudrate,
                                                      databits=bytesize, parity=parity, stopbits=stopbits,
                                                      errorcheck="crc", method="RTU", timeout=timeout)
                            connected = connection.connect()
                            if not connected:
                                error_message = "Open channel failed with %s" % self.__parameters[MODBUS]
                                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
                            time.sleep(0.5)
                            self.__connections[MODBUS] = connection
                    else:
                        self.__connections[MODBUS] = None
                # ZeroErr CANOpen or ZeroErr Custom or LeadShine LD2-CAN 7010
                elif COMMUNICATION_MAPS[version] == CAN:
                    if self.__mode == ONLINE:
                        if CAN not in self.__connections.keys():
                            interface = self.__parameters[CAN]['interface']
                            channel = self.__parameters[CAN]['channel_name']
                            bitrate = self.__parameters[CAN]['baud_rate']
                            # Initialize CAN bus
                            bus = can.interface.Bus(channel=channel, interface=interface, bitrate=bitrate)
                            notifier = can.Notifier(bus, [])
                            time.sleep(0.5)
                            canopen_profile = None
                            if 'canopen' in self.__parameters[CAN]:
                                if self.__parameters[CAN]['canopen']:
                                    # Initialize CANOpen
                                    canopen_profile = canopen.Network(bus, notifier)
                                    canopen_profile.connect()
                                    canopen_profile.check()
                                    # Transmit SYNC every 10 ms
                                    print("Transmit SYNC every 10 ms")
                                    canopen_profile.sync.start(PVT_DURATION)
                                    print("SYNC start")
                            self.__connections[CAN] = {'bus': bus, "notifier": notifier, "canopen": canopen_profile}
                    else:
                        self.__connections[CAN] = {'bus': None, "notifier": None, "canopen": None}
                else:
                    raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT,
                                      "Failed in creating Joint[%s] communication connection with unknown version %s"
                                      % (str(aid), repr(version)))
                # Load Joint
                # Add packages path into system path
                try:
                    # Dynamic import
                    module = importlib.import_module(".motor",
                                                     package="OmniLibs.driver.motors.%s" % str(version).lower())
                    self.__joints[str(aid)] = module.Motor(aid, joint, self.__connections[COMMUNICATION_MAPS[version]],
                                                           self.__mode, self.__resource)
                except ModuleNotFoundError as err:
                    raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT,
                                      "Failed in loading Joint[%s] with unknown version %s: %s"
                                      % (str(aid), repr(version), repr(err)))
                new_ids.append(str(aid))
                logger.info('Joint %d(%s) is ready' % (aid, joint))
            except ConfigError as err:
                logger.error("A failure occurred loading Joint[%s] configuration file: %s" % (str(aid), repr(err)))
                raise err
            except OmniError as err:
                logger.error("A failure occurred loading Joint[%s]: %s" % (str(aid), repr(err)))
                raise err
            except Exception as err:
                error_message = "Failed in creating Joint[%s] with unknown error: %s" % (str(aid), repr(err))
                logger.error(error_message)
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        # Extend new joint ids
        self.__joint_ids.extend(new_ids)
        # Check initialization error
        raised_error = None
        for aid in new_ids:
            self.__joints[aid].response['initialize'] = Queue()
            self.__joints[aid].start()
            answer, error = self.__joints[aid].response['initialize'].get()
            if error is not None:
                raised_error = error
                logger.error("A failure occurred initializing Joint %s with error: %s"
                             % (str(aid), repr(raised_error)))
                del self.__joints[aid].response['initialize']
                break
            del self.__joints[aid].response['initialize']
        # If initialization failed, finalized all and raise exception
        if raised_error is not None:
            self.finalize()
            raise raised_error
        # Add new ids in Context
        if new_ids:
            self.__context.add_ids(new_ids)
        # Make sure realtime data load into Context
        self.__enabled = True

    def shutdown(self):
        """
            Shutdown Commander

            :return
        """
        logger.info("Start to finalize")
        joint_ids = set(self.get_joint_ids())
        # Finalize all joints
        for aid in joint_ids:
            if self.__joints[aid].enabled:
                try:
                    self.__joints[aid].finalize()
                except OmniError as err:
                    logger.warning("Finalize Joint[%s] with error: %s" % (aid, err.message))
                self.__joints.pop(aid)
                self.__joint_ids.remove(aid)
        logger.info("Finalized")
        self.__enabled = False

    def finalize(self):
        """
            Finalized Commander

            :return
        """
        # Finalized Context
        if self.__context.active:
            self.__context.finalize()
        # Shutdown
        self.shutdown()
        # Clear Communication Connection
        if self.__mode == ONLINE:
            for key in self.__connections.keys():
                if key == MODBUS:
                    self.__connections[key].close()
                elif key == CAN:
                    # Stop notifier
                    if self.__connections[key]["notifier"] is not None:
                        self.__connections[key]["notifier"].stop()
                    # Shutdown CAN bus
                    if self.__connections[key]["bus"] is not None:
                        self.__connections[key]["bus"].shutdown()

    @format_parameters
    def power_off(self, joint_ids):
        """
            Set joint power on

            :param joint_ids: Joint ids

            :return:
        """
        # Check motion status
        if not self.__motion_status.isReady():
            self.hold(joint_ids)
        if not self.__motion_status.value & ST_BIT8:
            self.stop(joint_ids)

        self.append_command(joint_ids, 'power_off', sync=False)

    @format_parameters
    def power_on(self, joint_ids):
        """
            Set joint power off

            :param joint_ids: Joint ids

            :return:
        """
        self.append_command(joint_ids, 'power_on', sync=False)

    # ///////////////////////////////////////////////////////////
    # Torque control function declarations
    # ///////////////////////////////////////////////////////////
    @check_context
    @format_parameters
    def release(self, joint_ids):
        """
            Setup torque motion.
            Joint will turn into release status

            :param joint_ids: Joint ids

            :return:
        """
        if not self.__motion_status.value & ST_BIT8:
            error_message = "It can't release robot when it's moving"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if self.__motion_status.value & ST_BIT4:
            error_message = "It can't release robot when it's pause"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        self.append_command(joint_ids, 'release', sync=False)

    @check_context
    @format_parameters
    def hold(self, joint_ids):
        """
            Stop the motion.
            Joint will turn into hold status

            :param joint_ids: Joint ids

            :return:
        """
        if self.__motion_status.isReady():
            error_message = "It can't hold robot when it's ready"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        self.append_command(joint_ids, 'hold', sync=False)

    @format_parameters
    def check_released(self, joint_ids):
        """
            Check joint release status

            :param joint_ids: Joint ids

            :return: release status
        """
        status = dict()
        for aid in joint_ids:
            if self.__joints[aid].is_released:
                status[aid] = True
            else:
                status[aid] = False
        return status

    # ///////////////////////////////////////////////////////////
    # Motion control function declarations
    # ///////////////////////////////////////////////////////////
    @format_parameters
    def stop(self, joint_ids=None):
        """
            Stop the motion

            :param joint_ids: Joint ids

            :return:
        """
        if not self.__motion_status.isReady():
            error_message = "It can't stop robot when it's released"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if not self.__motion_status.Stop():
            error_message = "It can't stop when it's halt"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if self.__pvt_motion is not None:
            if self.__pvt_motion.actived:
                self.__pvt_motion.stop()
        if joint_ids is None:
            joint_ids = set(self.__joint_ids)
        self.append_command(joint_ids, 'stop', sync=False)
        if self.__pvt_motion is not None:
            self.__pvt_motion.wait_for_motion()

    @format_parameters
    def collision(self, joint_ids=None):
        """
            Stop the motion by collision mode

            :param joint_ids: Joint ids

            :return:
        """
        try:
            if joint_ids is None:
                joint_ids = set(self.__joint_ids)
            self.__motion_status.Error(XIMAGING_ERROR_DRIVER_COLLISION)
            self.append_command(joint_ids, 'collision', sync=False)
        except OmniError as err:
            error_message = "Set to collosion state with error: %s" % repr(err)
            logger.warning(error_message)

    def halt(self):
        """
            Stop the motion

            :return:
        """
        if not self.__motion_status.isReady():
            error_message = "It can't halt robot when it's released"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        try:
            self.append_command(set(self.__joint_ids), 'stop', sync=False)
        except OmniError as err:
            error_message = "Set to halt state with error: %s" % repr(err)
            logger.warning(error_message)
        finally:
            self.__motion_status.Halt()

    def recover(self):
        """
            Recover from error state

            :return:
        """
        if not self.__motion_status.isReady():
            error_message = "It can't recover robot when it's released"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if not self.__motion_status.Recover():
            error_message = "Recover when it's not in halt"
            logger.warning(error_message)

        try:
            self.append_command(set(self.__joint_ids), 'recover', sync=False)
        except OmniError as err:
            error_message = "Recover with error: %s" % repr(err)
            logger.warning(error_message)
        finally:
            self.context.event = None

    @check_context
    @format_parameters
    def calibrate(self, joint_ids):
        """
            Joint Homing

            :return:
        """
        if (not self.__motion_status.isReady()) \
                or self.__motion_status.value & ST_BIT1 \
                or self.__motion_status.value & ST_BIT4 \
                or (not self.__motion_status.value & ST_BIT8):
            error_message = "It can't calibrate robot when it's not ready"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if not self.__motion_status.Move_Joint():
            error_message = "It can't calibrate in this state"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        for aid in joint_ids:
            version = self.__joints[str(aid)].config.get('version')
            if version == TECHNOSOFT:
                lower_angle_limit = self.__joints[str(aid)].config.get('lower_angle_limit')
                upper_angle_limit = self.__joints[str(aid)].config.get('upper_angle_limit')
                # calibration_mode = self.__joints[str(aid)].config.get('calibration_mode')
                calibration_direction = self.__joints[str(aid)].config.get('calibration_direction')
                calibration_bit = self.__joints[str(aid)].config.get('calibration_bit')
                calibration_factor = self.__joints[str(aid)].config.get('calibration_factor')
                calibration_isrest = self.__joints[str(aid)].config.get('calibration_isrest')
                calibration_rest = self.__joints[str(aid)].config.get('calibration_rest')
                calibration_vel1 = self.__joints[str(aid)].config.get('calibration_vel1')
                calibration_acc1 = self.__joints[str(aid)].config.get('calibration_acc1')
                calibration_vel2 = self.__joints[str(aid)].config.get('calibration_vel2')
                calibration_acc2 = self.__joints[str(aid)].config.get('calibration_acc2')
                calibration_vel_rest = self.__joints[str(aid)].config.get('calibration_vel_rest')
                calibration_acc_rest = self.__joints[str(aid)].config.get('calibration_acc_rest')

                logger.info("Start to calibrate Joint %s" % aid)
                if self.__mode != OFFLINE:
                    # Calc max motion range
                    prange = math.fabs(upper_angle_limit - lower_angle_limit)
                    # Move toward sensor
                    result = self.get_input([str(aid)])
                    if (result[str(aid)] & (1 << int(calibration_bit))) >> int(calibration_bit) == 0:
                        logger.info("Joint %s is moving to the zero position sensor" % aid)
                        self.run_position([str(aid)],
                                          {str(aid): prange * calibration_direction},
                                          {str(aid): calibration_vel1},
                                          {str(aid): calibration_acc1})
                        self.wait_for_motors([str(aid)], {str(aid): calibration_bit}, {str(aid): 1})
                    time.sleep(0.2)
                    # Leave sensor
                    result = self.get_input([aid])
                    if (result[str(aid)] & (1 << int(calibration_bit))) >> int(calibration_bit) == 1:
                        logger.info("Joint %s is leaving the zero position sensor" % aid)
                        self.run_position([str(aid)],
                                          {str(aid): -prange * calibration_direction},
                                          {str(aid): calibration_vel2},
                                          {str(aid): calibration_acc2})
                        self.wait_for_motors([str(aid)], {str(aid): calibration_bit}, {str(aid): 0})
                    time.sleep(0.2)
                    joints = self.get_joints(str(aid))
                    logger.info("Stop calibrating Joint %s in position: %s" % (aid, joints[str(aid)]))
                # Set target calibration position
                self.set_position([str(aid)], {str(aid): calibration_factor})
                logger.info("Set Joint %s position: %s" % (aid, calibration_factor))
                time.sleep(0.2)
                # Is go to rest position or not
                if calibration_isrest:
                    logger.info("Joint %s is moving to the rest position" % aid)
                    self.run_position([str(aid)],
                                      {str(aid): calibration_rest},
                                      {str(aid): calibration_vel_rest},
                                      {str(aid): calibration_acc_rest})
                    self.wait_for_motors([str(aid)])
                logger.info("Joint %s calibration completed" % aid)
            elif version == LEADSHINECL2C485 or version == LEADSHINECL2J485 \
                    or version == LEADSHINEL6P485 or version == LEADSHINELD2RS485 \
                    or version == LEADSHINELD2CAN7010 \
                    or version == JMCIESS or version == JMCIHSS57 \
                    or version == NIMOTIONPMMCAN or version == NIMOTIONSTMCAN or version == NIMOTIONPSMCAN:
                calibration_isrest = self.__joints[str(aid)].config.get('calibration_isrest')
                calibration_rest = self.__joints[str(aid)].config.get('calibration_rest')
                calibration_vel_rest = self.__joints[str(aid)].config.get('calibration_vel_rest')
                calibration_acc_rest = self.__joints[str(aid)].config.get('calibration_acc_rest')
                self.append_command({aid}, 'calibrate')
                time.sleep(0.2)
                # Is go to rest position or not
                if calibration_isrest:
                    logger.info("Joint %s is moving to the rest position" % aid)
                    self.run_position([str(aid)],
                                      {str(aid): calibration_rest},
                                      {str(aid): calibration_vel_rest},
                                      {str(aid): calibration_acc_rest})
                    self.wait_for_motors([str(aid)])
                logger.info("Joint %s calibration completed" % aid)
            else:
                error_message = "Calibrate is not supported in %s" % version
                raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

    @check_context
    @format_parameters
    def run_position(self, joint_ids, position, velocity, acceleration):
        """
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param joint_ids: Joint ids dictonary.
            :param position: Final position of joint in degrees, match joint ids dictonary.
            :param velocity: Final velocity at final position in degrees per second, match joint ids dictonary.
            :param acceleration: Time the motor takes to get to the final position in seconds,
                                 match joint ids dictonary.

            :return:
        """
        # Check motion status
        if not self.__motion_status.isReady():
            error_message = "It can't move joints when it's released"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if not self.__motion_status.Move_Joint():
            error_message = "It can't move joints in this state"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        logger.info("Move Joint %s to Position %s with velocity: %s and acceleration: %s"
                    % (joint_ids, position, velocity, acceleration))

        if self.__pvt_motion is not None:
            self.__pvt_motion = None

        # Set motion value
        function_arguments = dict()
        for aid in joint_ids:
            function_arguments[aid] = (position[aid], velocity[aid], acceleration[aid])
        self.append_command(joint_ids, 'run_position_trapezoidal', function_arguments, sync=False)
        # Motion trigger
        self.__motion_status.Start_Move_Joint()
        self.append_command(joint_ids, 'run_position_trigger', sync=False)
        self.__context.add_parameters_to_discover("event_status")

    @check_context
    @format_parameters
    def run_velocity(self, joint_ids, velocity, acceleration):
        """
            Move with trapezoidal acceleration profile.
            This function allows you to program a velocity profile with a trapezoidal shape of the acceleration.

            :param joint_ids: joint ids dictonary.
            :param velocity: final velocity at final position in degrees per second, match joint ids dictonary.
            :param acceleration: time the motor takes to get to the final position in seconds,
                                 match joint ids dictonary.

            :return:
        """
        # Check validity
        if not isinstance(velocity, dict):
            error_message = "'velocity' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        velocity = velocity.copy()
        if not isinstance(acceleration, dict):
            error_message = "'acceleration' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        acceleration = acceleration.copy()
        # check if no joint is released (this is a safety)
        if self.check_released() is True:
            error_message = "Robots can not move when any joint is released"
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
        for aid in joint_ids:
            if abs(velocity[aid]) > self.__joints[str(aid)].config.get('velocity_limit'):
                error_message = "The planned motion would exceed the velocity limit of motor %s" % aid
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            if abs(acceleration[aid]) > self.__joints[str(aid)].config.get('acceleration_limit'):
                error_message = "The planned motion would exceed the acceleration limit of motor %s" % aid
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

        # Check motion status
        if not self.__motion_status.isReady():
            error_message = "It can't move joints when it's released"
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        # if not self.__motion_status.Move_Joint():
        #     error_message = "It can't move joints in this state"
        #     raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if self.__pvt_motion is not None:
            self.__pvt_motion = None

        # Motion start
        function_arguments = dict()
        for aid in joint_ids:
            function_arguments[aid] = (velocity[aid], acceleration[aid])
        self.append_command(joint_ids, 'run_velocity_trapezoidal', function_arguments, sync=False)
        time.sleep(0.1)

    @check_context
    @format_parameters
    def wait_for_motors(self, joint_ids, io_bit=None, io_status=None, advance=False):
        """
            This function allows for a script to wait until a joint motion is finished.
            This is a blocking function.

            :param joint_ids: List of motor ids that are to be waited for.
            :param io_bit: List or integer of input bit that are to be waited for.
            :param io_status: List or integer of input bit that are to be matching.
            :param advance: Completed motion in advance.

            :return:
        """
        # Check validity and format
        if io_bit is not None and io_status is not None:
            if isinstance(io_bit, int):
                io_bit = {str(aid): io_bit for aid in joint_ids}
            if isinstance(io_status, int):
                io_status = {str(aid): io_status for aid in joint_ids}
            if not isinstance(io_bit, dict):
                error_message = "'io_bit' needs to be of type dictionary"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
            if not isinstance(io_status, dict):
                error_message = "'io_status' needs to be of type dictionary"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        else:
            io_bit = {str(aid): None for aid in joint_ids}
            io_status = {str(aid): None for aid in joint_ids}

        logger.info("Wait for Joint %s with advance: %s" % (joint_ids, advance))

        # Wait for motor stopping
        wait_for_joint_ids = copy.deepcopy(joint_ids)
        while True:
            if self.context.event is not None:
                raise AssertError(XIMAGING_ERROR_DRIVER_EXECUTE, self.context.event.content)

            function_arguments = dict()
            for aid in wait_for_joint_ids:
                function_arguments[aid] = (io_bit[aid], io_status[aid], advance)
            status = self.append_command(wait_for_joint_ids, 'wait_for_motor', function_arguments, sync=False)
            if None in status.values():
                raise AssertError(XIMAGING_ERROR_ASSERT, "Something wrong in wait_for_motor, Get None status")
            if False not in status.values():
                break
            for aid in status.keys():
                if status[aid]:
                    wait_for_joint_ids.discard(aid)

            if self.__pvt_motion is not None:
                if not self.__pvt_motion.running:
                    break
            time.sleep(0.01)

        if self.__pvt_motion is not None:
            self.__pvt_motion.wait_for_motion()
            if self.__pvt_motion.err is not None:
                raise self.__pvt_motion.err

        if not self.__motion_status.value & ST_BIT8:
            self.__context.remove_parameters_to_discover("event_status")
            self.__motion_status.Cease()

    @format_parameters
    def reset_fault_status(self, joint_ids):
        """
            Reset fault status.

            :return:
        """
        self.append_command(joint_ids, 'reset_fault_status', sync=False)

    # region Disable PVT API
    # @check_context
    # @format_parameters
    # def update_motion(self, joint_ids):
    #     """
    #         Execute the PVT motion stored in path point buffer.
    #         After execution, PVT points may still be added to the motor buffer.
    #
    #         :param joint_ids: Execute for the following joint ids.
    #
    #         :return:
    #     """
    #     # check if no joint is released (this is a safety)
    #     if self.check_released() is True:
    #         error_message = "Robots can not move when any joint is released"
    #         raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
    #
    #     if not self.__motion_status.Move_PVT():
    #         error_message = "It can't move joints in this state"
    #         raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)
    #
    #     self.append_command(joint_ids, 'update_motion', sync=False)
    #     self.__context.add_parameters_to_discover("event_status")
    #
    # @check_context
    # @format_parameters
    # def set_up_pvt_motion(self, joint_ids, initial_position, position, velocity, duration):
    #     """
    #         Setup PVT motion and add a first PVT point to the motor buffer.
    #
    #         :param joint_ids: List of motor ids that are to be used for the movement.
    #         :param initial_position: Initial position of the PVT motion [degree].
    #         :param position: Final position of motor in degrees [degree].
    #         :param velocity: Final velocity at final position in degrees per second [degree/s].
    #         :param duration: Time the motor takes to get to the final position in seconds [s].
    #
    #         :return:
    #     """
    #     # check if no joint is released (this is a safety)
    #     if self.check_released() is True:
    #         error_message = "Robots can not move when any joint is released"
    #         raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
    #
    #     # Check validity
    #     if initial_position is None:
    #         initial_position = self.get_joints(joint_ids)
    #     else:
    #         if not isinstance(initial_position, dict):
    #             error_message = "'initial_position' needs to be of type dictionary"
    #             raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #         initial_position = initial_position.copy()
    #     if not isinstance(position, dict):
    #         error_message = "'position' needs to be of type dictionary"
    #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     position = position.copy()
    #     if not isinstance(velocity, dict):
    #         error_message = "'velocity' needs to be of type dictionary"
    #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     velocity = velocity.copy()
    #     if not isinstance(duration, dict):
    #         if isinstance(duration, float):
    #             _duration = {aid: duration for aid in joint_ids}
    #         else:
    #             error_message = "'duration' needs to be of type dictionary or number"
    #             raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     else:
    #         _duration = duration.copy()
    #     # Setup
    #     function_arguments = dict()
    #     for aid in joint_ids:
    #         function_arguments[aid] = (initial_position[aid], position[aid], velocity[aid], _duration[aid])
    #     self.append_command(joint_ids, 'set_up_pvt_motion', function_arguments, sync=False)
    #
    # @check_context
    # @format_parameters
    # def send_pvt_point(self, joint_ids, position, velocity, duration, count, last=False):
    #     """
    #         Append the command to add a pvt point to the motor buffer.
    #         PVT points can be added dynamically, while path is being executed.
    #
    #         :param joint_ids: List of motor ids that are to be used for the movement.
    #         :param position: Final position of motor in degrees [degree].
    #         :param duration: Time the motor takes to get to the final position in seconds [s].
    #         :param velocity: Final velocity at final position in degrees per second [degree/s].
    #         :param count: PVT point count
    #         :param last: Is last PVT point or not.
    #
    #         :return:
    #     """
    #     # check if no joint is released (this is a safety)
    #     if self.check_released() is True:
    #         error_message = "Robots can not move when any joint is released"
    #         raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
    #
    #     # Check validity
    #     if not isinstance(position, dict):
    #         error_message = "'position' needs to be of type dictionary"
    #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     position = position.copy()
    #     if not isinstance(velocity, dict):
    #         error_message = "'velocity' needs to be of type dictionary"
    #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     velocity = velocity.copy()
    #     if not isinstance(duration, dict):
    #         if isinstance(duration, float):
    #             _duration = {aid: duration for aid in joint_ids}
    #         else:
    #             error_message = "'duration' needs to be of type dictionary or float"
    #             raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     else:
    #         _duration = duration.copy()
    #     if not isinstance(count, dict):
    #         if isinstance(count, int):
    #             _count = {aid: count for aid in joint_ids}
    #         else:
    #             error_message = "'count' needs to be of type dictionary or integer"
    #             raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     else:
    #         _count = count.copy()
    #     if not isinstance(last, dict):
    #         if isinstance(last, bool):
    #             _last = {aid: last for aid in joint_ids}
    #         else:
    #             error_message = "'last' needs to be of type dictionary or bool"
    #             raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     else:
    #         _last = last.copy()
    #
    #     # Send PVT point
    #     function_arguments = dict()
    #     for aid in joint_ids:
    #         function_arguments[aid] = (position[aid], velocity[aid], _duration[aid], _count[aid], _last[aid])
    #     self.append_command(joint_ids, 'send_pvt_point', function_arguments, sync=False)
    # endregion

    # ///////////////////////////////////////////////////////////
    # Setting function declarations
    # ///////////////////////////////////////////////////////////
    @check_context
    @format_parameters
    def set_current(self, joint_ids, currents):
        """
            Set current in torque motion, this function is only effective in torque motion

            :param joint_ids: Execute for the following joint ids.
            :param currents: Current will be setting

            :return:
        """
        # Check validity
        if not isinstance(currents, dict):
            error_message = "'currents' needs to be of type dict"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        for aid in joint_ids:
            if aid not in currents.keys():
                error_message = "Can not find the %s joint value in 'currents'" % aid
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        # Set current
        function_arguments = dict()
        for aid in joint_ids:
            function_arguments[aid] = (currents[aid],)
        self.append_command(joint_ids, 'set_current', function_arguments, sync=False)

    @check_context
    @format_parameters
    def set_position(self, joint_ids, positions):
        """
            Changing position, only used in relative encoder.

            :param joint_ids: Execute for the following joint ids.
            :param positions: Buffer status

            :return:
        """
        # Check validity
        if not isinstance(positions, dict):
            error_message = "'positions' needs to be of type dict"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        for aid in joint_ids:
            if aid not in positions.keys():
                error_message = "Can not find the %s joint value in 'positions'" % aid
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        # Set position
        function_arguments = dict()
        for aid in joint_ids:
            function_arguments[aid] = (positions[aid],)
        self.append_command(joint_ids, 'set_position', function_arguments, sync=False)

    # region Disable PVT API
    # @check_context
    # @format_parameters
    # def set_buffer_status(self, joint_ids, buffer_status):
    #     """
    #         Set buffer status for this motor.
    #
    #         :param joint_ids: Execute for the following joint ids.
    #         :param buffer_status: Buffer status
    #
    #         :return:
    #     """
    #     if not isinstance(buffer_status, dict):
    #         if isinstance(buffer_status, int):
    #             buffer_status = {aid: buffer_status for aid in joint_ids}
    #         else:
    #             error_message = "'buffer_status' needs to be of type dict or integer"
    #             raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #     else:
    #         for aid in joint_ids:
    #             if aid not in buffer_status.keys():
    #                 error_message = "Can not find the %s joint value in 'buffer_status'" % aid
    #                 raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
    #
    #     function_arguments = dict()
    #     for aid in joint_ids:
    #         function_arguments[aid] = (buffer_status[aid],)
    #     self.append_command(joint_ids, 'set_buffer_status', function_arguments, sync=False)
    # endregion

    @check_context
    @format_parameters
    def set_output(self, joint_ids, signals):
        """
            Set output signal.

            :param joint_ids: Execute for the following joint ids.
            :param signals: Output signal

            :return:
        """
        if not isinstance(signals, dict):
            error_message = "'signals' needs to be of type dict"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        for aid in joint_ids:
            if aid not in signals.keys():
                error_message = "Can not find the %s joint value in 'signals'" % aid
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        function_arguments = dict()
        for aid in joint_ids:
            function_arguments[aid] = (signals[aid],)
        self.append_command(joint_ids, 'set_output', function_arguments, sync=False)

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    @format_parameters
    def get_joints(self, joint_ids, indeed=False):
        """
            Get current joint position measured in Deg.

            :param joint_ids: Execute for the following joint ids.
            :param indeed: Get joints without context

            :return: Joints position <dict>
        """
        # If position in context discover
        if 'position' in self.__context.parameters_to_discover or not indeed:
            # Check validity
            if 'position' not in self.__context.parameters.keys():
                error_message = "Can not get joints from data context"
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            # Get from context
            position = dict()
            for aid in joint_ids:
                position[aid] = self.__context.parameters['position'][aid]
            return position
        else:
            position = self.append_command(joint_ids, 'read_position', sync=False)
            return position

    @format_parameters
    def get_velocity(self, joint_ids):
        """
            Get current joint velocity measured in Deg/s.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints velocity <dict>
        """
        # If velocity in context discover
        if 'velocity' in self.__context.parameters_to_discover:
            # Check validity
            if 'velocity' not in self.__context.parameters.keys():
                error_message = "Can not get velocity from data context"
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            # Get from context
            velocity = dict()
            for aid in joint_ids:
                velocity[aid] = self.__context.parameters['velocity'][aid]
            return velocity
        else:
            velocity = self.append_command(joint_ids, 'read_velocity', sync=False)
            return velocity

    @format_parameters
    def get_current(self, joint_ids):
        """
            Get current joint current.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints current <dict>
        """
        # If current in context discover
        if 'current' in self.__context.parameters_to_discover:
            # Check validity
            if 'current' not in self.__context.parameters.keys():
                error_message = "Can not get current from data context"
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            # Get from context
            current = dict()
            for aid in joint_ids:
                current[aid] = self.__context.parameters['current'][aid]
            return current
        else:
            current = self.append_command(joint_ids, 'read_current', sync=False)
            return current

    @format_parameters
    def get_fault_status(self, joint_ids):
        """
            Get current joint fault status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints fault status <dict>
        """
        # If fault status in context discover
        if 'fault_status' in self.__context.parameters_to_discover:
            # Check validity
            if 'fault_status' not in self.__context.parameters.keys():
                error_message = "Can not get fault status from data context"
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            # Get from context
            fault_status = dict()
            for aid in joint_ids:
                fault_status[aid] = self.__context.parameters['fault_status'][aid]
            return fault_status
        else:
            fault_status = self.append_command(joint_ids, 'read_fault_status', sync=False)
            return fault_status

    @format_parameters
    def get_buffer_status(self, joint_ids):
        """
            Get current joint PVT buffer status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints buffer status <dict>
        """
        # If buffer status in context discover
        if 'buffer_status' in self.__context.parameters_to_discover:
            # Check validity
            if 'buffer_status' not in self.__context.parameters.keys():
                error_message = "Can not get buffer status from data context"
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            # Get from context
            buffer_status = dict()
            for aid in joint_ids:
                buffer_status[aid] = self.__context.parameters['buffer_status'][aid]
            return buffer_status
        else:
            buffer_status = self.append_command(joint_ids, 'read_buffer_status', sync=False)
            return buffer_status

    @format_parameters
    def get_event_status(self, joint_ids):
        """
            Get current joint event status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints event status <dict>
        """
        # If event status in context discover
        if 'event_status' in self.__context.parameters_to_discover:
            # Check validity
            if 'event_status' not in self.__context.parameters.keys():
                error_message = "Can not get event status from data context"
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            # Get from context
            event_status = dict()
            for aid in joint_ids:
                event_status[aid] = self.__context.parameters['event_status'][aid]
            return event_status
        else:
            event_status = self.append_command(joint_ids, 'read_event_status', sync=False)
            return event_status

    @format_parameters
    def get_input(self, joint_ids):
        """
            Get current joint IO status.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints IO status <dict>
        """
        # If input in context discover
        if 'io_input' in self.__context.parameters_to_discover:
            # Check validity
            if 'io_input' not in self.__context.parameters.keys():
                error_message = "Can not get io input from data context"
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
            # Get from context
            io_input = dict()
            for aid in joint_ids:
                io_input[aid] = self.__context.parameters['io_input'][aid]
            return io_input
        else:
            io_input = self.append_command(joint_ids, 'read_input', sync=False)
            return io_input

    @format_parameters
    def get_motion_event(self, joint_ids):
        """
            Get current joint motion event.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints motion event <dict>
        """
        motion_event = dict()
        for aid in joint_ids:
            motion_event[aid] = self.__joints[str(aid)].motion_event
        return motion_event

    @format_parameters
    def get_joint_parameters(self, joint_ids, params_name):
        """
            Get joint parameters.

            :param joint_ids: Execute for the following joint ids.
            :param params_name: Name of parameter

            :return: Joints parameters <dict>
        """
        params = dict()
        for aid in joint_ids:
            try:
                params[aid] = self.__joints[aid].config.get(params_name)
            except Exception as e:
                error_message = "Params '%s' could not find in Joint %s\'s config: %s" % (params_name, aid, repr(e))
                logger.error(error_message)
                raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)
        return params

    # ///////////////////////////////////////////////////////////
    # Callback function declarations
    # ///////////////////////////////////////////////////////////
    @format_parameters
    def update_position(self, joint_ids):
        """
            Update position and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        position = self.append_command(joint_ids, 'read_position', sync=False)
        if position == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['position'][aid] = position[aid]
        return position

    @format_parameters
    def update_velocity(self, joint_ids):
        """
            Update velocity and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        velocity = self.append_command(joint_ids, 'read_velocity', sync=False)
        if velocity == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['velocity'][aid] = velocity[aid]
        return velocity

    @format_parameters
    def update_current(self, joint_ids):
        """
            Update current and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        current = self.append_command(joint_ids, 'read_current', sync=False)
        if current == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['current'][aid] = current[aid]
        return current

    @format_parameters
    def update_torque(self, joint_ids):
        """
            Update torque and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        torque = self.append_command(joint_ids, 'read_torque', sync=False)
        if torque == {}:
            return
        for aid in joint_ids:
            if torque[aid] is not None:
                self.__context.parameters['torque'][aid] = torque[aid]
        return torque

    @format_parameters
    def update_fault_status(self, joint_ids):
        """
            Update fault status and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        fault_status = self.append_command(joint_ids, 'read_fault_status', sync=False)
        if fault_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['fault_status'][aid] = fault_status[aid]
        return fault_status

    @format_parameters
    def update_buffer_status(self, joint_ids):
        """
            Update buffer status and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        buffer_status = self.append_command(joint_ids, 'read_buffer_status', sync=False)
        if buffer_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['buffer_status'][aid] = buffer_status[aid]
        return buffer_status

    @format_parameters
    def update_event_status(self, joint_ids):
        """
            Update event status and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        event_status = self.append_command(joint_ids, 'read_event_status', sync=False)
        if event_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['event_status'][aid] = event_status[aid]

        if False not in event_status.values():
            if not self.__motion_status.value & ST_BIT8:
                self.__context.remove_parameters_to_discover("event_status")
                self.__motion_status.Cease()
            else:
                self.__context.remove_parameters_to_discover("event_status")
        return event_status

    @format_parameters
    def update_input(self, joint_ids):
        """
            Update io input and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        input_status = self.append_command(joint_ids, 'read_input', sync=False)
        if input_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['io_input'][aid] = input_status[aid]
        return input_status

    def check_callback(self):
        """
            Data update event trigger

            :return:
        """
        self.append_command(set(self.__joint_ids), 'check_unrequested_messages', sync=False)

    # ///////////////////////////////////////////////////////////
    # Command appending function declarations
    # ///////////////////////////////////////////////////////////
    def append_command(self, joint_ids, function_name, function_arguments=None, sync=True):
        """
            Append command to motor handle

            :param joint_ids: Execute for the following joint ids.
            :param function_name: Function name matching command.
            :param function_arguments: Function args
            :param sync: Sync Executing Command

            :return: Function returns matching command
        """
        # Check validity
        # if not isinstance(joint_ids, set):
        #     error_message = "'joint_ids' needs to be of type set"
        #     raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        # if not isinstance(function_name, str):
        #     error_message = "Function name needs to be of type string"
        #     raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        # if function_arguments is not None:
        #     if not isinstance(function_arguments, dict):
        #         error_message = "Function arguments needs to be of type dict"
        #         raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)

        thread_id = get_ident()
        result = {}
        answer = {}
        error = {}
        for aid in joint_ids:
            if type(aid) is int:
                aid = str(aid)
            # Add request into queue and get response
            if thread_id not in self.__joints[aid].response:
                self.__joints[aid].response[thread_id] = Queue()
            if self.__joints[aid].enabled:
                if function_arguments is None:
                    self.__joints[aid].request.put([function_name, (), thread_id])
                else:
                    self.__joints[aid].request.put([function_name, function_arguments[aid], thread_id])
                if sync:
                    answer[aid], error[aid] = self.__joints[aid].response[thread_id].get()

        if not sync:
            for aid in joint_ids:
                if type(aid) is int:
                    aid = str(aid)
                if self.__joints[aid].enabled:
                    answer[aid], error[aid] = self.__joints[aid].response[thread_id].get()
                else:
                    assertion_message = "Commands can only be appended while enabled"
                    raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, assertion_message)

        for aid in joint_ids:
            # Error manage
            if error[aid] is not None:
                if isinstance(error[aid], CommError):
                    logger.error("Communication error happened: %s" % error[aid].message_text)
                    # 通信错误超过N秒判断为连接中断
                    t = time.monotonic()
                    # 单次错误间隔超过N秒判断为偶发连接中断
                    if len(self.__error_list) > 0 and t - self.__error_list[-1] > self.__disconnect_time:
                        self.__error_list.clear()
                    # 每次错误添加到错误队列中
                    self.__error_list.append(t)
                    # 连续错误且错误间隔大于N秒判断为连接中断
                    if self.__error_list[-1] - self.__error_list[0] > self.__disconnect_time:
                        error_message = "Connection has lost for over %d seconds" % self.__disconnect_time
                        logger.error(error_message)
                        self.context.event = Event(EVENT_DISCONNECTED, XIMAGING_ERROR_DRIVER_COMM, error_message)
                        self.shutdown()
                        raise KeyboardInterrupt(error_message)
                else:
                    raise error[aid]
            else:
                result[aid] = answer[aid]
        return result

    # ///////////////////////////////////////////////////////////
    # PVT Motion function declarations
    # ///////////////////////////////////////////////////////////
    @check_context
    def create_pvt_motion(self, joint_ids=None):
        """
            Create the PVT motion

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        if (not self.__motion_status.isReady()) \
                or self.__motion_status.value & ST_BIT1 \
                or self.__motion_status.value & ST_BIT4 \
                or (not self.__motion_status.value & ST_BIT8):
            error_message = "It can't create PVT motion when it's not ready: %s" % self.__motion_status.value
            raise AssertError(XIMAGING_ERROR_DRIVER_CONFLICT, error_message)

        if self.__pvt_motion is not None:
            if self.__pvt_motion.actived:
                logger.warning("PVT Motion is actived, wait for stopping")
                self.__pvt_motion.join()
                self.__pvt_motion = None
        self.__pvt_motion = PVTMotion(self, joint_ids)
        self.__pvt_motion.start()
        time.sleep(0.1)
        self.__context.add_parameters_to_discover("event_status")

    @check_context
    def add_point_to_pvt_motion(self, position, velocity, duration, last):
        """
            Add a pvt point to the pvt motion.

            :param position: Final position of motor in degrees [degree].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param duration: Time the motor takes to get to the final position in seconds [s].
            :param last: Is last PVT point or not.

            :return:
        """
        if self.__pvt_motion is None:
            error_message = "PVT motion is not created"
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
            # return False

        if not self.__pvt_motion.actived:
            if self.__pvt_motion.err is not None:
                raise self.__pvt_motion.err
            else:
                error_message = "PVT motion is not actived, create it firstly"
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
                # return False

        self.__pvt_motion.add([position, velocity, duration, last])
        # return True

    @check_context
    def get_pvt_motion_buffer_status(self):
        """
            Get buffer status from pvt motion.

            :return: Buffer status
        """
        if self.__pvt_motion is None:
            error_message = "PVT motion is not created"
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

        if not self.__pvt_motion.actived:
            if self.__pvt_motion.err is not None:
                raise self.__pvt_motion.err
            else:
                error_message = "PVT motion is not actived, create it firstly"
                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

        return self.__pvt_motion.get_buffer_status()

    @check_context
    def wait_for_pvt_motion_start(self):
        """
            Wait for pvt motion start

            :return:
        """
        # if self.__pvt_motion is None:
        #     error_message = "PVT motion is not created"
        #     raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
        #
        # if not self.__pvt_motion.actived:
        #     if self.__pvt_motion.err is not None:
        #         raise self.__pvt_motion.err
        #     else:
        #         error_message = "PVT motion is not actived, create it firstly"
        #         raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)

        while True:
            if self.__pvt_motion is not None:
                if self.__pvt_motion.actived:
                    if self.__pvt_motion.running:
                        break
                    if self.__pvt_motion.err is not None:
                        raise self.__pvt_motion.err
            time.sleep(0.1)

    # ///////////////////////////////////////////////////////////
    # Test function declarations
    # ///////////////////////////////////////////////////////////
    def move_robot_j(self, joint_ids, pvts):
        function_arguments = dict()
        for aid in joint_ids:
            function_arguments[str(aid)] = (pvts[aid],)
        self.append_command(set(list(function_arguments.keys())), 'move_robot_j', function_arguments, sync=False)
