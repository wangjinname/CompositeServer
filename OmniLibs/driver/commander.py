# Thirdparty
import time
import math
import serial
import can
import canopen
from pymodbus.client.sync import ModbusSerialClient as ModbusClient
from queue import Queue
from threading import get_ident

# Location
from OmniLibs.driver.motors.motor import MotorConfig
from OmniLibs.driver.motors.zeroerr.motor import *
from OmniLibs.driver.motors.leadshinecl2c485.motor import *
from OmniLibs.driver.motors.leadshinel6p485.motor import *
from OmniLibs.driver.motors.leadshineld2can7010.motor import *
from OmniLibs.driver.motors.technosoft.motor import *
from OmniLibs.driver.motors.zeroerrcustom.motor import *

# Utils
from OmniLibs.driver.context import Context

from OmniLibs.utils.error import *

from OmniLibs import logger


# /********************************************************************************************************************/
# /***********************************************      Commander      ************************************************/
# /********************************************************************************************************************/
DISCONNECT_TIME = 3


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


class Commander:
    DEFAULT_PARAMETERS = {TECHNOSOFT: {'channel_name': '/dev/pcanusb32', 'channel_type': 'PEAK_SYS_PCAN_USB',
                                       'protocol': 'TMLCAN', 'host_id': 10, 'baud_rate': 500000},
                          LEADSHINECL2C485: {'port': '/dev/ttyLSBus', 'baudrate': 115200,
                                             'bytesize': 8, 'parity': 'N', 'stopbits': 1, 'timeout': 3},
                          LEADSHINEL6P485: {'port': '/dev/ttyLSBus', 'baudrate': 115200,
                                            'bytesize': 8, 'parity': 'N', 'stopbits': 1, 'timeout': 3},
                          LEADSHINELD2CAN7010: {'channel_name': 'PCAN_USBBUS1',
                                                'bus_type': 'pcan', 'baud_rate': 1000000},
                          ZEROERR: {'channel_name': 'PCAN_USBBUS1', 'bus_type': 'pcan', 'baud_rate': 1000000},
                          ZEROERRCUSTOM: {'channel_name': 'PCAN_USBBUS1', 'interface': 'pcan', 'baud_rate': 1000000}}

    def __init__(self, mode=ONLINE, parameters=None, resource=None):
        # Load Parameters
        if parameters is None:
            self.__parameters = self.DEFAULT_PARAMETERS
        else:
            self.__parameters = parameters
        # Load setup parameters
        self.__mode = mode
        self.__resource = resource
        # Joint variable
        self.__joints = {}
        self.__joint_ids = []
        self.__error_list = []
        # Communication bus
        self.__connections = {}
        # Base context (Joint state monitor)
        self.__context = Context(self)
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

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def get_joint_ids(self):
        """
            Get current joint ids

            :return Joint ids
        """
        return self.__joint_ids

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
                if version == TECHNOSOFT:
                    self.__connections[TECHNOSOFT] = self.__parameters[TECHNOSOFT]
                # LeadShine CL2C 485 or LeadShine L6P 485
                elif version == LEADSHINECL2C485 or version == LEADSHINEL6P485:
                    if self.__mode == ONLINE:
                        if version not in self.__connections.keys():
                            port = self.__parameters[version]['port']
                            baudrate = self.__parameters[version]['baudrate']
                            bytesize = self.__parameters[version]['bytesize']
                            parity = self.__parameters[version]['parity']
                            stopbits = self.__parameters[version]['stopbits']
                            timeout = self.__parameters[version]['timeout']
                            # Create modbus client
                            connection = ModbusClient(port=port, baudrate=baudrate,
                                                      databits=bytesize, parity=parity, stopbits=stopbits,
                                                      errorcheck="crc", method="RTU", timeout=timeout)
                            connected = connection.connect()
                            if not connected:
                                error_message = "Open channel failed with %s" % self.__parameters[version]
                                raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, error_message)
                            time.sleep(0.5)
                            self.__connections[version] = connection
                    else:
                        self.__connections[version] = None
                # ZeroErr CANOpen
                elif version == ZEROERR or version == LEADSHINELD2CAN7010:
                    if self.__mode == ONLINE:
                        if version not in self.__connections.keys():
                            bustype = self.__parameters[version]['bus_type']
                            channel = self.__parameters[version]['channel_name']
                            bitrate = self.__parameters[version]['baud_rate']
                            connection = canopen.Network()
                            connection.connect(bustype=bustype, channel=channel, bitrate=bitrate)
                            connection.check()
                            time.sleep(0.5)
                            self.__connections[version] = connection
                    else:
                        self.__connections[version] = None
                # ZeroErr Custom
                elif version == ZEROERRCUSTOM:
                    if self.__mode == ONLINE:
                        if version not in self.__connections.keys():
                            interface = self.__parameters[version]['interface']
                            channel = self.__parameters[version]['channel_name']
                            bitrate = self.__parameters[version]['baud_rate']
                            bus = can.interface.Bus(channel=channel, interface=interface, bitrate=bitrate)
                            notifier = can.Notifier(bus, [])
                            time.sleep(0.5)
                            self.__connections[version] = {'bus': bus, "notifier": notifier}
                    else:
                        self.__connections[version] = {'bus': None, "notifier": None}
                else:
                    raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT,
                                      "Failed in creating Joint[%s] communication connection with unknown version %s"
                                      % (str(aid), repr(version)))
                # Load Joint
                # Technosoft
                if version == TECHNOSOFT:
                    self.__joints[str(aid)] = Technosoft(aid, joint, self.__connections[version],
                                                         self.__mode, self.__resource)
                # LeadShine CL2C 485
                elif version == LEADSHINECL2C485:
                    self.__joints[str(aid)] = LeadShineCL2C485(aid, joint, self.__connections[version],
                                                               self.__mode, self.__resource)
                # LeadShine L6P 485
                elif version == LEADSHINEL6P485:
                    self.__joints[str(aid)] = LeadShineL6P485(aid, joint, self.__connections[version],
                                                              self.__mode, self.__resource)
                # LeadShine LD2-CAN 7010
                elif version == LEADSHINELD2CAN7010:
                    self.__joints[str(aid)] = LeadShineLD2CAN7010(aid, joint, self.__connections[version],
                                                                  self.__mode, self.__resource)
                # ZeroErr CANOpen
                elif version == ZEROERR:
                    self.__joints[str(aid)] = ZeroErr(aid, joint, self.__connections[version],
                                                      self.__mode, self.__resource)
                # ZeroErr Custom
                elif version == ZEROERRCUSTOM:
                    self.__joints[str(aid)] = ZeroErrCustom(aid, joint, self.__connections[version],
                                                            self.__mode, self.__resource)
                else:
                    raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT,
                                      "Failed in loading Joint[%s] with unknown version %s"
                                      % (str(aid), repr(version)))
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
        self.__enabled = True

    def shutdown(self):
        """
            Shutdown Commander

            :return
        """
        if self.__enabled:
            logger.info("Start to finalize")
            joint_ids = set(self.get_joint_ids())
            # Finalize all joints
            for aid in joint_ids:
                if self.__joints[aid].enabled:
                    self.__joints[aid].finalize()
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
                if key == LEADSHINECL2C485 or key == LEADSHINEL6P485:
                    self.__connections[key].close()
                elif key == ZEROERR or key == LEADSHINELD2CAN7010:
                    # for node_id in self.__connections[ZEROERR]:
                    #     node = self.__connections[ZEROERR][node_id]
                    #     node.nmt.state = 'PRE-OPERATIONAL'
                    self.__connections[key].sync.stop()
                    self.__connections[key].disconnect()
                elif key == ZEROERRCUSTOM:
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
        self.__append_command(joint_ids, 'power_off')

    @format_parameters
    def power_on(self, joint_ids):
        """
            Set joint power off

            :param joint_ids: Joint ids

            :return:
        """
        self.__append_command(joint_ids, 'power_on')

    # ///////////////////////////////////////////////////////////
    # Torque control function declarations
    # ///////////////////////////////////////////////////////////
    @format_parameters
    def release(self, joint_ids):
        """
            Setup torque motion.
            Joint will turn into release status

            :param joint_ids: Joint ids

            :return:
        """
        self.__append_command(joint_ids, 'release')

    @format_parameters
    def hold(self, joint_ids):
        """
            Stop the motion.
            Joint will turn into hold status

            :param joint_ids: Joint ids

            :return:
        """
        self.__append_command(joint_ids, 'hold')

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
        if joint_ids is None:
            joint_ids = self.__joint_ids
        self.__append_command(joint_ids, 'stop')

    @format_parameters
    def calibrate(self, joint_ids):
        """
            Joint Homing

            :return:
        """
        for aid in joint_ids:
            version = self.__joints[str(aid)].config.get('version')
            if version == TECHNOSOFT:
                lower_angle_limit = self.__joints[str(aid)].config.get('lower_angle_limit')
                upper_angle_limit = self.__joints[str(aid)].config.get('upper_angle_limit')
                calibration_mode = self.__joints[str(aid)].config.get('calibration_mode')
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
            elif version == LEADSHINECL2C485 or version == LEADSHINEL6P485:
                calibration_isrest = self.__joints[str(aid)].config.get('calibration_isrest')
                calibration_rest = self.__joints[str(aid)].config.get('calibration_rest')
                calibration_vel_rest = self.__joints[str(aid)].config.get('calibration_vel_rest')
                calibration_acc_rest = self.__joints[str(aid)].config.get('calibration_acc_rest')
                self.__append_command({aid}, 'calibrate')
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
        # Check validity
        if not isinstance(position, dict):
            error_message = "'position' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        position = position.copy()
        if not isinstance(velocity, dict):
            error_message = "'velocity' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        velocity = velocity.copy()
        if not isinstance(acceleration, dict):
            error_message = "'acceleration' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        acceleration = acceleration.copy()
        # Check if no joint is released (this is a safety)
        if self.check_released() is True:
            error_message = "Robots can not move when any joint is released"
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

        # Set motion value
        for aid in joint_ids:
            self.__append_command({aid}, 'run_position_trapezoidal', (position[aid], velocity[aid], acceleration[aid]))
        # Motion trigger
        for aid in joint_ids:
            self.__append_command({aid}, 'run_position_trigger')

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
        # Motion start
        for aid in joint_ids:
            self.__append_command({aid}, 'run_velocity_trapezoidal', (velocity[aid], acceleration[aid]))

    @format_parameters
    def wait_for_motors(self, joint_ids, io_bit=None, io_status=None):
        """
            This function allows for a script to wait until a joint motion is finished.
            This is a blocking function.

            :param joint_ids: List of motor ids that are to be waited for.
            :param io_bit: List or integer of input bit that are to be waited for.
            :param io_status: List or integer of input bit that are to be matching.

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
        # Wait for motor stopping
        while True:
            cnt = 0
            for aid in joint_ids:
                status = self.__append_command({aid}, 'wait_for_motor', (io_bit[aid], io_status[aid]))
                if status[aid]:
                    cnt += 1
            if cnt == len(joint_ids):
                time.sleep(0.1)
                break
            time.sleep(0.1)

    @format_parameters
    def reset_fault_status(self, joint_ids):
        """
            Reset fault status.

            :return:
        """
        self.__append_command(joint_ids, 'reset_fault_status')

    @format_parameters
    def set_up_pvt_motion(self, joint_ids, initial_position, position, velocity, duration):
        """
            Setup PVT motion and add a first PVT point to the motor buffer.

            :param joint_ids: List of motor ids that are to be used for the movement.
            :param initial_position: Initial position of the PVT motion [degree].
            :param position: Final position of motor in degrees [degree].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param duration: Time the motor takes to get to the final position in seconds [s].

            :return:
        """
        # check if no joint is released (this is a safety)
        if self.check_released() is True:
            error_message = "Robots can not move when any joint is released"
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

        # Check validity
        if not isinstance(initial_position, dict):
            error_message = "'initial_position' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        initial_position = initial_position.copy()
        if not isinstance(position, dict):
            error_message = "'position' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        position = position.copy()
        if not isinstance(velocity, dict):
            error_message = "'velocity' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        velocity = velocity.copy()
        if not isinstance(duration, dict):
            if isinstance(duration, float):
                _duration = {aid: duration for aid in joint_ids}
            else:
                error_message = "'duration' needs to be of type dictionary or number"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        else:
            _duration = duration.copy()
        # Setup
        for aid in joint_ids:
            self.__append_command({aid}, 'set_up_pvt_motion', (initial_position[aid], position[aid],
                                                               velocity[aid], _duration[aid]))

    @format_parameters
    def send_pvt_point(self, joint_ids, position, velocity, duration, last=False):
        """
            Append the command to add a pvt point to the motor buffer.
            PVT points can be added dynamically, while path is being executed.

            :param joint_ids: List of motor ids that are to be used for the movement.
            :param position: Final position of motor in degrees [degree].
            :param duration: Time the motor takes to get to the final position in seconds [s].
            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param last: Is last PVT point or not.

            :return:
        """
        # check if no joint is released (this is a safety)
        if self.check_released() is True:
            error_message = "Robots can not move when any joint is released"
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

        # Check validity
        if type(position) is not dict:
            error_message = "'position' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        position = position.copy()
        if type(velocity) is not dict:
            error_message = "'velocity' needs to be of type dictionary"
            raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        velocity = velocity.copy()
        if type(duration) is not dict:
            if type(duration) is float:
                _duration = {aid: duration for aid in joint_ids}
            else:
                error_message = "'duration' needs to be of type dictionary or number"
                raise ParamError(XIMAGING_ERROR_DRIVER_ILLPARAM, error_message)
        else:
            _duration = duration.copy()
        # Send PVT point
        for aid in joint_ids:
            self.__append_command({aid}, 'send_pvt_point', (position[aid], velocity[aid], _duration[aid]))

    @format_parameters
    def update_motion(self, joint_ids):
        """
            Execute the PVT motion stored in path point buffer.
            After execution, PVT points may still be added to the motor buffer.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        # check if no joint is released (this is a safety)
        if self.check_released() is True:
            error_message = "Robots can not move when any joint is released"
            raise ExecuteError(XIMAGING_ERROR_DRIVER_EXECUTE, error_message)

        self.__append_command(joint_ids, 'update_motion')

    # ///////////////////////////////////////////////////////////
    # Setting function declarations
    # ///////////////////////////////////////////////////////////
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
        for aid in joint_ids:
            self.__append_command(set(aid), 'set_current', (currents[aid],))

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
        for aid in joint_ids:
            self.__append_command(set(aid), 'set_position', (positions[aid],))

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

        for aid in joint_ids:
            self.__append_command(set(aid), 'set_output', (signals[aid],))

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    @format_parameters
    def get_joints(self, joint_ids):
        """
            Get current joint position measured in Deg.

            :param joint_ids: Execute for the following joint ids.

            :return: Joints position <dict>
        """
        # If position in context discover
        if 'position' in self.__context.parameters_to_discover:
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
            position = self.__append_command(joint_ids, 'read_position')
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
            velocity = self.__append_command(joint_ids, 'read_velocity')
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
            current = self.__append_command(joint_ids, 'read_current')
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
            fault_status = self.__append_command(joint_ids, 'read_fault_status')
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
            buffer_status = self.__append_command(joint_ids, 'read_buffer_status')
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
            event_status = self.__append_command(joint_ids, 'read_event_status')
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
            io_input = self.__append_command(joint_ids, 'read_input')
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
                error_message = "Params '%s' could not find in Joint %s\'s config" % (params_name, aid)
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
        position = self.__append_command(joint_ids, 'read_position')
        if position == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['position'][aid] = position[aid]

    @format_parameters
    def update_velocity(self, joint_ids):
        """
            Update velocity and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        velocity = self.__append_command(joint_ids, 'read_velocity')
        if velocity == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['velocity'][aid] = velocity[aid]

    @format_parameters
    def update_current(self, joint_ids):
        """
            Update current and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        current = self.__append_command(joint_ids, 'read_current')
        if current == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['current'][aid] = current[aid]

    @format_parameters
    def update_fault_status(self, joint_ids):
        """
            Update fault status and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        fault_status = self.__append_command(joint_ids, 'read_fault_status')
        if fault_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['fault_status'][aid] = fault_status[aid]
            # status = fault_status[aid]
            # if status["fault"]:
            #     logger.error("Raise a fault status(%s) with Joint %s" % (status, aid))

    @format_parameters
    def update_buffer_status(self, joint_ids):
        """
            Update buffer status and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        buffer_status = self.__append_command(joint_ids, 'read_buffer_status')
        if buffer_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['buffer_status'][aid] = buffer_status[aid]

    @format_parameters
    def update_event_status(self, joint_ids):
        """
            Update event status and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        event_status = self.__append_command(joint_ids, 'read_event_status')
        if event_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['event_status'][aid] = event_status[aid]

    @format_parameters
    def update_input(self, joint_ids):
        """
            Update io input and load into context.

            :param joint_ids: Execute for the following joint ids.

            :return:
        """
        input_status = self.__append_command(joint_ids, 'read_input')
        if input_status == {}:
            return
        for aid in joint_ids:
            self.__context.parameters['io_input'][aid] = input_status[aid]

    def check_callback(self):
        """
            Data update event trigger

            :return:
        """
        self.__append_command(set(self.__joint_ids), 'check_unrequested_messages')

    # ///////////////////////////////////////////////////////////
    # Command appending function declarations
    # ///////////////////////////////////////////////////////////
    def __append_command(self, joint_ids, function_name, function_arguments=()):
        """
            Append command to motor handle

            :param joint_ids: Execute for the following joint ids.
            :param function_name: Function name matching command.
            :param function_arguments: Function args

            :return: Function returns matching command
        """
        # Check validity
        if not isinstance(joint_ids, set):
            error_message = "'joint_ids' needs to be of type set"
            raise ParamError(XIMAGING_ERROR_TM_DRIVER_ILLPARAM, error_message)
        if not isinstance(function_name, str):
            error_message = "Function name needs to be of type string"
            raise ParamError(XIMAGING_ERROR_TM_DRIVER_ILLPARAM, error_message)
        if not isinstance(function_arguments, tuple):
            error_message = "Function arguments needs to be of type tuple"
            raise ParamError(XIMAGING_ERROR_TM_DRIVER_ILLPARAM, error_message)

        thread_id = get_ident()
        result = {}
        for aid in joint_ids:
            if type(aid) is int:
                aid = str(aid)
            # Add request into queue and get response
            if thread_id not in self.__joints[aid].response:
                self.__joints[aid].response[thread_id] = Queue()
            if self.__joints[aid].enabled:
                self.__joints[aid].request.put([function_name, function_arguments, thread_id])
                answer, error = self.__joints[aid].response[thread_id].get()
            else:
                assertion_message = "Commands can only be appended while enabled"
                raise AssertError(XIMAGING_ERROR_TM_DRIVER_ASSERT, assertion_message)
            # Error manage
            if error is not None:
                if isinstance(error, CommError):
                    logger.error("Communication error happened: %s" % error.message_text)
                    # 通信错误超过3秒判断为连接中断
                    t = time.monotonic()
                    # 单次错误间隔超过3秒判断为偶发连接中断
                    if len(self.__error_list) > 0 and t - self.__error_list[-1] > DISCONNECT_TIME:
                        self.__error_list.clear()
                    # 每次错误添加到错误队列中
                    self.__error_list.append(t)
                    # 连续错误且错误间隔大于3秒判断为连接中断
                    if self.__error_list[-1] - self.__error_list[0] > DISCONNECT_TIME:
                        error_message = "Connection has lost for over %d seconds" % DISCONNECT_TIME
                        logger.error(error_message)
                        self.shutdown()
                        raise KeyboardInterrupt(error_message)
                else:
                    raise error
            else:
                result[aid] = answer
        return result
