# -*- coding: utf-8 -*-
# ThirdParty
import configparser
import math
import os
import time
import threading
import ast
from queue import Queue

# Location
from OmniLibs.driver.motors.defines import *

# Unit
from OmniLibs.utils.check import *
from OmniLibs.utils.error import *


# /********************************************************************************************************************/
# /************************************************      Simulator      ***********************************************/
# /********************************************************************************************************************/
class Simulator(threading.Thread):
    interval = 0.01

    def __init__(self, motor):
        threading.Thread.__init__(self)
        self.setDaemon(True)
        self.motor = motor

        # Simulation params
        self.initial_position = 0.0
        self.position = 0.0
        self.velocity = 0.0
        self.acceleration = 0.0
        # Target params
        self.target_position = 0.0
        self.event_status = 1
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
            Main simulation loop
        """
        self.active = True
        while self.motor.mode == OFFLINE and self.active:
            # Profile position mode
            if self.motor.motion_mode == MOTION_PP:
                while not self.event_status and self.active:
                    error_posiiton = self.target_position - self.position
                    if abs(self.motor.enc_to_deg(error_posiiton)) < 0.001:
                        self.velocity = 0.0
                        self.acceleration = 0.0
                        self.event_status = 1
                        break
                    velocity = self.motor.enc_to_deg(self.motor.viu_to_enc(abs(self.velocity)))
                    delta_position = (1 if error_posiiton > 0 else -1) * (velocity * self.interval)
                    # Calc target offset
                    if abs(delta_position) > abs(self.motor.enc_to_deg(error_posiiton)):
                        delta_position = self.motor.enc_to_deg(error_posiiton)
                    # Execute and delay
                    time.sleep(self.interval)
                    # Set to simulation params
                    delta = self.motor.deg_to_enc(delta_position)
                    # Avoid position offset that is too low
                    # print(self.target_position, self.position, self.velocity, velocity, delta_position, delta)
                    if abs(delta_position) > 0.0 and delta == 0:
                        self.position += error_posiiton
                    else:
                        self.position += delta
            # Profile velocity mode
            if self.motor.motion_mode == MOTION_PV:
                while self.motor.motion_mode == MOTION_PV and self.active:
                    # Calc target offset
                    velocity = self.motor.enc_to_deg(self.motor.viu_to_enc(abs(self.velocity)))
                    delta_position = (1 if self.velocity > 0 else -1) * (velocity * self.interval)
                    # Execute and delay
                    time.sleep(self.interval)
                    # Set to simulation params
                    self.position = int(self.motor.deg_to_enc(self.motor.enc_to_deg(self.position) + delta_position))
            # Cyclic Synchronous Position Mode
            if self.motor.motion_mode == MOTION_CSP:
                if self.pvt_start:
                    self.event_status = False
                    if self.point_queue_size != 0:
                        #     if self.velocity != 0.0:
                        #         self.point_status = self.point_count | PVT_BUFFER_EMPTY
                        #     else:
                        #         self.point_status = self.point_count | PVT_BUFFER_EMPTY
                        #     self.velocity = 0.0
                        #     self.acceleration = 0.0
                        #     self.pvt_start = False
                        #     self.event_status = True
                        # else:
                        point = self.point_queue.get()
                        self.point_queue_size -= 1
                        if point is not None:
                            self.position = point[0]
                            self.velocity = point[1]
                            time.sleep(point[2])
                            last = point[4]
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

                            if last:
                                self.point_status = self.point_count | PVT_BUFFER_EMPTY
                                self.velocity = 0.0
                                self.acceleration = 0.0
                                self.pvt_start = False
                                self.event_status = True
                        else:
                            self.velocity = 0.0
                            self.acceleration = 0.0
                            self.pvt_start = False
                            self.event_status = True
                # time.sleep(0.01)
            time.sleep(0.01)

    def move_absolute(self, position, velocity, acceleration):
        """
            Move with trapezoidal speed profile.

            :param position: Final position of motor in degrees.
            :param velocity: Final velocity at final position in degrees per second.
            :param acceleration: Time the motor takes to get to the final position in seconds.

            :return:
        """
        if self.pvt_start:
            self.stop()
        self.target_position = position
        self.velocity = velocity
        self.acceleration = acceleration
        self.event_status = 0

    def move_velocity(self, velocity, acceleration):
        """
            Move with trapezoidal speed profile.

            :param velocity: Final velocity at final position in degrees per second.
            :param acceleration: Time the motor takes to get to the final position in seconds.

            :return:
        """
        if self.pvt_start:
            self.stop()
        self.velocity = velocity
        self.acceleration = acceleration
        self.event_status = 1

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
        self.point_status = 0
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
            if not self.point_status & PVT_BUFFER_EMPTY:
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
            Set buffer length for this simulation.

            :param buffer_length: Buffer length

            :return:
        """
        self.point_buffer_size = buffer_length

    def set_buffer(self, buffer_status):
        """
            Set buffer status for this simulation.

            :param buffer_status: Buffer status

            :return:
        """
        self.point_status = buffer_status

    def get_position(self):
        """
            Get current load position measured in ENC.

            :return: Position
        """
        return self.position

    def get_velocity(self):
        """
            Get current load speed measured in ENC.

            :return : Velocity
        """
        return self.velocity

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
        # PP
        self.velocity = 0.0
        self.acceleration = 0.0
        self.event_status = 1
        # CSP
        self.point_queue.queue.clear()
        self.point_queue.put(None)

    def finalize(self):
        """
            Simulator finalize

            :return:
        """
        if self.pvt_start:
            self.stop()
        self.active = False
        self.join()


# /********************************************************************************************************************/
# /*******************************************      Motor Config Loader      ******************************************/
# /********************************************************************************************************************/
class MotorConfig:
    DETAIL = 'DETAIL'

    def __init__(self, name, resources):
        self.__name = name
        # Load resources
        if resources is None:
            self.__resources = os.getcwd()
        else:
            self.__resources = resources
        # Get robot name and set path
        self.__robot_name = self.__name.split("-")[0]
        self.__robot_config_path = os.path.join(self.__resources, 'devices', self.__robot_name)
        self.__motor_config_path = os.path.join(self.__resources, 'motors')
        self.__parameters = {}
        self.__setup_file = None

    @property
    def robot_config_path(self):
        return self.__robot_config_path

    @property
    def motor_config_path(self):
        return self.__motor_config_path

    @property
    def setup_file(self):
        return self.__setup_file

    @staticmethod
    def read_parameter(config_type, config_parameter, config_file):
        """
            Read parameters for config file

            :param config_type: Section name for config file
            :param config_parameter: Parameter name for config file
            :param config_file: Config file handle

            :return: config parameter
        """
        if config_type not in config_file.sections():
            error_message = "Config file %s doesn't contain section %s" % (config_file, config_type)
            raise Exception(error_message)
        if config_parameter not in config_file[config_type]:
            error_message = "Parameter '%s' in [%s] could not be read" % (str(config_parameter), str(config_type))
            raise Exception(error_message)
        return config_file[config_type][config_parameter]

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def load(self):
        """
            Load motor parameters for config file

            :return: MotorConfig
        """
        # Load joint parameters
        try:
            model_path = os.path.normpath(os.path.join(self.__robot_config_path, self.__name))
            model_config_file = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))
            model_config_file.read(model_path)
            self.__read_base_parameters(model_config_file)
        except Exception as err:
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, "Read base parameters with error: %s" % repr(err))
        except configparser.DuplicateOptionError:
            error_message = "Two parameters in '%s' have the same name" % self.__name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.DuplicateSectionError:
            error_message = "Two parameter sections in '%s' have the same name" % self.__name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.MissingSectionHeaderError:
            error_message = "A section in '%s' is missing" % self.__name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)

        # Load motor parameters
        try:
            self.__setup_file = os.path.join(self.__motor_config_path,
                                             self.__parameters['motor'], self.__parameters['motor'] + '.t.zip')
            motor_path = os.path.normpath(os.path.join(self.__motor_config_path,
                                                       self.__parameters['motor'], 'config'))
            motor_config_file = configparser.ConfigParser(inline_comment_prefixes=('#', ';'))
            motor_config_file.read(motor_path)
            self.__read_motor_parameters(motor_config_file)
        except Exception as err:
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, "Read motor parameters with error: %s" % repr(err))
        except configparser.DuplicateOptionError:
            error_message = "Two parameters in '%s' have the same name" % self.__name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.DuplicateSectionError:
            error_message = "Two parameter sections in '%s' have the same name" % self.__name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        except configparser.MissingSectionHeaderError:
            error_message = "A section in '%s' is missing" % self.__name
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG, error_message)
        return self

    def __read_base_parameters(self, file):
        """
            Load joint parameters

            :param file: Config file handle

            :return:
        """
        # Get joint id
        self.__parameters['id'] = int(self.read_parameter(self.DETAIL, 'id', file))
        # Get motor name
        self.__parameters['motor'] = self.read_parameter(self.DETAIL, 'motor', file)
        # Get Joint type
        self.__parameters['type'] = self.read_parameter(self.DETAIL, 'type', file)
        # Get limit
        lower_angle_limit = float(self.read_parameter(self.DETAIL, 'lower_angle_limit', file))
        upper_angle_limit = float(self.read_parameter(self.DETAIL, 'upper_angle_limit', file))
        if lower_angle_limit > upper_angle_limit:
            error_message = "'lower_angle_limit' of component '%s' " \
                            "has to be smaller than 'upper_angle_limit'" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['lower_angle_limit'] = lower_angle_limit
        self.__parameters['upper_angle_limit'] = upper_angle_limit
        velocity_limit = float(self.read_parameter(self.DETAIL, 'velocity_limit', file))
        self.__parameters['velocity_limit'] = velocity_limit
        acceleration_limit = float(self.read_parameter(self.DETAIL, 'acceleration_limit', file))
        self.__parameters['acceleration_limit'] = acceleration_limit
        # Get kinematics params
        kinematics_flip = 0
        if 'kinematics_flip' in file[self.DETAIL]:
            kinematics_flip = int(self.read_parameter(self.DETAIL, 'kinematics_flip', file))
            if kinematics_flip != 0 and kinematics_flip != 1:
                error_message = "'kinematics_flip' of component '%s' has to be either 0 or 1" % self.DETAIL
                raise Exception(error_message)
        self.__parameters['kinematics_flip'] = kinematics_flip
        kinematics_offset = 0
        if 'kinematics_offset' in file[self.DETAIL]:
            kinematics_offset = float(self.read_parameter(self.DETAIL, 'kinematics_offset', file))
        self.__parameters['kinematics_offset'] = kinematics_offset
        # Get dynamic params
        dynamics_m = 0
        if 'dynamics_m' in file[self.DETAIL]:
            dynamics_m = float(self.read_parameter(self.DETAIL, 'dynamics_m', file))
        self.__parameters['dynamics_m'] = dynamics_m
        dynamics_com = [0.0, 0.0, 0.0]
        if 'dynamics_com' in file[self.DETAIL]:
            dynamics_com = ast.literal_eval(self.read_parameter(self.DETAIL, 'dynamics_com', file))
            if not CheckTypes.is_list_of_numbers(dynamics_com, 3):
                error_message = "'dynamics_com' of component '%s' must be size of [0.0, 0.0, 0.0]" % self.DETAIL
                raise Exception(error_message)
        self.__parameters['dynamics_com'] = dynamics_com
        dynamics_i = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]
        if 'dynamics_i' in file[self.DETAIL]:
            dynamics_i = ast.literal_eval(self.read_parameter(self.DETAIL, 'dynamics_i', file))
            if not CheckTypes.is_list(dynamics_i) and len(dynamics_i) == 3:
                error_message = "'dynamics_i' of component '%s' must be size of inertial matrix" % self.DETAIL
                raise Exception(error_message)
            for i in range(len(dynamics_i)):
                if not CheckTypes.is_list_of_numbers(dynamics_i[i], 3):
                    error_message = "'dynamics_i' of component '%s' must be size of inertial matrix" % self.DETAIL
                    raise Exception(error_message)
        self.__parameters['dynamics_i'] = dynamics_i
        dynamics_jm = 0.0
        if 'dynamics_jm' in file[self.DETAIL]:
            dynamics_jm = float(self.read_parameter(self.DETAIL, 'dynamics_jm', file))
        self.__parameters['dynamics_jm'] = dynamics_jm
        dynamics_b = 0.0
        if 'dynamics_b' in file[self.DETAIL]:
            dynamics_b = float(self.read_parameter(self.DETAIL, 'dynamics_b', file))
        self.__parameters['dynamics_b'] = dynamics_b
        dynamics_tc = 0.0
        if 'dynamics_tc' in file[self.DETAIL]:
            dynamics_tc = ast.literal_eval(self.read_parameter(self.DETAIL, 'dynamics_tc', file))
            if not CheckTypes.is_list_of_numbers(dynamics_tc, 2):
                error_message = "'dynamics_tc' of component '%s' must be size of [0.0, 0.0]" % self.DETAIL
                raise Exception(error_message)
        self.__parameters['dynamics_tc'] = dynamics_tc
        # Get motion params
        self.__parameters['motion_complete_limit'] = float(
            self.read_parameter(self.DETAIL, 'motion_complete_limit', file))
        self.__parameters['motion_complete_ratio'] = float(
            self.read_parameter(self.DETAIL, 'motion_complete_ratio', file))
        # Add by sjhuang 20240705
        motion_complete_preview = 0.0
        if 'motion_complete_preview' in file[self.DETAIL]:
            motion_complete_preview = abs(float(self.read_parameter(self.DETAIL, 'motion_complete_preview', file)))
        self.__parameters['motion_complete_preview'] = motion_complete_preview
        # Add by sjhuang 20240705 end
        self.__parameters['control_error_time'] = float(self.read_parameter(self.DETAIL, 'control_error_time', file))
        # Get mechanical params
        mounting_direction = int(self.read_parameter(self.DETAIL, 'mounting_direction', file))
        if abs(mounting_direction) != 1:
            error_message = "'mounting_direction' of component '%s' has to be either 1 or -1" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['mounting_direction'] = mounting_direction
        mechanical_stop = int(self.read_parameter(self.DETAIL, 'mechanical_stop', file))
        if mechanical_stop != 0 and mechanical_stop != 1:
            error_message = "'mechanical_stop' of component '%s' has to be either 0 or 1" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['mechanical_stop'] = mechanical_stop
        mechanical_offset = mounting_direction * float(self.read_parameter(self.DETAIL, 'mechanical_offset', file))
        self.__parameters['mechanical_offset'] = mechanical_offset
        # Get host callback mode
        host_callback_mode = int(self.read_parameter(self.DETAIL, 'host_callback_mode', file))
        if host_callback_mode != 0 and host_callback_mode != 1:
            error_message = "'host_callback_mode' of component '%s' has to be either 0 or 1" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['host_callback_mode'] = host_callback_mode
        # Get calibration params
        # calibration_mode: calibration mode, how to calibrate
        self.__parameters['calibration_mode'] = int(self.read_parameter(self.DETAIL, 'calibration_mode', file))
        # calibration_direction: motion direction in calibration process
        calibration_direction = int(self.read_parameter(self.DETAIL, 'calibration_direction', file))
        if abs(calibration_direction) != 1:
            error_message = "'calibration_direction' of component '%s' has to be either 1 or -1" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_direction'] = calibration_direction
        # calibration_bit: joint IO bit check, connect to sensor
        self.__parameters['calibration_bit'] = int(self.read_parameter(self.DETAIL, 'calibration_bit', file))
        calibration_bit = float(self.read_parameter(self.DETAIL, 'calibration_bit', file))
        if calibration_bit < 0:
            error_message = "'calibration_bit' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_bit'] = calibration_bit
        # calibration_factor: position setting after calibration
        self.__parameters['calibration_factor'] = float(self.read_parameter(self.DETAIL, 'calibration_factor', file))
        # calibration_isrest: is going to rest position or not
        calibration_isrest = int(self.read_parameter(self.DETAIL, 'calibration_isrest', file))
        if calibration_isrest != 0 and calibration_isrest != 1:
            error_message = "'calibration_isrest' of component '%s' has to be either 0 or 1" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_isrest'] = calibration_isrest
        # calibration_rest: rest position
        calibration_rest = float(self.read_parameter(self.DETAIL, 'calibration_rest', file))
        self.__parameters['calibration_rest'] = calibration_rest
        # calibration_vel1: fast velocity for calibration
        calibration_vel1 = float(self.read_parameter(self.DETAIL, 'calibration_vel1', file))
        if calibration_vel1 < 0:
            error_message = "'calibration_vel1' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_vel1'] = calibration_vel1
        # calibration_acc1: fast acceleration for calibration
        calibration_acc1 = float(self.read_parameter(self.DETAIL, 'calibration_acc1', file))
        if calibration_acc1 < 0:
            error_message = "'calibration_acc1' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_acc1'] = calibration_acc1
        # calibration_vel2: slow velocity for calibration
        calibration_vel2 = float(self.read_parameter(self.DETAIL, 'calibration_vel2', file))
        if calibration_vel2 < 0:
            error_message = "'calibration_vel2' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_vel2'] = calibration_vel2
        # calibration_acc2: slow acceleration for calibration
        calibration_acc2 = float(self.read_parameter(self.DETAIL, 'calibration_acc2', file))
        if calibration_acc2 < 0:
            error_message = "'calibration_acc2' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_acc2'] = calibration_acc2
        # calibration_vel_reset: velocity for moving to rest position
        calibration_vel_rest = float(self.read_parameter(self.DETAIL, 'calibration_vel_rest', file))
        if calibration_vel_rest < 0:
            error_message = "'calibration_vel_rest' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_vel_rest'] = calibration_vel_rest
        # calibration_acc_rest: acceleration for moving to rest position
        calibration_acc_rest = float(self.read_parameter(self.DETAIL, 'calibration_acc_rest', file))
        if calibration_acc_rest < 0:
            error_message = "'calibration_acc_rest' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['calibration_acc_rest'] = calibration_acc_rest
        # Add by sjhuang 20240604
        collision_brake_release = 0
        if 'collision_brake_release' in file[self.DETAIL]:
            collision_brake_release = int(self.read_parameter(self.DETAIL, 'collision_brake_release', file))
        self.__parameters['collision_brake_release'] = collision_brake_release
        # Add by sjhuang 20240604 end

    def __read_motor_parameters(self, file):
        """
            Load motor parameters

            :param file: Config file handle

            :return:
        """
        # Get version, type of motor controller
        self.__parameters['version'] = self.read_parameter(self.DETAIL, 'version', file)
        # Get control loop mode
        self.__parameters['loop_control'] = self.read_parameter(self.DETAIL, 'loop_control', file)
        # Get transmission ratio
        transmission_ratio = float(self.read_parameter(self.DETAIL, 'transmission_ratio', file))
        if transmission_ratio < 0:
            error_message = "'transmission ratio' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['transmission_ratio'] = transmission_ratio
        # Get open loop resolution or load end resolution
        resolution = float(self.read_parameter(self.DETAIL, 'resolution', file))
        if resolution < 0:
            error_message = "'resolution' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['resolution'] = resolution
        # Get encoder type, absolute or relative
        encoder_type = self.read_parameter(self.DETAIL, 'encoder_type', file)
        self.__parameters['encoder_type'] = encoder_type
        # Get encoder resolution or motor end resolution
        encoder_resolution = float(self.read_parameter(self.DETAIL, 'encoder_resolution', file))
        if encoder_resolution < 0:
            error_message = "'encoder_resolution' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['encoder_resolution'] = encoder_resolution
        # Get encoder direction
        encoder_direction = int(self.read_parameter(self.DETAIL, 'encoder_direction', file))
        if abs(encoder_direction) != 1:
            error_message = "'encoder_direction' of component '%s' has to be either 1 or -1" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['encoder_direction'] = encoder_direction
        # Get current limit
        current_limit = float(self.read_parameter(self.DETAIL, 'current_limit', file))
        if current_limit < 0:
            error_message = "'current_limit' of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['current_limit'] = current_limit
        # Get unit calc param
        i_max_ps = float(self.read_parameter(self.DETAIL, 'i_max_ps', file))
        if i_max_ps < 0:
            error_message = "'i_max_ps' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['i_max_ps'] = i_max_ps
        ts_s = float(self.read_parameter(self.DETAIL, 'ts_s', file))
        if ts_s < 0:
            error_message = "'ts_s' limit of component '%s' has to be a positive float" % self.DETAIL
            raise Exception(error_message)
        self.__parameters['ts_s'] = ts_s
        # Calc epc for unit calc
        self.__parameters['epc'] = self.__parameters['transmission_ratio'] * self.__parameters['resolution']
        self.__parameters['encoder_epc'] = \
            self.__parameters['transmission_ratio'] * self.__parameters['encoder_resolution']
        # Add by sjhuang 20240924
        is_trajectory_supported = 0
        if 'is_trajectory_supported' in file[self.DETAIL]:
            is_trajectory_supported = int(self.read_parameter(self.DETAIL, 'is_trajectory_supported', file))
        self.__parameters['is_trajectory_supported'] = is_trajectory_supported
        # Add by sjhuang 20240924 end

    def get(self, param_name):
        """
            Get params from config

            :param param_name: Name of param

            :return: Param value
        """
        if param_name not in self.__parameters.keys():
            raise ConfigError(XIMAGING_ERROR_DRIVER_CONFIG,
                              "Unrecognized config key '%s' in Joint %s" % (param_name, self.__parameters['id']))
        return self.__parameters[param_name]


# /********************************************************************************************************************/
# /***********************************************      Motor Base      ***********************************************/
# /********************************************************************************************************************/
# 关节基类
class MotorBase(threading.Thread):
    def __init__(self, aid, model, connection, mode, resources, config=None):
        self.thread_name = 'Motor' + str(aid)
        threading.Thread.__init__(self, name=self.thread_name)
        self.setDaemon(True)
        # 身份识别
        self.id = str(aid)
        self.model = model
        self.mode = mode
        # 连接参数
        self.connection = connection
        # 配置文件
        if config is None:
            self.config = MotorConfig(model, resources).load()
        else:
            self.config = config
        # 交互队列
        self.request = Queue()
        self.response = {}
        # 状态
        self.enabled = False
        # 运动控制状态
        self.is_released = False
        # 运动控制模式
        self.motion_mode = MOTION_PP
        # 运动控制相关参数
        self.motion_range = 0.0
        self.motion_time = time.monotonic()
        self.motion_start_time = time.monotonic()
        self.motion_position = 0.0
        self.motion_complete_advance = 0.0
        # 运动控制事件
        self.motion_event = MOTION_NONE
        # 仿真模拟器
        if self.mode == OFFLINE:
            self.simulator = Simulator(self)
        # PVT Motion
        self.pvt_motion = None

    # ///////////////////////////////////////////////////////////
    # Format error message function declarations
    # ///////////////////////////////////////////////////////////
    def message_filter(self, msg, last_err=False):
        """
            Format message.
            adding motor name and driver last error text if getting error API existed.
            Need define get_last_error_text, if the last error can get from motor driver.

            :return: Message after format
        """
        if last_err and hasattr(self, "get_last_error_text"):
            return "%s(%s) %s, Last error text: %s" \
                   % (self.thread_name, self.model, msg, getattr(self, "get_last_error_text")())
        else:
            return "%s(%s) %s" % (self.thread_name, self.model, msg)

    # ///////////////////////////////////////////////////////////
    # Thread working function declarations
    # ///////////////////////////////////////////////////////////
    def run(self):
        """
            Thread working function. First initialize the motor,
            then begin the main loop, periodically executing the first command in the command queue.

            :return:
        """
        try:
            self.initialize()
            answer = [0, None]
        except Exception as error:
            answer = [0, error]
        self.response['initialize'].put(answer)
        while self.enabled:
            self.execute()
            time.sleep(0.001)
        if self.mode == OFFLINE:
            self.simulator.finalize()

    def prepare_for_execute(self):
        """
            This function used for selecting axis before executing command.

            :return:
        """
        pass

    def execute(self):
        """
            Execute command

            :return:
        """
        # Get request from queue
        current_request = self.request.get()
        function_name = current_request[0]
        function_arguments = current_request[1]
        thread_id = current_request[2]
        # Check request funtion exist
        if hasattr(self, function_name):
            current_function = getattr(self, function_name)
            try:
                # Prepare for function execution
                self.prepare_for_execute()
                # Execute function
                answer = [current_function(*function_arguments), None]
            except Exception as error:
                answer = [0, error]
        else:
            assertion_message = self.message_filter('does not have a function called "%s"' % str(function_name))
            answer = [0, AssertError(XIMAGING_ERROR_DRIVER_ILLFUNC, assertion_message)]
        # Put return into response queue
        self.response[thread_id].put(answer)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual Function
    def initialize(self):
        """
            Initialize the motor,
            Opening comm channel, checking variable and register and power on motor.

            :return
        """
        if self.mode == OFFLINE:
            self.enabled = True
            return

    # Virtual Function
    def finalize(self):
        """
            Disconnect with driver

            :return:
        """
        self.shutdown()

    def shutdown(self):
        """
            Shutdown motor components

            :return:
        """
        self.enabled = False
        self.request.empty()
        if self.mode == OFFLINE:
            if self.simulator.active:
                self.simulator.finalize()

    # Virtual Function
    def power_on(self, set_mode=True):
        """
            Set motor power on, and set operation mode to Profile Position Mode.
            As the same time, will reset driver fault status

            :param set_mode: Set operation mode to Profile Position Mode or not

            :return:
        """
        pass

    # Virtual Function
    def power_off(self):
        """
            Set motor power off

            :return:
        """
        pass

    # Virtual Function
    def check_unrequested_messages(self):
        """
            Check the unrequested drive message.
            As the same time, the driver will be post message to host
            Check callback function

            :return:
        """
        pass

    # ///////////////////////////////////////////////////////////
    # Torque control function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual Function
    def release(self):
        """
            Setup torque motion.
            Motor will turn into release status

            :return:
        """
        if not self.is_released:
            self.is_released = True

    # Virtual Function
    def hold(self):
        """
            Stop the motion.
            Motor will turn into hold status

            :return:
        """
        if self.is_released:
            self.is_released = False

    # Virtual Function
    def set_up_torque_motion(self, initial):
        """
            Setup torque motion and set initial torque

            :param initial: Initial torque
            :return:
        """
        pass

    # ///////////////////////////////////////////////////////////
    # Motion control function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual Function
    def stop(self, set_mode=False):
        """
            Stop the motion

            :param set_mode: Set operation mode to Profile Position Mode or not

            :return:
        """
        pass

    # Virtual Function
    def collision(self):
        """
            Stop the motion by collision mode

            :return:
        """
        self.stop()

    # Virtual Function
    def recover(self):
        """
            Recover from error state

            :return:
        """
        self.power_on()

    # Virtual Function
    def calibrate(self):
        """
            Motor Homing

            :return:
        """
        pass

    # Virtual Function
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
        pass

    # Virtual Function
    def run_position_trigger(self):
        """
            Profile Position Mode.
            Move with trapezoidal speed profile.
            Trigger motion starting

            :return:
        """
        pass

    # Virtual Function
    def run_velocity_trapezoidal(self, velocity, acceleration):
        """
            Profile Velocity Mode.
            Move with trapezoidal speed profile.
            This function allows you to program a position profile with a trapezoidal shape of the speed.

            :param velocity: Final velocity at final position in degrees per second [degree/s].
            :param acceleration: Time the motor takes to get to the final position in seconds [s].

            :return:
        """
        pass

    # Virtual Function
    def wait_for_motor(self, io_bit=None, io_status=None, advance=False):
        """
            Wait for motion stop. Only used for Profile Position Mode.

            :param io_bit: List or integer of input bit that are to be waited for.
            :param io_status: List or integer of input bit that are to be matching.
            :param advance: Completed motion in advance.

            :return: flag on whether motion is stopped.
        """
        pass

    # Virtual Function
    def reset_fault_status(self):
        """
            Reset fault status on controlboard.

            :return:
        """
        pass

    # Virtual Function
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
        pass

    # Virtual Function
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
        pass

    # Virtual Function
    def update_motion(self):
        """
            Update to PVT motion, the PVT motion start

            :return:
        """
        pass

    # ///////////////////////////////////////////////////////////
    # Setting function declarations
    # ///////////////////////////////////////////////////////////
    def set_current(self, current):
        """
            Set current in torque motion, this function is only effective in torque motion

            :param current: Current will be setting

            :return:
        """
        pass

    def set_position(self, position):
        """
            Changing position, only used in relative encoder.

            :param position: Buffer status

            :return:
        """
        pass

    def set_buffer_status(self, buffer_status):
        """
            Set buffer status for this motor.

            :param buffer_status: Buffer status

            :return:
        """
        pass

    def set_output(self, signal):
        """
            Set output signal.

            :param signal: Output signal

            :return:
        """
        pass

    # ///////////////////////////////////////////////////////////
    # Reading function declarations
    # ///////////////////////////////////////////////////////////
    def read(self, method):
        """
            General read function, using to read motor related params

            :return: Function return matching method
        """
        # Check read function exist
        if hasattr(self, method) and 'read' in method:
            current_function = getattr(self, method)
            times = 0
            # Not over three times
            while True:
                try:
                    # Execute read function
                    answer = current_function()
                    return answer
                except CommError:
                    times += 1
                    if times >= 3:
                        error_message = self.message_filter("failed to catch data in method '%s'" % method)
                        raise ConnError(XIMAGING_ERROR_DRIVER_CONN, error_message)
        else:
            assertion_message = self.message_filter("does not have '%s' function called" % str(method))
            raise AssertError(XIMAGING_ERROR_DRIVER_ASSERT, assertion_message)

    def read_input(self):
        """
            Get current IO signal state.

            :return : IO signal state
        """
        pass

    def read_position(self):
        """
            Get current load position measured in ENC.
            Note that load_position = motor_position / transmission_ratio,
            where transmission_ratio is calculated using parameters read from parameters.cfg.

            :return: Position <float>
        """
        pass

    def read_velocity(self):
        """
            Get current load speed measured in ENC.

            :return : Velocity
        """
        pass

    def read_current(self):
        """
            Get current.

            :return: Current
        """
        pass

    def read_torque(self):
        """
            Get torque value from torque sensor. Unit mN*m

            :return: Torque
        """
        pass

    def read_fault_status(self):
        """
            Get fault status

            :return: fault status <integer>
        """
        pass

    def read_buffer_status(self):
        """
            Get buffer status.
            It includes much information including the buffer_low condition and the integrity count.

            :return: Buffer status <integer>
        """
        pass

    def read_event_status(self):
        """
            Get event status. Return a flag on whether event has occurred or not

            :return: Event status
        """
        pass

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
        return value

    # Acceleration/Deceleration unit conversion
    def enc_to_viu(self, value):
        """
            Convert speed unit from [enc/s] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        return value

    def enc_to_aiu(self, value):
        """
            Convert acceleration unit from [enc/s2] to [Internal Unit],
            for Brushless / DC brushed motor with quadrature encoder on motor only.

            :param value: The value need to convert

            :return : The value after convert
        """
        return value

    # Current/Torque unit conversion
    def ciu_to_amp(self, value):
        """
            Convert current unit from [Internal Unit] to [A].

            :param value: The value need to convert

            :return : The value after convert
        """
        return value

    def amp_to_ciu(self, value):
        """
            Convert current unit from [A] to [Internal Unit].

            :param value: The value need to convert

            :return : The value after convert
        """
        return value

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
        return value

    def enc_to_deg(self, value, encoder=False):
        """
            Convert degrees into encoder units.

            :param value: The value need to convert
            :param encoder: Convert mode

            :return : The value after convert
        """
        return value

    # ///////////////////////////////////////////////////////////
    # Other function declarations
    # ///////////////////////////////////////////////////////////
    def shift_calc(self, velocity, acceleration, interval):
        v = abs(acceleration) * interval
        if v > abs(velocity):
            acc_interval = abs(velocity / acceleration)  # v = a * t
            shift = abs(velocity) * (interval - acc_interval) + 0.5 * abs(acceleration) * math.pow(acc_interval, 2)
        else:
            shift = 0.5 * abs(acceleration) * math.pow(interval, 2)  # shift = 1/2 * a * t2
        return shift
