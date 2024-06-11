# -*- coding: utf-8 -*-

# Location


# /********************************************************************************************************************/
# /**********************************************      DH485 module      **********************************************/
# /********************************************************************************************************************/
class RobotIO:
    def __init__(self, address, robot):
        self.__robot = robot
        self.__IO1 = address['IO1']
        self.__IO2 = address['IO2']

    def initialize(self, **kwargs):
        """
            Initialize.

            :param kwargs: None

            :return:
        """
        pass

    def finalize(self):
        pass

    def set_gripper_force(self, force=100):
        pass

    def set_gripper_position(self, position, block=True):
        if position == 0:
            self.__robot.set_io_status(self.__IO1, 1)
            self.__robot.set_io_status(self.__IO2, 0)
        else:
            self.__robot.set_io_status(self.__IO1, 0)
            self.__robot.set_io_status(self.__IO2, 1)
            pass

    def set_gripper_velocity(self, velocity):
        pass

    def get_gripper_initialize_status(self):
        pass

    def get_gripper_position(self):
        pass

    def get_gripper_status(self):
        return None

    def get_error_status(self):
        return None





