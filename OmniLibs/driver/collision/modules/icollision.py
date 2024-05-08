# -*- coding: utf-8 -*-
# Location
from OmniLibs.utils.error import *


# /********************************************************************************************************************/
# /**********************************************      ICollision      ************************************************/
# /********************************************************************************************************************/
class ICollision(object):
    def __init__(self, arguments):
        self.arguments = arguments

        self.initial = False
        self.identifying = False
        self.catching = False
        self.collision = False

        self.level = 6

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual function
    def judge(self, context):
        """
            Judge Robot is collision or not

            :param context: Robot context

            :return:
        """
        pass

    def set_level(self, level):
        """
            Set Robot collision level

            :param level: Collision level

            :return:
        """
        if level not in range(1, 11):
            error_message = "'level' is out of range, must be in the range of 1-10"
            raise ParamError(XIMAGING_ERROR_COLLISION_ILLPARAM, error_message)

        self.level = level

    def identify(self, commander):
        """
            Identify module

            :param commander: Robot commander

            :return:
        """
        pass

    def recover(self):
        """
            Recover form collision state

            :return:
        """
        pass
