# -*- coding: utf-8 -*-
# Thirdparty
import math
import numpy

# Location
from .defines import *


# /********************************************************************************************************************/
# /**********************************************      ITeaching      *************************************************/
# /********************************************************************************************************************/
class ITeaching(object):
    def __init__(self, arguments):
        self.arguments = arguments

        self.initial = False
        self.identifying = False
        self.catching = False

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    # Virtual function
    def judge(self, context):
        """
            Judge Robot teaching variables

            :param context: Robot context

            :return:
        """
        pass

    def identify(self, commander):
        """
            Identify module

            :param commander: Robot commander

            :return:
        """
        pass
