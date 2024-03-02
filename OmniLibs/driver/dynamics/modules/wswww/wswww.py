# -*- coding: utf-8 -*-
# Thirdparty
import platform
import math
import numpy
import roboticstoolbox as rtb

# Location
from ..defines import *
from ..idynamics import IDynamics

# Utils
from OmniLibs.utils.error import *
from OmniLibs.utils.unit import *

sysstr = platform.system()
if sysstr == 'Windows':
    import matplotlib
    matplotlib.use('TkAgg')


# /********************************************************************************************************************/
# /*****************************************      WSWWW module dynamics      ******************************************/
# /********************************************************************************************************************/
class WSWWW(IDynamics):
    def __init__(self, joint_size, dyn_table):
        IDynamics.__init__(self, joint_size, dyn_table)
        # Load dynamics with roboticstoolbox
        links = []
        for i in range(self.joint_size):
            alpha = math.radians(self.dyn_table["link%s" % str(i + 1)]["alpha"])
            a = self.dyn_table["link%s" % str(i + 1)]["a"] / 1000
            d = self.dyn_table["link%s" % str(i + 1)]["d"] / 1000
            theta = math.radians(self.dyn_table["link%s" % str(i + 1)]["theta"])
            jtype = str(self.dyn_table["joint%s" % str(i + 1)]["type"]).upper()
            flip = bool(self.dyn_table["joint%s" % str(i + 1)]["flip"])
            m = self.dyn_table["joint%s" % str(i + 1)]["m"]
            COM = self.dyn_table["joint%s" % str(i + 1)]["com"]
            I = self.dyn_table["joint%s" % str(i + 1)]["i"]
            Jm = self.dyn_table["joint%s" % str(i + 1)]["jm"]
            B = self.dyn_table["joint%s" % str(i + 1)]["b"]
            Tc = self.dyn_table["joint%s" % str(i + 1)]["tc"]
            G = self.dyn_table["joint%s" % str(i + 1)]["g"]
            if jtype == PRISMATIC:
                upper = self.dyn_table["joint%s" % str(i + 1)]["upper"] / 1000
                lower = self.dyn_table["joint%s" % str(i + 1)]["lower"] / 1000
                offset = self.dyn_table["joint%s" % str(i + 1)]["offset"] / 1000
                sigma = 1
                qlim = [upper, lower]
                links.append(rtb.DHLink(alpha=alpha, a=a, theta=theta, offset=(d + offset), flip=flip,
                                        qlim=qlim, sigma=sigma, mdh=True,
                                        m=m, r=COM, I=numpy.array(I), Jm=Jm, B=B, Tc=Tc, G=G))
            else:
                sigma = 0
                upper = math.radians(self.dyn_table["joint%s" % str(i + 1)]["upper"])
                lower = math.radians(self.dyn_table["joint%s" % str(i + 1)]["lower"])
                offset = math.radians(self.dyn_table["joint%s" % str(i + 1)]["offset"])
                qlim = [upper, lower]
                links.append(rtb.DHLink(d=d, alpha=alpha, a=a, offset=(theta + offset), flip=flip,
                                        qlim=qlim, sigma=sigma, mdh=True,
                                        m=m, r=COM, I=numpy.array(I), Jm=Jm, B=B, Tc=Tc, G=G))
        self.robot = rtb.DHRobot(links, gravity=GRAVITY)

    # ///////////////////////////////////////////////////////////
    # Main function declarations
    # ///////////////////////////////////////////////////////////
    def rne(self, joints, velocity, acceleration):
        """
            Inverse dynamics

            :param joints: Joint angles.
            :param velocity: Joint velocity.
            :param acceleration: Joint acceleration.

            :return: Joint torque
        """
        p = []
        v = []
        a = []
        for i in range(self.joint_size):
            jtype = str(self.dyn_table["joint%s" % str(i + 1)]["type"]).upper()
            if jtype == PRISMATIC:
                p.append(joints[i] / 1000)
                v.append(velocity[i] / 1000)
                a.append(acceleration[i] / 1000)
            else:
                p.append(math.radians(joints[i]))
                v.append(math.radians(velocity[i]))
                a.append(math.radians(acceleration[i]))
        rne = self.robot.rne(p, v, a)
        return rne.tolist()
