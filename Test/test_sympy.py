# -*- coding: utf-8 -*-
import platform
sysstr = platform.system()
if sysstr != 'Windows':
    from pytransform_vax_003486 import pyarmor_runtime
    pyarmor_runtime(suffix='_vax_003486')

# from sympy.matrices import Matrix
# import sympy
#
# CTheta0 = sympy.symbols('CTheta0')
# STheta0 = sympy.symbols('STheta0')
# CAlpha0 = sympy.symbols('CAlpha0')
# SAlpha0 = sympy.symbols('SAlpha0')
# d0 = sympy.symbols('d0')
# a0 = sympy.symbols('a0')
#
# CTheta1 = sympy.symbols('CTheta1')
# STheta1 = sympy.symbols('STheta1')
# CAlpha1 = sympy.symbols('CAlpha1')
# SAlpha1 = sympy.symbols('SAlpha1')
# d1 = sympy.symbols('d1')
# a1 = sympy.symbols('a1')
#
# CTheta2 = sympy.symbols('CTheta2')
# STheta2 = sympy.symbols('STheta2')
# CAlpha2 = sympy.symbols('CAlpha2')
# SAlpha2 = sympy.symbols('SAlpha2')
# d2 = sympy.symbols('d2')
# a2 = sympy.symbols('a2')
#
# CTheta3 = sympy.symbols('CTheta3')
# STheta3 = sympy.symbols('STheta3')
# CAlpha3 = sympy.symbols('CAlpha3')
# SAlpha3 = sympy.symbols('SAlpha3')
# d3 = sympy.symbols('d3')
# a3 = sympy.symbols('a3')
#
# T0 = Matrix([[0, -1, 0, a0],
#              [1, 0, 0, 0],
#              [0, 0, 1, d0],
#              [0, 0, 0, 1]])
#
# T1 = Matrix([[0, -1, 0, a1],
#              [0, 0, -1, -d1],
#              [1, 0, 0, 0],
#              [0, 0, 0, 1]])
#
# T2 = Matrix([[0, -1, 0, a2],
#              [0, 0, -1, -d2],
#              [1, 0, 0, 0],
#              [0, 0, 0, 1]])
#
# T3 = Matrix([[1, 0, 0, a3],
#              [0, 0, -1, -d3],
#              [0, 1, 0, 0],
#              [0, 0, 0, 1]])
#
# TAll = T0 * T1 * T2 * T3
#
# print("************************************************")
# sympy.print_python(TAll[0, 3])
# print("************************************************")
# sympy.print_python(TAll[1, 3])
# print("************************************************")
# sympy.print_python(TAll[2, 3])
# print("************************************************")
# sympy.print_python(TAll[3, 3])
# print("************************************************")

position = -1 * 32766

print(position % 32767 - 32767)
