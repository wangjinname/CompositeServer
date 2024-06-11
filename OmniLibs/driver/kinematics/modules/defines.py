# -*- coding: utf-8 -*-
# Hand type defined
KINEMATIC_HANDTYPE_FREE = 0
KINEMATIC_HANDTYPE_LEFT = 1
KINEMATIC_HANDTYPE_RIGHT = 2

# Joint types
REVOLUTE = "REVOLUTE"  # 沿轴旋转的铰链关节，即转动关节，具有由上限和下限指定的有限范围。
CONTINUOUS = "CONTINUOUS"  # 绕轴旋转的连续铰链关节，即转动关节，没有上限和下限。
PRISMATIC = "PRISMATIC"  # 沿轴滑动的滑动关节，即平动关节，具有由上限和下限指定的有限范围。
FIXED = "FIXED"  # 这不是真正的关节，因为它不能移动。即固定关节，所有自由度都被锁定。
# FLOATING = "FLOATING"  # 浮动关节，此关节允许所有6个自由度的运动。
# PLANAR = "PLANAR"  # 平面关节，该关节允许在垂直于轴线的平面内运动。

# Max joint distance
MAX_DISTANCE = 0xFFFF

# Minimum accuracy
EPS = 0.0000001

# Coordinate Type
COOR_BASE = 0
COOR_TOOL = 1

# Edge direction
X_FORWARD = 'x+'
X_REVERSE = 'x-'
Y_FORWARD = 'y+'
Y_REVERSE = 'y-'
Z_FORWARD = 'z+'
Z_REVERSE = 'z-'
RX_FORWARD = 'rx+'
RX_REVERSE = 'rx-'
RY_FORWARD = 'ry+'
RY_REVERSE = 'ry-'
RZ_FORWARD = 'rz+'
RZ_REVERSE = 'rz-'
