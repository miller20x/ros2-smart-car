#!/usr/bin/env python3
"""Pure-math quaternion and angle utilities (zero external kinematics dependency)."""

import math


def quat_to_angle(quat) -> float:
    """Convert a geometry_msgs Quaternion to yaw angle in radians."""
    siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y)
    cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle: float) -> float:
    """Normalize angle in radians to [-pi, pi]."""
    res = angle
    while res > math.pi:
        res -= 2.0 * math.pi
    while res < -math.pi:
        res += 2.0 * math.pi
    return res
