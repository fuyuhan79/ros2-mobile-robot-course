"""Local quaternion helpers (tf_transformations is not installed)."""

import math


def euler_from_quaternion(quaternion):
    """Return roll, pitch, yaw (radians) from [x, y, z, w]."""
    x, y, z, w = quaternion
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = max(-1.0, min(1.0, t2))
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)
    return roll, pitch, yaw


def quaternion_from_euler(roll, pitch, yaw):
    """Return [x, y, z, w] from roll/pitch/yaw (radians)."""
    ai, aj, ak = roll / 2.0, pitch / 2.0, yaw / 2.0
    ci, si = math.cos(ai), math.sin(ai)
    cj, sj = math.cos(aj), math.sin(aj)
    ck, sk = math.cos(ak), math.sin(ak)
    cc, cs = ci * ck, ci * sk
    sc, ss = si * ck, si * sk
    return [cj * sc - sj * cs, cj * ss + sj * cc,
            cj * cs - sj * sc, cj * cc + sj * ss]
