"""robot_mask.py - which LiDAR points are the robot itself.

The LiDAR scan plane (0.35 m) passes through some of the robot's own parts: the
0.40 m posts at the jaw tips, the fingers (0.25 - 0.40 m, in every position: folded
they lie along the jaws), the folded scoop tray (up to 0.485 m) and a held object
(the large sphere or the cylinder). Mapped as obstacles, they boxed the robot in.

Used by the mission (its obstacle map and close-range safety checks).
"""
import math

import numpy as np

LIDAR_X = -0.08                       # LiDAR ahead of base_footprint
JAW_PIVOT = (0.10, 0.185)             # jaw pivots (x, |y|) from base_footprint
JAW_LEN, FINGER_LEN = 0.44, 0.35
HELD = {'large_sphere': (0.41, 0.35), 'small_sphere': (0.23, 0.15),
        'cylinder': (0.23, 0.15)}     # held object: (x ahead, mask radius)


def robot_mask(pts, joints, held=None):
    """pts: N x 2 LiDAR points in the LiDAR frame. joints: {joint name: angle}.
    held: name of the object being carried, or None. Returns a bool mask, True where
    the point is part of the robot (or what it carries)."""
    x = pts[:, 0] + LIDAR_X
    y = pts[:, 1]
    robot = (x > -0.42) & (x < 0.17) & (np.abs(y) < 0.27)          # body, folded tray
    for side in (1, -1):
        q = joints.get('left_arm_joint' if side > 0 else 'right_arm_joint')
        if q is None:
            continue
        a = math.pi - q                                            # outward angle
        tx = JAW_PIVOT[0] + JAW_LEN * math.cos(a)
        ty = side * JAW_PIVOT[1] + side * JAW_LEN * math.sin(a)
        robot |= (x - tx) ** 2 + (y - ty) ** 2 < 0.07 ** 2          # tip post
        f = joints.get('left_finger_joint' if side > 0 else 'right_finger_joint', 0.0)
        fa = a - (math.pi - f)                                     # finger direction
        fx, fy = math.cos(fa), side * math.sin(fa)
        rel_x, rel_y = x - tx, y - ty
        along = np.clip(rel_x * fx + rel_y * fy, 0, FINGER_LEN)
        robot |= (rel_x - along * fx) ** 2 + (rel_y - along * fy) ** 2 < 0.07 ** 2
    if held in HELD:
        hx, hr = HELD[held]
        robot |= (x - hx) ** 2 + y ** 2 < hr ** 2
    return robot
