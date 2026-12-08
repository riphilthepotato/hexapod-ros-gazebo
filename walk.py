#!/usr/bin/env python3
"""Tripod gait.  python3 walk.py        -> walk forward
                 python3 walk.py stand  -> just stand"""
import math, sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64

L_COXA, L_FEMUR, L_TIBIA, FEMUR_Z = 0.0166, 0.055, 0.0756, 0.011
LEG_YAW = {'lf': 30, 'lm': 90, 'lr': 150, 'rf': -30, 'rm': -90, 'rr': -150}
TRIPOD_A = ('lf', 'rm', 'lr')
REACH, HEIGHT = 0.069, -0.050      # neutral foot position
STRIDE, LIFT, PERIOD = 0.030, 0.018, 1.0


def ik(x, y, z):
    yaw = math.atan2(y, x)
    a, b = math.hypot(x, y) - L_COXA, z - FEMUR_Z
    d = math.hypot(a, b)
    c = (L_FEMUR**2 + d**2 - L_TIBIA**2) / (2 * L_FEMUR * d)
    alpha = math.atan2(b, a) + math.acos(max(-1.0, min(1.0, c)))
    beta = math.atan2(b - L_FEMUR * math.sin(alpha), a - L_FEMUR * math.cos(alpha))
    return yaw, -alpha, -beta - math.pi / 2 + alpha


def foot(leg, phase, stride):
    if leg not in TRIPOD_A:
        phase = (phase + 0.5) % 1.0
    if phase < 0.5:                      # on the ground, pushing back
        dx, dz = stride * (0.5 - 2 * phase), 0.0
    else:                                # in the air, swinging forward
        s = (phase - 0.5) * 2
        dx, dz = -stride / 2 * math.cos(math.pi * s), LIFT * math.sin(math.pi * s) * (stride > 0)
    th = math.radians(LEG_YAW[leg])
    return REACH + dx * math.cos(th), -dx * math.sin(th), HEIGHT + dz


class Walker(Node):
    def __init__(self, walking):
        super().__init__('hexapod_walker')
        self.walking, self.t = walking, 0.0
        self.pubs = {(l, p): self.create_publisher(Float64, f'/hex/{l}_{p}_joint', 10)
                     for l in LEG_YAW for p in ('coxa', 'femur', 'tibia')}
        self.create_timer(0.02, self.step)

    def step(self):
        self.t += 0.02
        stride = STRIDE if self.walking and self.t > 3.0 else 0.0
        for leg in LEG_YAW:
            q = ik(*foot(leg, (self.t / PERIOD) % 1.0, stride))
            for part, value in zip(('coxa', 'femur', 'tibia'), q):
                self.pubs[leg, part].publish(Float64(data=value))


if __name__ == '__main__':
    rclpy.init()
    try:
        rclpy.spin(Walker('stand' not in sys.argv))
    except KeyboardInterrupt:
        pass
