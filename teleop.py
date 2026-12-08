#!/usr/bin/env python3
"""Keyboard control for the hexapod (run in a real terminal, while Gazebo is running).

    W / Up arrow      walk forward
    S / Down arrow    walk backward
    A / Left arrow    sidestep left
    D / Right arrow   sidestep right
    SPACE             ON / OFF switch  (OFF = robot stands still)
    + / -             faster / slower
    Q                 quit

Press a direction key once: the robot keeps walking that way until you press another
direction key or switch OFF.  (A terminal cannot see when a key is released.)
"""
import math, os, select, sys, termios, time, tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64
from walk import ik, LEG_YAW, TRIPOD_A, REACH     # leg geometry + inverse kinematics

# ------------------- settings you can edit -------------------
STRIDE = 0.030     # step length in metres
LIFT   = 0.018     # how high a foot lifts, metres
PERIOD = 1.0       # seconds per full step cycle (smaller = faster)
HEIGHT = -0.050    # body height: more negative = taller stance
ACCEL  = 3.0       # how quickly it speeds up / slows down (1/second)
# --------------------------------------------------------------

DIRECTIONS = {'w': (1.0, 0.0), 's': (-1.0, 0.0), 'a': (0.0, 1.0), 'd': (0.0, -1.0)}  # (forward, left)
ARROWS = {'A': 'w', 'B': 's', 'C': 'd', 'D': 'a'}
PARTS = ('coxa', 'femur', 'tibia')


def parse_keys(data):
    """Turn raw terminal text into a list of key names (arrow keys become w/a/s/d)."""
    keys, i = [], 0
    while i < len(data):
        if data[i] == '\x1b' and data[i + 1:i + 2] == '[' and data[i + 2:i + 3] in ARROWS:
            keys.append(ARROWS[data[i + 2]]); i += 3
        else:
            keys.append(data[i].lower()); i += 1
    return keys


def foot_target(leg, phase, vx, vy, period_lift_scale):
    """Foot position (leg frame) for one leg. (vx, vy) = body velocity, forward / left, each -1..1."""
    if leg not in TRIPOD_A:
        phase = (phase + 0.5) % 1.0
    if phase < 0.5:                                   # foot on the ground, pushing back
        k, lift = 0.5 - 2 * phase, 0.0
    else:                                             # foot in the air, swinging forward
        s = (phase - 0.5) * 2
        k, lift = -0.5 * math.cos(math.pi * s), LIFT * math.sin(math.pi * s)
    bx, by = STRIDE * k * vx, STRIDE * k * vy         # foot shift in the BODY frame
    th = math.radians(LEG_YAW[leg])
    x = REACH + bx * math.cos(th) + by * math.sin(th)  # rotate into this leg's frame
    y = -bx * math.sin(th) + by * math.cos(th)
    return x, y, HEIGHT + lift * period_lift_scale


class Gait:
    """All the control logic, no ROS in here (so it can be tested on its own)."""
    def __init__(self):
        self.on, self.heading = False, (1.0, 0.0)
        self.vx = self.vy = 0.0
        self.phase = 0.0
        self.period = PERIOD

    def key(self, k):
        if k in DIRECTIONS:
            self.heading = DIRECTIONS[k]
        elif k == ' ':
            self.on = not self.on
        elif k == '+':
            self.period = max(0.4, self.period - 0.1)
        elif k == '-':
            self.period = min(3.0, self.period + 0.1)

    def step(self, dt):
        tx, ty = self.heading if self.on else (0.0, 0.0)
        m = ACCEL * dt
        self.vx += max(-m, min(m, tx - self.vx))
        self.vy += max(-m, min(m, ty - self.vy))
        self.phase = (self.phase + dt / self.period) % 1.0
        speed = min(1.0, math.hypot(self.vx, self.vy))
        return {leg: ik(*foot_target(leg, self.phase, self.vx, self.vy, speed)) for leg in LEG_YAW}

    def status(self):
        name = {(1.0, 0.0): 'FORWARD', (-1.0, 0.0): 'BACKWARD', (0.0, 1.0): 'LEFT', (0.0, -1.0): 'RIGHT'}[self.heading]
        return f"{'ON ' if self.on else 'OFF'} | direction: {name:<8} | step time: {self.period:.1f}s"


class Teleop(Node):
    def __init__(self):
        super().__init__('hexapod_teleop')
        self.gait, self.last = Gait(), time.monotonic()
        self.pubs = {(l, p): self.create_publisher(Float64, f'/hex/{l}_{p}_joint', 10)
                     for l in LEG_YAW for p in PARTS}
        self.create_timer(0.02, self.tick)
        self.quit = False

    def tick(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            for k in parse_keys(os.read(sys.stdin.fileno(), 64).decode(errors='ignore')):
                if k == 'q':
                    self.quit = True
                self.gait.key(k)
        now = time.monotonic()
        dt, self.last = min(now - self.last, 0.1), now
        for leg, angles in self.gait.step(dt).items():
            for part, value in zip(PARTS, angles):
                self.pubs[leg, part].publish(Float64(data=value))
        print('\r' + self.gait.status() + '   ', end='', flush=True)


def main():
    if not sys.stdin.isatty():
        sys.exit('Run this in a normal terminal window (not piped).')
    print(__doc__)
    old = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = Teleop()
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok() and not node.quit:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        print('\nbye')
        rclpy.shutdown()


if __name__ == '__main__':
    main()
