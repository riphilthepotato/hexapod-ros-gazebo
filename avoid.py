#!/usr/bin/env python3
"""Wander around the rooms world and avoid obstacles (no keyboard).

    Window 1:  bash start_avoid.sh      (Gazebo with rooms + the pose bridge)
    Window 2:  python3 avoid.py         (keyboard window must be CLOSED)

The robot can't turn, so it only has 4 moves: forward / back / left / right.
It walks one way until something is close, then picks the most open way and goes again.

How it "sees": Gazebo tells us where the robot is, and a virtual range sensor measures
distance to the walls and objects listed in world_rooms.sdf (like 4 ultrasonic sensors).
On the real robot you swap this for real sensors, the planner stays the same.
"""
import math, os, random, time
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.realpath(__file__))
WORLD = os.path.join(HERE, 'world_rooms.sdf')

# ------------------- settings you can edit -------------------
STEP_TIME  = 0.7    # seconds per step cycle (smaller = faster)
STOP_DIST  = 0.45   # something this close ahead (m, from robot centre) = pick a new way
CLEAR_DIST = 0.60   # a new way must have at least this much free space (m)
SIDE_MIN   = 0.22   # only START walking a way if walls beside the robot are at least this far (m)
SIDE_HARD  = 0.17   # while walking, stop if a wall gets closer than this beside the robot (m)
STUCK_TIME = 8.0    # seconds. If we moved less than STUCK_MOVE in this time, pick a new way
STUCK_MOVE = 0.10   # metres
MAX_LEG_TIME = 60.0 # change way after this long even if it is still free
HOLD_TIME = 1.5     # seconds to keep a new way before it may be changed again (stops flip-flopping)
MIN_HEIGHT = 0.03   # things lower than this (the 2 cm step, floors) are walked over
SEED = None         # a number makes the wandering repeatable
# --------------------------------------------------------------

HEAD = {'forward': (1.0, 0.0), 'back': (-1.0, 0.0), 'left': (0.0, 1.0), 'right': (0.0, -1.0)}
BEARING = {'forward': 0, 'left': 90, 'back': 180, 'right': -90}
OPPOSITE = {'forward': 'back', 'back': 'forward', 'left': 'right', 'right': 'left'}
SIDES = {'forward': ('left', 'right'), 'back': ('left', 'right'),
         'left': ('forward', 'back'), 'right': ('forward', 'back')}
FAN = (-15, 0, 15)  # degrees either side, so a thin pillar is not missed
MAX_RANGE = 5.0


# ---------------------- reading the world file ----------------------
def pose_of(elem):
    p = elem.find('pose')
    if p is None or not p.text:
        return 0.0, 0.0, 0.0, 0.0
    v = [float(t) for t in p.text.split()]
    while len(v) < 6:
        v.append(0.0)
    return v[0], v[1], v[2], v[5]          # x, y, z, yaw


def walk(elem, px, py, pz, pyaw, out):
    for child in elem:
        if child.tag not in ('world', 'model', 'link', 'collision'):
            continue
        x, y, z, yaw = pose_of(child)
        c, s = math.cos(pyaw), math.sin(pyaw)
        gx, gy, gz, gyaw = px + c * x - s * y, py + s * x + c * y, pz + z, pyaw + yaw
        if child.tag == 'collision':
            add_collision(child, gx, gy, gz, gyaw, out)
        else:
            walk(child, gx, gy, gz, gyaw, out)


def add_collision(col, x, y, z, yaw, out):
    geo = col.find('geometry')
    if geo is None:
        return
    box, cyl = geo.find('box'), geo.find('cylinder')
    if box is not None:
        sx, sy, sz = [float(t) for t in box.find('size').text.split()]
        if abs(math.sin(yaw)) > 0.7:       # turned 90 degrees: swap the sides
            sx, sy = sy, sx
        if z + sz / 2 >= MIN_HEIGHT:
            out.append(('box', x - sx / 2, x + sx / 2, y - sy / 2, y + sy / 2))
    elif cyl is not None:
        r, h = float(cyl.find('radius').text), float(cyl.find('length').text)
        if z + h / 2 >= MIN_HEIGHT:
            out.append(('cyl', x, y, r))


def load_obstacles(path=WORLD):
    out = []
    walk(ET.parse(path).getroot(), 0.0, 0.0, 0.0, 0.0, out)
    return out


def world_name(path=WORLD):
    return ET.parse(path).getroot().find('world').get('name')


# ---------------------- the virtual range sensor ----------------------
def ray_box(ox, oy, dx, dy, b):
    t0, t1 = 0.0, MAX_RANGE
    for o, d, lo, hi in ((ox, dx, b[1], b[2]), (oy, dy, b[3], b[4])):
        if abs(d) < 1e-9:
            if o < lo or o > hi:
                return MAX_RANGE
        else:
            a, c = (lo - o) / d, (hi - o) / d
            t0, t1 = max(t0, min(a, c)), min(t1, max(a, c))
    return t0 if t0 <= t1 else MAX_RANGE


def ray_cyl(ox, oy, dx, dy, c):
    fx, fy = ox - c[1], oy - c[2]
    b = fx * dx + fy * dy
    disc = b * b - (fx * fx + fy * fy - c[3] * c[3])
    if disc < 0:
        return MAX_RANGE
    t = -b - math.sqrt(disc)
    return t if 0 <= t <= MAX_RANGE else MAX_RANGE


def ray(obstacles, x, y, angle):
    dx, dy = math.cos(angle), math.sin(angle)
    best = MAX_RANGE
    for o in obstacles:
        t = ray_box(x, y, dx, dy, o) if o[0] == 'box' else ray_cyl(x, y, dx, dy, o)
        best = min(best, t)
    return best


# ---------------------- the decision logic (no ROS) ----------------------
class Planner:
    def __init__(self, obstacles):
        self.obs = obstacles
        self.mode = 'forward'
        self.since = 0.0
        self.rng = random.Random(SEED)
        self.check_pos, self.check_time = None, 0.0
        self.hold = 0.0                    # after a change, wait before changing again

    def free(self, direction, x, y, yaw):
        """Free distance in a direction (narrow fan)."""
        angle = yaw + math.radians(BEARING[direction])
        best = MAX_RANGE
        for f in FAN:
            best = min(best, ray(self.obs, x, y, angle + math.radians(f)))
        return best

    def side_ok(self, direction, x, y, yaw, limit=SIDE_MIN):
        for side in SIDES[direction]:
            if self.free(side, x, y, yaw) < limit:
                return False
        return True

    def pick(self, x, y, yaw, avoid):
        dist = {}
        for d in BEARING:
            dist[d] = self.free(d, x, y, yaw)
        options = []
        for d in BEARING:
            if d != avoid and dist[d] > CLEAR_DIST and self.side_ok(d, x, y, yaw):
                options.append(d)
        no_u_turn = [d for d in options if d != OPPOSITE[self.mode]]
        if no_u_turn:
            return self.rng.choice(no_u_turn)
        if options:
            return self.rng.choice(options)
        best, best_d = None, -1.0          # boxed in: take the most open way
        for d in BEARING:
            if d != avoid and dist[d] > best_d:
                best, best_d = d, dist[d]
        return best

    def decide(self, x, y, yaw, dt):
        self.since += dt
        self.hold = max(0.0, self.hold - dt)
        self.check_time += dt
        if self.check_pos is None:
            self.check_pos = (x, y)
        stuck = False
        if self.check_time >= STUCK_TIME:
            moved = math.hypot(x - self.check_pos[0], y - self.check_pos[1])
            stuck = moved < STUCK_MOVE
            self.check_pos, self.check_time = (x, y), 0.0
        m = self.mode
        blocked = self.free(m, x, y, yaw) < STOP_DIST or not self.side_ok(m, x, y, yaw, SIDE_HARD)
        if (blocked and self.hold <= 0) or stuck or self.since > MAX_LEG_TIME:
            self.mode = self.pick(x, y, yaw, m if (blocked or stuck) else None)
            self.since = 0.0
            self.hold = HOLD_TIME
        return self.mode


# ---------------------- the ROS part ----------------------
def run():
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64
    from tf2_msgs.msg import TFMessage
    from teleop import Gait, PARTS
    from walk import LEG_YAW

    class AvoidNode(Node):
        def __init__(self):
            super().__init__('hexapod_avoid')
            self.planner = Planner(load_obstacles())
            self.get_logger().info('loaded ' + str(len(self.planner.obs)) + ' obstacles from world_rooms.sdf')
            self.gait = Gait()
            self.gait.period = STEP_TIME
            self.pose = None
            self.names_seen = set()
            self.start = time.monotonic()
            self.last = self.start
            self.warned = False
            self.pubs = {(l, p): self.create_publisher(Float64, '/hex/' + l + '_' + p + '_joint', 10)
                         for l in LEG_YAW for p in PARTS}
            topic = '/world/' + world_name() + '/dynamic_pose/info'
            self.create_subscription(TFMessage, topic, self.on_pose, 10)
            self.create_timer(0.02, self.tick)

        def on_pose(self, msg):
            if not msg.transforms:
                return
            chosen = msg.transforms[0]          # names come through empty here: the robot is the first entry
            for t in msg.transforms:
                self.names_seen.add(t.child_frame_id)
                if t.child_frame_id == 'hexapod':
                    chosen = t
            q = chosen.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            first = self.pose is None
            self.pose = (chosen.transform.translation.x, chosen.transform.translation.y, yaw)
            if first:
                self.get_logger().info('pose entries: ' + str(len(msg.transforms)) + ', using the first one at ('
                                       + '%.2f, %.2f' % (self.pose[0], self.pose[1]) + ') yaw %.2f' % yaw)

        def tick(self):
            now = time.monotonic()
            dt, self.last = min(now - self.last, 0.1), now
            if self.pose is None:
                self.gait.on = False
                if now - self.start > 5.0 and not self.warned:
                    self.warned = True
                    self.get_logger().warn('no robot pose yet. Names seen: ' + str(sorted(self.names_seen)[:10]))
            else:
                x, y, yaw = self.pose
                old = self.planner.mode
                mode = self.planner.decide(x, y, yaw, dt)
                self.gait.heading, self.gait.on = HEAD[mode], True
                if mode != old:
                    self.get_logger().info(old + ' -> ' + mode + ' at (' + '%.2f, %.2f' % (x, y) + ')')
            for leg, angles in self.gait.step(dt).items():
                for part, value in zip(PARTS, angles):
                    self.pubs[leg, part].publish(Float64(data=value))

    rclpy.init()
    node = AvoidNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    run()
