"""mission.py - autonomous delivery of the three objects into the loading bay.

Uses only the robot's own sensors (no ground-truth positions). It works in its own
MAP frame: wheel odometry corrected with the bay as a LANDMARK. The bay never moves,
and the LiDAR fit puts it to ~1 cm, so whenever the robot sees it, any difference
from where it is remembered is the robot's own drift, and the correction is updated.
(slam_toolbox was tried and made it worse in this symmetric arena with objects being
moved: up to 1.1 m out, against 0.1-0.3 m for odometry - and it slowed the sim.)

  * the bay          from bay_detector (LiDAR) and strip_detector (camera), in odom
  * the objects      from object_detector (camera), in odom
  * obstacles        from its own LiDAR map (nav_map.py), built while driving

The mission, one object at a time (large sphere first: it ends up against the back
wall of the bay, and the two small objects are then set down in front of it, one
each side):

  1. LOOK      turn on the spot to see the bay and the objects; explore if needed
  2. GO        plan a path to a point 1.2 m short of the object (1.0 or 0.85 m for
               the small objects if no side is clear), facing it
  3. PREPARE   gripper set for the object:
                 large sphere: scoop tray down, jaws 'large', fingers 'open'
                 small sphere / cylinder: scoop tray up, jaws 'wide'
  4. APPROACH  drive straight at it, steering on the camera, and stop just short of
               it (it must not be bumped: a sphere rolls away)
  5. GRASP     large: fingers 'hook' (sweep it onto the tray, centre it, hold);
               small: jaws 'close' then 'grip'. Then lift 'carry' and check the
               camera sees it held; if not, let go, back off and try again (4 tries).
               A failed approach (object not where expected, or something in the
               way) forgets the stale position, looks round, and tries another side
  6. CARRY     plan a path to a point 1.3 m in front of the bay opening, on its axis
               (offset to one side for the small objects), and face into the bay
  7. DROP      Every object must be left AT REST: in the simulation a rolling sphere
               never stops (no rolling resistance), and one that bounced off the back
               wall crept out of the bay again at 2 mm/s. Objects placed at rest stay.
               large: at the line-up point, lower it and open the fingers, reverse
                 slowly (it rolls gently off the tray), fold the jaws and the tray (a
                 narrow robot with a flat pusher), push it slowly and stop 4 cm short
                 of the back wall: it rolls on at 2 cm/s and stops there. (Pressed
                 against the wall, it sprang off and crept out.) Back away slowly
               small: drive in until it is 0.25 m past the opening, lower, open the
                 jaws slowly ('straight'), reverse out
  8. next object; DONE when all three are delivered

Subscribes  /odom /scan /joint_states /objects/<name> /bay/opening
            /bay_strip/pose
            /bay_strip/length /arm_state /lift_state /scoop_state /finger_state
Publishes   /cmd_vel /arm_mode /lift_mode /scoop_mode /finger_mode
            /mission/state (std_msgs/String)  current step, latched
            /mission/path  (nav_msgs/Path)    the planned path, for RViz
            /mission/map   (nav_msgs/OccupancyGrid)  the LiDAR map, for RViz (map frame)
            /mission/pose  (geometry_msgs/PoseStamped) the robot's corrected pose (map)

Parameters
    order (string, default "large_sphere,small_sphere,cylinder")  which objects, in
                  which order (comma-separated)
"""
import math
import threading
import time

import numpy as np

from pde4430_bay_robot.nav_map import GridMap, path_blocked, plan
from pde4430_bay_robot.odom_history import compose
from pde4430_bay_robot.robot_mask import LIDAR_X, robot_mask

# ---- object geometry (assessment_bay brief) and how the robot handles them ----
OBJ = {
    #               radius  stop_at: object centre ahead of the robot centre when the
    #                       approach stops   held_at: where it sits once held
    'large_sphere': dict(r=0.30, stop_at=0.66, held_at=0.41),
    # small objects: stop 4 cm further out than the trials (which knew exactly where
    # the object was): the camera estimate is a few cm out, and touching the small
    # sphere sends it rolling; closing the jaws pulls it back in
    'small_sphere': dict(r=0.10, stop_at=0.28, held_at=0.23),
    'cylinder':     dict(r=0.10, stop_at=0.28, held_at=0.23),
}
# where each object is set down: lateral offset from the bay axis (left +), and how
# far past the opening its centre goes (large: released at the opening, rolls in)
DROP = {'large_sphere': (0.0, None), 'small_sphere': (0.25, 0.25),
        'cylinder': (-0.25, 0.25)}
BAY_DEPTH = 1.2                       # opening to back wall (brief)
PUSHER_X = 0.135                      # folded scoop tray face, ahead of the robot centre
PRE_GRASP = 1.2                       # m from the object to start the final approach
PRE_BAY = 1.3                         # m in front of the opening to line up
# planning radius of the robot by what it is doing (obstacles grown by this much)
# travel: jaws straight (tips 0.57 m out) and the tray down (0.62 m ahead). Planned
# at 0.50, the robot leaving the bay cut the corner of its wall, the tray caught it
# while turning, the wheels spun and odometry lost 110 deg (the cylinder then never
# showed up where expected). If no path, go_to retries at 0.75 x the radius.
RADIUS = {'travel': 0.62, 'carry_small': 0.45, 'carry_large': 0.62}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Mission:
    """The ROS side is in main(); this class holds state and the mission logic."""

    def __init__(self, node):
        self.node = node
        self.lock = threading.Lock()
        self.pose = None                         # (x, y, yaw) in map
        self.map_odom = (0.0, 0.0, 0.0)          # odom -> map correction (bay landmark)
        self.bay_fixes = 0                       # close LiDAR fits used to refine the bay
        self.anchor_votes = []                   # strip sightings far from the bay
        self.odom_t = None
        self.scan = None
        self.joints = {}
        self.states = {}                         # arm_state, lift_state, ...
        self.objects = {}                        # name -> dict(x, y, dist, t)
        self.bay = None                          # dict(x, y, yaw, t, src)
        self.delivered = set()
        self.grid = GridMap()
        self.path = []
        self._held = None                        # name of the object being carried
        self.stop_flag = False
        self.bay_votes = []

    @property
    def held(self):
        return self._held

    @held.setter
    def held(self, name):
        self._held = name

    # ================================================================ sensor input
    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with self.lock:
            self.pose = compose(self.map_odom, (p.x, p.y, 2 * math.atan2(q.z, q.w)))
            self.odom_t = self.now()

    def to_map(self, x, y, yaw=0.0):
        """A pose the detectors gave in odom, in the map frame."""
        return compose(self.map_odom, (x, y, yaw))

    def on_joints(self, msg):
        with self.lock:
            self.joints.update(zip(msg.name, msg.position))

    def on_scan(self, msg):
        with self.lock:
            pose = self.pose
            self.scan = msg
        if pose is None:
            return
        x, y, yaw = pose
        sensor = (x + LIDAR_X * math.cos(yaw), y + LIDAR_X * math.sin(yaw), yaw)
        self.grid.add_scan(sensor, msg.ranges, msg.angle_min, msg.angle_increment,
                           msg.range_max, keep=self.not_robot)

    def on_object(self, name, msg):
        if name in self.delivered:
            return
        d = abs(msg.point.z)
        mx, my, _ = self.to_map(msg.point.x, msg.point.y)
        with self.lock:
            old = self.objects.get(name)
            t = self.now()
            # keep the nearest recent sighting: close ones are the most accurate
            if old is None or t - old['t'] > 2.0 or d <= old['dist'] + 0.3:
                self.objects[name] = dict(x=mx, y=my, dist=d, t=t, cut=msg.point.z < 0)

    def on_bay(self, msg, src):
        p0, q = msg.pose.position, msg.pose.orientation
        bx, by, yaw = self.to_map(p0.x, p0.y, 2 * math.atan2(q.z, q.w))

        class P:                                 # the opening, in the map frame
            x, y = bx, by
        p = P
        with self.lock:
            if src == 'strip' and self.strip_len < 0.85:
                return                           # only part of the strip in view
            if src == 'strip' and self.bay is not None and self.bay['src'] == 'lidar' \
                    and self.now() - self.bay['t'] < 5.0:
                return                           # a recent LiDAR fit is better
            t = self.now()
            if self.bay is not None and (math.hypot(p.x - self.bay['x'],
                                                    p.y - self.bay['y']) > 0.5
                                         or abs(wrap(yaw - self.bay['yaw'])) > 0.3):
                # far from where it is remembered. From the LiDAR: a false fit (they
                # happen). From the whole camera strip (never wrong): the ROBOT has
                # drifted further than the small corrections can follow (once 3.8 m
                # and 100 deg after its wheels slipped). Three consistent sightings
                # within 2 m / 60 deg: re-anchor the correction in one go.
                if src != 'strip' or self.strip_len < 0.9 or \
                        math.hypot(p.x - self.bay['x'], p.y - self.bay['y']) > 2.0 or \
                        abs(wrap(yaw - self.bay['yaw'])) > 1.05:
                    return
                det = (p0.x, p0.y, 2 * math.atan2(q.z, q.w))           # in odom
                self.anchor_votes = [v for v in self.anchor_votes if t - v[3] < 10.0 and
                                     math.hypot(det[0] - v[0], det[1] - v[1]) < 0.3] \
                    + [(det[0], det[1], det[2], t)]
                if len(self.anchor_votes) >= 3:
                    b = self.bay
                    d = (float(np.mean([v[0] for v in self.anchor_votes])),
                         float(np.mean([v[1] for v in self.anchor_votes])),
                         float(np.arctan2(np.mean([math.sin(v[2]) for v in self.anchor_votes]),
                                          np.mean([math.cos(v[2]) for v in self.anchor_votes]))))
                    c, s_ = math.cos(b['yaw'] - d[2]), math.sin(b['yaw'] - d[2])
                    self.map_odom = (b['x'] - (c * d[0] - s_ * d[1]),
                                     b['y'] - (s_ * d[0] + c * d[1]), wrap(b['yaw'] - d[2]))
                    self.anchor_votes = []
                    self.node.get_logger().warn('Large drift: re-anchored on the bay')
                return
            if self.bay is None and src != 'strip':
                return       # the LiDAR may refine the bay, not find it: from some spots
                             # (e.g. near the start pad) it made consistent false fits;
                             # the camera strip never has
            if self.bay is None:
                # new: only believe it once seen 3 times in the same place
                self.bay_votes = [v for v in self.bay_votes if t - v[3] < 15.0 and
                                  math.hypot(p.x - v[0], p.y - v[1]) < 0.3 and
                                  abs(wrap(yaw - v[2])) < 0.2] + [(p.x, p.y, yaw, t)]
                if len(self.bay_votes) >= 3:
                    xs, ys, yaws, _ = zip(*self.bay_votes)
                    self.bay = dict(x=float(np.mean(xs)), y=float(np.mean(ys)),
                                    yaw=float(np.arctan2(np.mean(np.sin(yaws)),
                                                         np.mean(np.cos(yaws)))),
                                    t=t, src=src)
                    self.bay_votes = []
                    self.node.get_logger().info(
                        f'Bay at ({self.bay["x"]:.2f}, {self.bay["y"]:.2f}) in odom, '
                        f'facing {math.degrees(self.bay["yaw"]):.0f} deg ({src})')
            elif src == 'lidar' and self.bay_fixes < 5 and \
                    math.hypot(p.x - self.pose[0], p.y - self.pose[1]) < 2.5:
                # the first few close LiDAR fits refine the bay itself (the first
                # estimate came from the camera strip, far away)
                b = self.bay
                b['x'] += 0.5 * (p.x - b['x'])
                b['y'] += 0.5 * (p.y - b['y'])
                b['yaw'] += 0.5 * wrap(yaw - b['yaw'])
                b['t'], b['src'] = t, src
                self.bay_fixes += 1
            elif src == 'lidar' or self.strip_len > 0.9:
                # then the bay is a fixed landmark: the difference is the robot's
                # drift. Move the odom -> map correction a part of the way so the
                # bay seen now lands where it is remembered.
                b = self.bay
                det = (p0.x, p0.y, 2 * math.atan2(q.z, q.w))       # seen, in odom
                c, s_ = math.cos(b['yaw'] - det[2]), math.sin(b['yaw'] - det[2])
                want = (b['x'] - (c * det[0] - s_ * det[1]),
                        b['y'] - (s_ * det[0] + c * det[1]), wrap(b['yaw'] - det[2]))
                k = 0.3
                mo = self.map_odom
                self.map_odom = (mo[0] + k * (want[0] - mo[0]),
                                 mo[1] + k * (want[1] - mo[1]),
                                 mo[2] + k * wrap(want[2] - mo[2]))
                b['t'] = t

    strip_len = 0.0

    def on_strip_len(self, msg):
        self.strip_len = msg.data

    # ================================================================ self-filter
    def not_robot(self, pts):
        """Mask of LiDAR points (LiDAR frame) that are NOT parts of the robot (see
        robot_mask.py): those must not be mapped as obstacles."""
        with self.lock:
            joints, held = dict(self.joints), self.held
        return ~robot_mask(pts, joints, held)

    # ================================================================ commands
    def cmd(self, v=0.0, w=0.0):
        self.node.cmd(v, w)

    def say(self, text):
        self.node.get_logger().info(text)
        self.node.publish_state(text)

    def sleep(self, sec):
        """Sleep `sec` seconds of simulation time."""
        end = self.now() + sec
        while self.now() < end and not self.stop_flag:
            time.sleep(0.02)

    def gripper(self, topic, value, state=None, timeout=40.0):
        """Send a gripper command and wait until its state topic reports it."""
        self.node.send(topic, value)
        want = state or value
        key = {'arm_mode': 'arm_state', 'lift_mode': 'lift_state',
               'scoop_mode': 'scoop_state', 'finger_mode': 'finger_state'}[topic]
        end = self.now() + timeout
        self.sleep(0.3)
        while self.now() < end and self.states.get(key) != want:
            time.sleep(0.05)
        ok = self.states.get(key) == want
        if not ok:
            self.node.get_logger().warn(f'{topic} {value}: state is still '
                                        f'"{self.states.get(key)}"')
        return ok

    def wait_pose(self):
        while self.pose is None and not self.stop_flag:
            time.sleep(0.05)
        return self.pose

    # ================================================================ motion
    def rotate_to(self, yaw, tol=math.radians(3), speed=0.6, timeout=30.0):
        end = self.now() + timeout
        while self.now() < end and not self.stop_flag:
            e = wrap(yaw - self.pose[2])
            if abs(e) < tol:
                break
            self.cmd(0.0, max(-speed, min(speed, 1.5 * e)) or 0.1 * math.copysign(1, e))
            time.sleep(0.05)
        self.cmd()
        self.sleep(0.4)

    def face(self, x, y, tol=math.radians(3)):
        px, py, _ = self.pose
        self.rotate_to(math.atan2(y - py, x - px), tol)

    def drive_dist(self, dist, speed=0.12, timeout=30.0):
        """Straight forwards (+) or backwards (-) by odometry."""
        x0, y0, _ = self.pose
        end = self.now() + timeout
        while self.now() < end and not self.stop_flag:
            if math.hypot(self.pose[0] - x0, self.pose[1] - y0) >= abs(dist):
                break
            if dist < 0 and self.rear_blocked():
                self.node.get_logger().warn('Something behind - stopped reversing')
                break
            self.cmd(math.copysign(speed, dist), 0.0)
            time.sleep(0.05)
        self.cmd()
        self.sleep(0.3)

    def go_to(self, gx, gy, radius, clear=None, avoid_objects=True, speed=0.22,
              tol=0.15, timeout=240.0, ignore=None, ignore_obj=None):
        """Plan a path on the LiDAR map and follow it (pure pursuit). Replans when
        something new blocks the path. Returns True when within tol of the goal.
        clear: circle the planner treats as free; ignore: circle the close-range
        safety stop ignores; ignore_obj: an object it ignores, at its LATEST estimate
        (the first, far sighting can be 30 cm out, and then the object itself stopped
        the robot short of it for minutes)."""
        end = self.now() + timeout
        path, last_check, blocked_since, no_path = None, 0.0, None, 0
        while self.now() < end and not self.stop_flag:
            x, y, yaw = self.pose
            if math.hypot(gx - x, gy - y) < tol:
                self.cmd()
                return True
            extra = self.camera_obstacles() if avoid_objects else []
            if path is None or (self.now() - last_check > 1.0 and
                                path_blocked(self.grid, path, radius, extra, clear)):
                self.cmd()
                path = plan(self.grid, (x, y), (gx, gy), radius, extra, clear)
                last_check = self.now()
                if path is None:
                    # boxed in by the grown obstacles: try a smaller margin
                    path = plan(self.grid, (x, y), (gx, gy), radius * 0.75, extra, clear)
                if path is None:
                    # no way through: turn a quarter (the LiDAR maps more), retry,
                    # and give up on this goal after a few tries - never back off
                    # blindly (that once reversed the robot into the arena wall)
                    no_path = no_path + 1
                    self.node.get_logger().warn(f'No path to ({gx:.1f}, {gy:.1f}) '
                                                f'({no_path}/4)')
                    if no_path >= 4:
                        self.cmd()
                        return False
                    self.rotate_to(yaw + math.pi / 2)
                    continue
                no_path = 0
                self.node.publish_path(path)
            elif self.now() - last_check > 1.0:
                last_check = self.now()
            # pure pursuit: aim at the point 0.4 m along the path
            dists = [math.hypot(px - x, py - y) for px, py in path]
            i = int(np.argmin(dists))
            target = path[-1]
            for px, py in path[i:]:
                if math.hypot(px - x, py - y) >= 0.4:
                    target = (px, py)
                    break
            e = wrap(math.atan2(target[1] - y, target[0] - x) - yaw)
            if abs(e) > 0.7:
                self.cmd(0.0, math.copysign(0.6, e))
            else:
                slow = min(1.0, math.hypot(gx - x, gy - y) / 0.5)
                v = speed * (1 - 0.6 * abs(e) / 0.7) * max(0.4, slow)
                if ignore_obj is not None and ignore_obj in self.objects:
                    io = self.objects[ignore_obj]
                    ignore = (io['x'], io['y'], OBJ[ignore_obj]['r'] + 0.3)
                if self.front_blocked(clear=ignore or clear):
                    # something close ahead that the map did not have: stop; if it
                    # stays, back off a little and plan round it
                    v = 0.0
                    blocked_since = blocked_since or self.now()
                    if self.now() - blocked_since > 3.0:
                        self.drive_dist(-0.2)
                        path, blocked_since = None, None
                        continue
                else:
                    blocked_since = None
                self.cmd(v, max(-0.8, min(0.8, 2.0 * e)))
            time.sleep(0.05)
        self.cmd()
        return False

    def front_blocked(self, dist=0.30, clear=None):
        """An obstacle (not the robot, and not inside the `clear` circle - the object
        it is driving to) closer than dist ahead of the robot's front?"""
        scan, pose = self.scan, self.pose
        if scan is None or pose is None:
            return False
        r = np.asarray(scan.ranges, float)
        a = scan.angle_min + scan.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.13)
        pts = np.c_[np.where(ok, r, 0) * np.cos(a), np.where(ok, r, 0) * np.sin(a)]
        keep = ok & self.not_robot(pts)
        x = pts[:, 0] + LIDAR_X
        front = 0.62 if self.states.get('scoop_state') == 'down' else 0.36
        ahead = keep & (np.abs(pts[:, 1]) < 0.30) & (x > 0.1) & (x < front + dist)
        if clear is not None and ahead.any():
            px, py, yaw = pose
            ox = px + x * math.cos(yaw) - pts[:, 1] * math.sin(yaw)
            oy = py + x * math.sin(yaw) + pts[:, 1] * math.cos(yaw)
            ahead &= (ox - clear[0]) ** 2 + (oy - clear[1]) ** 2 > clear[2] ** 2
        if ahead.any():
            i = int(np.argmin(np.where(ahead, x, np.inf)))
            self.node.get_logger().info(
                f'Obstacle ahead at ({x[i]:.2f}, {pts[i, 1]:.2f}) m (robot frame)',
                throttle_duration_sec=2.0)
        return bool(ahead.any())

    def rear_blocked(self, dist=0.30):
        """An obstacle closer than dist behind the robot (the LiDAR sees all round)?"""
        scan = self.scan
        if scan is None:
            return False
        r = np.asarray(scan.ranges, float)
        a = scan.angle_min + scan.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.13)
        x = np.where(ok, r, 0) * np.cos(a) + LIDAR_X
        y = np.where(ok, r, 0) * np.sin(a)
        behind = ok & (np.abs(y) < 0.28) & (x < -0.38) & (x > -0.38 - dist)
        if behind.any():
            i = int(np.argmax(np.where(behind, x, -np.inf)))
            self.node.get_logger().info(
                f'Obstacle behind at ({x[i]:.2f}, {y[i]:.2f}) m (robot frame)',
                throttle_duration_sec=2.0)
        return bool(behind.any())

    def camera_obstacles(self):
        """Objects the camera has seen, as round obstacles (the small sphere is below
        the LiDAR plane, so the map does not have it). The target too, with extra room:
        until the final approach the robot must not touch it - a bumped sphere rolls
        away for good (the robot once drove into the small sphere on its way to it)."""
        with self.lock:
            return [(o['x'], o['y'], OBJ[n]['r'] + (0.10 if n == self.target else 0.05))
                    for n, o in self.objects.items()
                    if n not in self.delivered and n != self.held]

    target = None

    # ================================================================ looking
    def look_around(self, turns=1.0, speed=0.35):
        """Turn on the spot so the camera sweeps round (LiDAR maps meanwhile)."""
        start = self.pose[2]
        turned, last = 0.0, start
        end = self.now() + 60
        while turned < turns * 2 * math.pi and self.now() < end and not self.stop_flag:
            self.cmd(0.0, speed)
            time.sleep(0.05)
            yaw = self.pose[2]
            turned += abs(wrap(yaw - last))
            last = yaw
        self.cmd()
        self.sleep(0.5)

    def find(self, name):
        """Know where `name` is, exploring if needed. Returns True if known."""
        if name in self.objects:
            return True
        self.say(f'Looking for {name}')
        self.look_around()
        if name in self.objects:
            return True
        # explore: drive to points around the arena and look again
        x0, y0, yaw0 = self.start_pose
        for dx, dy in ((2.6, 0.0), (2.6, 2.2), (2.6, -2.2), (4.6, 1.8), (4.6, -1.8),
                       (1.0, 2.5), (1.0, -2.5), (5.2, 0.0)):
            gx = x0 + dx * math.cos(yaw0) - dy * math.sin(yaw0)
            gy = y0 + dx * math.sin(yaw0) + dy * math.cos(yaw0)
            self.say(f'Exploring for {name}: going to ({gx:.1f}, {gy:.1f})')
            self.go_to(gx, gy, RADIUS['travel'], timeout=120)
            self.look_around()
            if name in self.objects:
                return True
        return False

    def find_bay(self):
        if self.bay is not None:
            return True
        self.say('Looking for the bay')
        self.look_around()
        return self.bay is not None

    # ================================================================ picking up
    def travel_config(self):
        self.gripper('lift_mode', 'down')
        self.gripper('finger_mode', 'fold')
        self.gripper('arm_mode', 'straight')
        self.gripper('scoop_mode', 'down')

    def pick_up(self, name):
        failed = []                     # directions (from the object) that failed
        for attempt in range(1, 5):
            if not self.find(name):
                self.say(f'Cannot find {name}')
                return False
            self.target = name
            o = self.objects[name]
            x, y, _ = self.pose
            d = math.hypot(o['x'] - x, o['y'] - y)
            # 2. GO: to PRE_GRASP short of it, from a side with a clear approach (after
            #    a failed approach, small objects from another side: retrying from the
            #    same spot failed the same way three times. Not the large sphere: going
            #    round it risks clipping it, and a bumped sphere rolls off for good)
            if d > PRE_GRASP + 0.3 or (failed and name != 'large_sphere'):
                gx, gy = self.approach_point(name, o, failed)
                self.say(f'{name} (try {attempt}): going to it, {d:.1f} m away')
                if not self.go_to(gx, gy, RADIUS['travel'], ignore_obj=name):
                    self.say(f'{name}: could not get there, trying another side')
                    failed.append(math.atan2(gy - o['y'], gx - o['x']))
                    self.look_around(0.5)
                    continue
            # 3. face it with the narrow travel set-up, THEN set the gripper up for it
            #    (turning with the jaws out can catch an obstacle; see approach_point)
            o = self.objects.get(name, o)
            self.face(o['x'], o['y'])
            self.say(f'{name}: preparing the gripper')
            if name == 'large_sphere':
                self.gripper('scoop_mode', 'down')
                self.gripper('arm_mode', 'large')
                self.gripper('finger_mode', 'open')
            else:
                self.gripper('finger_mode', 'fold')
                self.gripper('scoop_mode', 'up')
                self.gripper('arm_mode', 'wide')
            # 4. APPROACH
            if not self.approach(name):
                o = self.objects.get(name, o)
                x, y, _ = self.pose
                failed.append(math.atan2(y - o['y'], x - o['x']))
                self.say(f'{name}: lost sight of it or something in the way - '
                         'looking again, then trying another side')
                self.travel_config()
                if not self.fresh(name, age=5.0):
                    # its remembered position is wrong (not in view where expected):
                    # forget it and look round; find() explores if it is not seen
                    self.objects.pop(name, None)
                    self.look_around()
                continue
            # 5. GRASP and lift
            self.say(f'{name}: picking it up')
            if name == 'large_sphere':
                self.gripper('finger_mode', 'hook', timeout=60)
            else:
                self.gripper('arm_mode', 'close')
                self.sleep(1.5)
                self.gripper('arm_mode', 'grip')
                self.sleep(1.5)
            self.gripper('lift_mode', 'carry')
            self.sleep(1.5)
            if self.check_held(name):
                self.held = name
                self.objects.pop(name, None)
                self.say(f'{name}: held')
                return True
            self.say(f'{name}: not held - letting go and trying again')
            self.gripper('lift_mode', 'down')
            if name == 'large_sphere':
                self.gripper('finger_mode', 'open')
            self.gripper('arm_mode', 'wide' if name != 'large_sphere' else 'large')
            self.drive_dist(-0.4)
            self.objects.pop(name, None)
            self.travel_config()
            self.look_around(0.25)
        return False

    def approach_point(self, name, o, avoid=()):
        """Pre-grasp point PRE_GRASP from the object, on a side where the straight final
        approach and the jaws' sweep are clear of mapped obstacles and other objects.
        (Coming from wherever the robot happened to be, it once drove into a pillar on
        the way and closed its jaws round that.) Prefers the robot's own side.
        In a corner (the cylinder: two walls and two pillars round it) no side may be
        clear 1.2 m out: then small objects try closer in (1.0, 0.85 m). Not the large
        sphere: its tray is down and reaches 0.62 m ahead, too close to the ball.
        If no side is clear, the robot's own side (going round to the side with the
        most room once clipped the large sphere on the way, and it rolled off).
        avoid: directions (rad, from the object) where an approach already failed."""
        dists = (PRE_GRASP,) if name == 'large_sphere' else (PRE_GRASP, 1.0, 0.85)
        first = None
        for dist in dists:
            p, key = self._approach_point(name, o, dist, avoid)
            if key[0]:
                return p
            first = first or p
        self.node.get_logger().warn(f'No fully clear side to approach {name} from')
        return first

    def _approach_point(self, name, o, pre_grasp, avoid):
        """Best pre-grasp point pre_grasp from the object: ((x, y), key)."""
        occ = self.grid.occupied()
        iy, ix = np.nonzero(occ)
        ox = self.grid.origin + (ix + 0.5) * self.grid.res
        oy = self.grid.origin + (iy + 0.5) * self.grid.res
        far = (ox - o['x']) ** 2 + (oy - o['y']) ** 2 > (OBJ[name]['r'] + 0.15) ** 2
        ox, oy = ox[far], oy[far]                 # not the object itself
        others = [(c[0], c[1]) for c in self.camera_obstacles()
                  if math.hypot(c[0] - o['x'], c[1] - o['y']) > 0.05]
        if others:
            ox = np.r_[ox, [c[0] for c in others]]
            oy = np.r_[oy, [c[1] for c in others]]
        x, y, _ = self.pose
        mine = math.atan2(y - o['y'], x - o['x'])
        best, best_key = None, None
        for k in range(24):
            # 0, +15, -15, +30, -30 ... deg round from the robot's own side
            th = mine + ((k + 1) // 2) * (1 if k % 2 else -1) * math.pi / 12
            if any(abs(wrap(th - a)) < math.radians(40) for a in avoid):
                continue
            ux, uy = math.cos(th), math.sin(th)
            px, py = o['x'] + pre_grasp * ux, o['y'] + pre_grasp * uy
            # distance of every obstacle point from the approach segment (object ->
            # pre-grasp point): must leave room for the robot (0.45) and the jaws'
            # sweep near the object (0.7)
            rx, ry = ox - o['x'], oy - o['y']
            along = np.clip(rx * ux + ry * uy, 0, pre_grasp + 0.4)
            dist = np.hypot(rx - along * ux, ry - along * uy)
            need = np.where(along < 0.6, 0.70, 0.45)
            clearance = float(np.min(dist - need)) if len(dist) else 1.0
            # and room to turn on the spot at the pre-grasp point: turning with the
            # jaws out, the robot once hit a pillar 0.8 m away, its wheels slipped and
            # odometry lost 26 deg
            turn = float(np.min(np.hypot(ox - px, oy - py))) - 0.75 if len(ox) else 1.0
            clearance = min(clearance, turn)
            key = (clearance >= 0, -((k + 1) // 2), clearance)   # nearest own side
            if best_key is None or key > best_key:
                best, best_key = (px, py), key
        if best_key is None:                      # every side already failed
            return (o['x'] + pre_grasp * math.cos(mine),
                    o['y'] + pre_grasp * math.sin(mine)), (False, 0, -9.0)
        return best, best_key

    def approach(self, name):
        """Face the object and drive straight at it, steering on the camera, until its
        centre is stop_at ahead. Near the end the camera may lose small objects below
        its view, so the last part goes on the last good estimate (odometry)."""
        spec = OBJ[name]
        o = self.objects.get(name)
        if o is None:
            return False
        self.face(o['x'], o['y'])
        self.sleep(1.0)                                  # a fresh, closer sighting
        if not self.fresh(name):
            # not in view where expected: sweep +-35 deg to find it again
            yaw0 = self.pose[2]
            for dyaw in (0.6, -0.6, 0.0):
                self.rotate_to(yaw0 + dyaw)
                self.sleep(1.0)
                if self.fresh(name):
                    o = self.objects[name]
                    self.face(o['x'], o['y'])
                    self.sleep(1.0)
                    break
        end = self.now() + 90
        locked = None
        while self.now() < end and not self.stop_flag:
            o = self.objects.get(name)
            x, y, yaw = self.pose
            if locked is None and o is not None and self.now() - o['t'] < 1.5:
                tx, ty = o['x'], o['y']
                if o['dist'] < 0.75:
                    locked = (tx, ty)                    # close: stop updating
            elif locked is not None:
                tx, ty = locked
            elif o is None or self.now() - o['t'] > 4.0:
                self.cmd()
                return False
            else:
                tx, ty = o['x'], o['y']
            fwd = (tx - x) * math.cos(yaw) + (ty - y) * math.sin(yaw)
            lat = -(tx - x) * math.sin(yaw) + (ty - y) * math.cos(yaw)
            if fwd <= spec['stop_at']:
                break
            if self.front_blocked(dist=0.12, clear=(tx, ty, spec['r'] + 0.2)):
                # something other than the object right ahead (e.g. a pillar the
                # camera estimate put it beside): do not push on - try again
                self.cmd()
                self.node.get_logger().warn(f'Something in the way of {name}')
                return False
            v = 0.12 if fwd > spec['stop_at'] + 0.3 else 0.05
            self.cmd(v, max(-0.4, min(0.4, 2.5 * math.atan2(lat, max(fwd, 0.2)))))
            time.sleep(0.05)
        self.cmd()
        self.sleep(1.0)
        return True

    def fresh(self, name, age=1.5):
        o = self.objects.get(name)
        return o is not None and self.now() - o['t'] < age

    def check_held(self, name):
        """After lifting, is it held?
        small objects: by the jaw angle - on a 0.2 m object the jaws stop ~26 deg in,
          on nothing they close on to the 40 deg target (the camera cannot always
          see a held small object, and once 'trusted' a grip on nothing)
        large sphere: the camera sees it right in front"""
        self.sleep(1.5)
        if name != 'large_sphere':
            q = self.joints.get('left_arm_joint', math.pi)
            inward = math.degrees(q) - 180.0
            self.node.get_logger().info(f'Jaws {inward:.0f} deg inward')
            # held: stopped by a 0.2 m object (~26); 40 = nothing; less than ~18 =
            # blocked before closing (e.g. by a pillar): not held either
            return 18.0 < inward < 33.0
        o = self.objects.get(name)
        if o is None or self.now() - o['t'] > 2.0:
            return False
        x, y, yaw = self.pose
        fwd = (o['x'] - x) * math.cos(yaw) + (o['y'] - y) * math.sin(yaw)
        return abs(fwd - OBJ[name]['held_at']) < 0.15

    # ================================================================ delivering
    def deliver(self, name):
        lat, depth = DROP[name]
        if not self.find_bay():
            self.say('Cannot find the bay')
            return False
        b = self.bay
        ux, uy = math.cos(b['yaw']), math.sin(b['yaw'])          # into the bay
        nx, ny = -uy, ux                                         # to its left
        ox, oy = b['x'] + lat * nx, b['y'] + lat * ny            # drop line origin
        gx, gy = ox - PRE_BAY * ux, oy - PRE_BAY * uy
        radius = RADIUS['carry_large' if name == 'large_sphere' else 'carry_small']
        self.say(f'{name}: carrying it to the bay')
        self.go_to(gx, gy, radius, avoid_objects=True, speed=0.18, tol=0.10)
        self.rotate_to(b['yaw'])
        self.sleep(1.5)                     # let the bay detectors update
        b = self.bay
        ux, uy = math.cos(b['yaw']), math.sin(b['yaw'])
        nx, ny = -uy, ux
        ox, oy = b['x'] + lat * nx, b['y'] + lat * ny
        if name == 'large_sphere':
            return self.drop_large(name, ox, oy, b['yaw'])
        # drive along the drop line until the object is `depth` past the opening
        self.say(f'{name}: driving into the bay')
        self.follow_line(ox, oy, b['yaw'], depth - OBJ[name]['held_at'], speed=0.10)
        # Let go in stages so it is left at rest: set it on the floor still gripped,
        # ease off the squeeze (grip -> close: still caged), then open slowly. Opening
        # straight from the squeeze, the pads flicked the small sphere and it rolled
        # on at 2 cm/s (in the simulation a rolling sphere never stops).
        self.say(f'{name}: setting it down')
        self.gripper('lift_mode', 'down')
        self.sleep(1.0)
        self.gripper('arm_mode', 'close')
        self.sleep(2.5)
        self.gripper('arm_mode', 'straight')
        self.sleep(3.0)
        self.held = None
        self.delivered.add(name)
        self.objects.pop(name, None)
        self.say(f'{name}: delivered, backing out')
        self.drive_dist(-1.0, speed=0.08)
        self.travel_config()
        return True

    def follow_line(self, ox, oy, yaw, stop, speed=0.08, timeout=90.0, steer=True):
        """Drive along the line through (ox, oy) in direction yaw until the robot centre
        is `stop` metres along it (or stops making progress - pushing against a wall)."""
        ux, uy, nx, ny = math.cos(yaw), math.sin(yaw), -math.sin(yaw), math.cos(yaw)
        end = self.now() + timeout
        last_along, last_t = None, self.now()
        while self.now() < end and not self.stop_flag:
            x, y, ryaw = self.pose
            along = (x - ox) * ux + (y - oy) * uy
            cross = (x - ox) * nx + (y - oy) * ny
            if along >= stop:
                break
            if last_along is None or along > last_along + 0.01:
                last_along, last_t = along, self.now()
            elif self.now() - last_t > 3.0:
                self.node.get_logger().info('Stopped making progress (pushing on '
                                            'something) - stopping there')
                break
            e = wrap(yaw - 1.5 * cross - ryaw)
            self.cmd(speed, max(-0.4, min(0.4, 2.0 * e)) if steer else 0.0)
            time.sleep(0.05)
        self.cmd()
        self.sleep(0.5)

    def drop_large(self, name, ox, oy, yaw):
        """Leave the large sphere at rest against the back wall of the bay."""
        self.say(f'{name}: letting go of it in front of the bay')
        self.gripper('lift_mode', 'down')
        self.gripper('finger_mode', 'open', timeout=20)
        self.held = None
        self.say(f'{name}: backing off (it rolls gently off the tray)')
        self.drive_dist(-1.0, speed=0.05)
        self.gripper('arm_mode', 'fold')         # folds fingers, tray and jaws
        self.sleep(3.0)
        # push it with the folded tray (flat, upright) until it touches the back wall:
        # the robot centre is then BAY_DEPTH - 2 r - PUSHER_X past the opening
        # Do NOT press it against the wall: squeezed, it springs off as the robot backs
        # away and creeps out of the bay (2.5 mm/s, measured). Push at 7 cm/s to 0.4 m
        # short, then at 2 cm/s, and stop 4 cm short: it rolls the last bit on its own
        # and meets the wall at 2 cm/s, which leaves it all but still.
        wall = BAY_DEPTH - 2 * OBJ[name]['r'] - PUSHER_X     # robot centre at contact
        self.say(f'{name}: pushing it towards the back wall of the bay')
        self.follow_line(ox, oy, yaw, wall - 0.40, speed=0.07)
        # the last part straight on, without steering (steering drags it sideways)
        self.follow_line(ox, oy, yaw, wall - 0.04, speed=0.015, timeout=60, steer=False)
        self.sleep(4.0)
        self.delivered.add(name)
        self.objects.pop(name, None)
        self.say(f'{name}: delivered, backing out slowly')
        self.drive_dist(-1.2, speed=0.05)
        self.travel_config()
        return True

    # ================================================================ the mission
    def run(self):
        self.say('Starting: waiting for the robot')
        self.wait_pose()
        self.sleep(6.0)                       # arm_controller deploys jaws + tray
        self.start_pose = self.pose
        self.travel_config()
        self.say('Looking around')
        self.look_around()
        for name in self.node.order:
            if self.stop_flag:
                return
            if not self.pick_up(name):
                self.say(f'Giving up on {name}')
                self.travel_config()
                continue
            if not self.deliver(name):
                self.say(f'Could not deliver {name}')
                self.gripper('lift_mode', 'down')
                self.travel_config()
        left = [n for n in self.node.order if n not in self.delivered]
        self.cmd()
        self.say('DONE: all objects delivered' if not left
                 else f'DONE: not delivered: {", ".join(left)}')


# ====================================================================== ROS node
def main(args=None):
    import rclpy
    from geometry_msgs.msg import PointStamped, PoseStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState, LaserScan
    from std_msgs.msg import Float32, String

    class MissionNode(Node):
        def __init__(self):
            super().__init__('mission')
            order = self.declare_parameter('order', 'large_sphere,small_sphere,cylinder').value
            self.order = [n.strip() for n in order.split(',') if n.strip() in OBJ]
            self.m = Mission(self)
            g = ReentrantCallbackGroup()
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
            self.pubs = {t: self.create_publisher(String, f'/{t}', 10)
                         for t in ('arm_mode', 'lift_mode', 'scoop_mode', 'finger_mode')}
            self.state_pub = self.create_publisher(String, '/mission/state', latched)
            self.path_pub = self.create_publisher(Path, '/mission/path', 1)
            self.map_pub = self.create_publisher(OccupancyGrid, '/mission/map', 1)
            self.create_timer(2.0, self.publish_map)
            self.pose_pub = self.create_publisher(PoseStamped, '/mission/pose', 5)
            self.create_timer(0.5, self.publish_pose)
            self.create_subscription(Odometry, '/odom', self.m.on_odom, 20,
                                     callback_group=g)

            self.create_subscription(LaserScan, '/scan', self.m.on_scan, 1,
                                     callback_group=g)
            self.create_subscription(JointState, '/joint_states', self.m.on_joints, 5,
                                     callback_group=g)
            for n in OBJ:
                self.create_subscription(PointStamped, f'/objects/{n}',
                                         lambda msg, n=n: self.m.on_object(n, msg), 5,
                                         callback_group=g)
            self.create_subscription(PoseStamped, '/bay/opening',
                                     lambda msg: self.m.on_bay(msg, 'lidar'), 5,
                                     callback_group=g)
            self.create_subscription(PoseStamped, '/bay_strip/pose',
                                     lambda msg: self.m.on_bay(msg, 'strip'), 5,
                                     callback_group=g)
            self.create_subscription(Float32, '/bay_strip/length', self.m.on_strip_len,
                                     5, callback_group=g)
            for key in ('arm_state', 'lift_state', 'scoop_state', 'finger_state'):
                self.create_subscription(
                    String, f'/{key}',
                    lambda msg, k=key: self.m.states.__setitem__(k, msg.data), latched,
                    callback_group=g)

        def cmd(self, v, w):
            t = Twist()
            t.linear.x, t.angular.z = float(v), float(w)
            self.cmd_pub.publish(t)

        def send(self, topic, value):
            self.pubs[topic].publish(String(data=value))

        def publish_state(self, text):
            self.state_pub.publish(String(data=text))

        def publish_pose(self):
            """The robot's corrected pose in the mission's map frame."""
            if self.m.pose is None:
                return
            x, y, yaw = self.m.pose
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.pose_pub.publish(p)

        def publish_map(self):
            """The LiDAR map (for RViz: Map display on /mission/map)."""
            g = self.m.grid
            msg = OccupancyGrid()
            msg.header.frame_id = 'map'
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.info.resolution = g.res
            msg.info.width = msg.info.height = g.n
            msg.info.origin.position.x = msg.info.origin.position.y = g.origin
            msg.info.origin.orientation.w = 1.0
            occ = np.where(g.logodds > 1.0, 100, np.where(g.logodds < -0.5, 0, -1))
            msg.data = occ.astype(np.int8).ravel().tolist()
            self.map_pub.publish(msg)

        def publish_path(self, pts):
            p = Path()
            p.header.frame_id = 'map'
            p.header.stamp = self.get_clock().now().to_msg()
            for x, y in pts:
                ps = PoseStamped()
                ps.header = p.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                p.poses.append(ps)
            self.path_pub.publish(p)

    rclpy.init(args=args)
    node = MissionNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    worker = threading.Thread(target=node.m.run, daemon=True)
    worker.start()
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.m.stop_flag = True
        node.cmd(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
