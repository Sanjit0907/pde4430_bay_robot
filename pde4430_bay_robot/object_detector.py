"""object_detector.py - finds the three objects with the camera.

The objects have distinct, saturated colours (assessment_bay brief): the large sphere
is blue, the small sphere red, the cylinder green. Everything else in the arena is
grey or white, apart from the robot's own yellow jaws and fingers, the yellow strip
and the pale-blue start pad (much less saturated than the blue sphere).

For each colour:
  1. Threshold it in HSV and take the largest blob.
  2. Cast a ray through the object's centre in the image and intersect it with the plane
     at the height of the object's centre (0.30 m, 0.10 m, 0.20 m): that is where the
     object's centre is. The camera model and mounting are the same as in
     strip_detector.py (including the robot's 0.5 deg resting tilt). The large
     sphere's top is a highlight too pale for the colour threshold, so the height of
     its blob misleads (20-70 cm errors); its DISTANCE comes from its angular width
     instead (1-12 cm up to 4.5 m). The small sphere is too few pixels wide for that
     at range, and its centroid works well (1-20 cm up to 5 m).
  3. Check the size: the blob's area must roughly match the object's size at that
     distance, which rejects small coloured scraps and mostly-hidden objects.

The position is converted to the odom frame with the robot's pose at the image time
(odom_history.py), so the mission can remember where each object is while driving.

Subscribes
    /camera/image_raw            sensor_msgs/Image (rgb8)
    /odom                        nav_msgs/Odometry
Publishes
    /objects/large_sphere        geometry_msgs/PointStamped  centre (odom), when seen
    /objects/small_sphere        geometry_msgs/PointStamped
    /objects/cylinder            geometry_msgs/PointStamped
    /objects/debug               sensor_msgs/Image  detections drawn on the camera image
                                 (only computed while someone subscribes)
    Each point's z is the distance from the robot (m), and is negative if the blob
    touches the image edge (part of the object out of view: position less reliable).

Parameters
    horizontal_fov (float, default 1.3963), pitch_correction_deg (float, default 0.5)
    min_pixels (int, default 30)
"""
import math

import numpy as np

from pde4430_bay_robot.strip_detector import quat_to_matrix

# name: centre height z (m), radius r (m), HSV colour ranges, and how the position is
# found: 'width' = distance from the angular width (large sphere), 'centroid' = ray
# through the blob centroid to the plane at height z (tested best for each object)
OBJECTS = {
    'large_sphere': dict(z=0.30, r=0.30, hue=[(100, 130)], s_min=170, v_min=50,
                         by='width'),
    'small_sphere': dict(z=0.10, r=0.10, hue=[(0, 8), (170, 180)], s_min=150, v_min=50,
                         by='centroid'),
    'cylinder':     dict(z=0.20, r=0.10, hue=[(45, 85)], s_min=120, v_min=50,
                         by='centroid'),
}
# projected (silhouette) area in m^2, for the size check
AREA = {'large_sphere': math.pi * 0.30 ** 2, 'small_sphere': math.pi * 0.10 ** 2,
        'cylinder': 0.20 * 0.40}
SIZE_RATIO = (0.15, 3.0)       # accepted blob area / expected area
MAX_RANGE = 8.0                # m, nothing in the 8 m arena is further away


def ray_to_plane(u, v, width, height, hfov, R, t, z):
    """Point where the ray through pixel (u, v) meets the plane at height z, or None."""
    f = (width / 2) / math.tan(hfov / 2)
    ray = R @ np.array([(u - width / 2) / f, (v - height / 2) / f, 1.0])
    if ray[2] > -1e-6 and t[2] > z:          # pointing up, plane below: no hit
        return None
    s = (z - t[2]) / ray[2]
    if s <= 0:
        return None
    return t[:2] + ray[:2] * s, s


def sphere_from_width(u0, u1, v, width, height, f, R, t, z, r):
    """Sphere centre from the columns of its left and right edges (u0, u1) on row v:
    its angular radius gives the distance from the camera, the middle column the
    direction, and the known centre height z the rest. Returns (xy, range) or None."""
    def ray(u):
        d = R @ np.array([(u - width / 2) / f, (v - height / 2) / f, 1.0])
        return d / np.linalg.norm(d)
    left, right = ray(u0), ray(u1)
    half = 0.5 * math.acos(max(-1.0, min(1.0, float(left @ right))))
    if half < 1e-4:
        return None
    slant = r / math.sin(half)                  # camera to sphere centre
    dz = t[2] - z
    if slant <= abs(dz):
        return None
    horiz = math.sqrt(slant ** 2 - dz ** 2)     # along the floor, from the camera
    mid = left + right
    az = math.atan2(mid[1], mid[0])
    xy = t[:2] + horiz * np.array([math.cos(az), math.sin(az)])
    return xy, slant


def detect(rgb, hfov, R, t, min_pixels=30):
    """Find the objects in an RGB image. Returns {name: dict(xy, dist, pixels, cut,
    bbox)} in the frame of (R, t) (the robot's base_footprint), for those seen."""
    import cv2
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    h, w = hsv.shape[:2]
    f = (w / 2) / math.tan(hfov / 2)
    found = {}
    for name, spec in OBJECTS.items():
        mask = np.zeros((h, w), np.uint8)
        for lo, hi in spec['hue']:
            mask |= ((hsv[..., 0] >= lo) & (hsv[..., 0] <= hi) &
                     (hsv[..., 1] >= spec['s_min']) &
                     (hsv[..., 2] >= spec['v_min'])).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        n, labels, stats, cents = cv2.connectedComponentsWithStats(mask)
        best = None
        for i in sorted(range(1, n), key=lambda i: -stats[i, cv2.CC_STAT_AREA]):
            area = stats[i, cv2.CC_STAT_AREA]
            if area < min_pixels:
                break
            x0, y0 = stats[i, cv2.CC_STAT_LEFT], stats[i, cv2.CC_STAT_TOP]
            bw, bh = stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
            if spec['by'] == 'width':
                # Sphere: range from its angular WIDTH, direction from the image. Its
                # top is a highlight too pale for the colour threshold and its underside
                # is shaded, so the blob's vertical extent is unreliable (centroid, top
                # edge or widest row put the large sphere 10-70 cm off); its left and
                # right edges are always coloured.
                rows = (labels[y0:y0 + bh, x0:x0 + bw] == i).sum(axis=1)
                widest = np.nonzero(rows >= 0.97 * rows.max())[0]
                cv = y0 + widest.mean() + 0.5
                hit = sphere_from_width(x0, x0 + bw, cv, w, h, f, R, t, spec['z'], spec['r'])
                # cross-check with the centroid estimate: a sphere partly hidden behind
                # an obstacle looks narrower, so too far away (19 m seen live). The
                # centroid estimate errs the other way (too close), so if the width
                # one is much further, part of the sphere is hidden: no measurement.
                near = ray_to_plane(*cents[i], w, h, hfov, R, t, spec['z'])
                if hit is not None and near is not None and hit[1] > 1.5 * near[1] + 0.3:
                    continue
            else:
                hit = ray_to_plane(*cents[i], w, h, hfov, R, t, spec['z'])
            if hit is None:
                continue
            xy, rng = hit
            if rng > MAX_RANGE:
                continue
            expected = AREA[name] * (f / rng) ** 2          # pixels at that range
            if not (SIZE_RATIO[0] * expected <= area <= SIZE_RATIO[1] * expected):
                continue
            cut = x0 <= 1 or y0 <= 1 or x0 + bw >= w - 1 or y0 + bh >= h - 1
            best = dict(xy=xy, dist=float(np.hypot(*xy)), pixels=int(area), cut=bool(cut),
                        bbox=(int(x0), int(y0), int(bw), int(bh)))
            break
        if best is not None:
            found[name] = best
    return found


# ====================================================================== ROS node
def main(args=None):
    import cv2
    import rclpy
    from geometry_msgs.msg import PointStamped
    from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from sensor_msgs.msg import Image

    from pde4430_bay_robot.odom_history import (MountLookup, OdomHistory, compose,
                                                stamp_to_sec)

    class ObjectDetector(Node):
        def __init__(self):
            super().__init__('object_detector')
            self.hfov = self.declare_parameter('horizontal_fov', 1.3963).value
            self.pitch = math.radians(
                self.declare_parameter('pitch_correction_deg', 0.5).value)
            self.min_pixels = self.declare_parameter('min_pixels', 30).value
            self.mount_lookup = MountLookup(self)
            self.mount = None
            self.odom = OdomHistory(self, MutuallyExclusiveCallbackGroup())
            self.pubs = {n: self.create_publisher(PointStamped, f'/objects/{n}', 10)
                         for n in OBJECTS}
            self.debug_pub = self.create_publisher(Image, '/objects/debug', 1)
            self.create_subscription(Image, '/camera/image_raw', self.on_image, 1)
            self.seen = set()
            self.get_logger().info('Object detector ready (camera colours: '
                                   'blue large sphere, red small sphere, green cylinder)')

        def camera_mount(self, frame):
            if self.mount is None:
                tr = self.mount_lookup.get(frame)
                if tr is None:
                    return None
                q, p = tr.rotation, tr.translation
                c, s = math.cos(self.pitch), math.sin(self.pitch)
                tilt = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
                self.mount = (tilt @ quat_to_matrix(q.x, q.y, q.z, q.w),
                              tilt @ np.array([p.x, p.y, p.z]))
            return self.mount

        def on_image(self, msg):
            mount = self.camera_mount(msg.header.frame_id)
            if mount is None or msg.encoding != 'rgb8':
                return
            rgb = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            rgb = rgb[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            found = detect(rgb, self.hfov, *mount, self.min_pixels)
            robot = self.odom.pose_at(stamp_to_sec(msg.header.stamp))
            for name, d in found.items():
                if robot is None:
                    break
                x, y, _ = compose(robot, (float(d['xy'][0]), float(d['xy'][1]), 0.0))
                p = PointStamped()
                p.header.stamp = msg.header.stamp
                p.header.frame_id = 'odom'
                p.point.x, p.point.y = x, y
                p.point.z = -d['dist'] if d['cut'] else d['dist']
                self.pubs[name].publish(p)
                if name not in self.seen:
                    self.get_logger().info(f'Seen {name} {d["dist"]:.2f} m away at '
                                           f'({x:.2f}, {y:.2f}) in odom')
                    self.seen.add(name)
            if self.debug_pub.get_subscription_count():
                img = rgb.copy()
                for name, d in found.items():
                    x0, y0, bw, bh = d['bbox']
                    cv2.rectangle(img, (x0, y0), (x0 + bw, y0 + bh), (255, 0, 255), 2)
                    cv2.putText(img, f'{name} {d["dist"]:.2f} m', (x0, max(14, y0 - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
                self.debug_pub.publish(Image(header=msg.header, height=msg.height,
                                             width=msg.width, encoding='rgb8',
                                             step=msg.width * 3, data=img.tobytes()))

    rclpy.init(args=args)
    node = ObjectDetector()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
