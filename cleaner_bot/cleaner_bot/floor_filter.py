"""Depth camera cloud -> heights above the *measured* floor.

The robot rocks on its casters when it brakes or turns (measured in the sim: up to ~5 deg of
pitch). The camera rocks with it, so with a fixed floor (z = 0 of base_footprint) the far floor
appears 10-20 cm high and becomes phantom obstacles. Each cloud this node:
  1. transforms the points into base_footprint,
  2. fits the floor plane z = a*x + b*y + c to the points near the expected floor (near the robot
     first, then refined), rejecting fits that are not plausibly the floor (tilt > max_tilt or
     offset > max_offset: e.g. the top of a pallet filling the view),
  3. replaces each z by the height above that plane, and publishes the cloud in base_footprint.

Costmaps use it with sensor_frame = camera_link (raytracing starts at the camera).

  /camera/points (PointCloud2, any frame) -> /camera/points_leveled (PointCloud2, base_footprint)
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def fit_floor(pts, near=1.5, band=0.10, refine_band=0.03, max_tilt_deg=8.0, max_offset=0.06,
              min_points=150):
    """Plane (a, b, c) with z = a*x + b*y + c through the floor points, or None.

    pts: (N, 3) in the robot base frame (z up, floor expected near z = 0)."""
    def lsq(sel):
        p = pts[sel]
        if len(p) < min_points:
            return None
        A = np.c_[p[:, 0], p[:, 1], np.ones(len(p))]
        return np.linalg.lstsq(A, p[:, 2], rcond=None)[0]

    # first guess: near the robot the floor is within a few cm of z = 0 even when tilted
    plane = lsq((pts[:, 0] < near) & (np.abs(pts[:, 2]) < band))
    if plane is None:
        return None
    for _ in range(2):          # refine with every point close to the current plane
        resid = pts[:, 2] - (plane[0] * pts[:, 0] + plane[1] * pts[:, 1] + plane[2])
        new = lsq(np.abs(resid) < refine_band)
        if new is None:
            break
        plane = new
    a, b, c = plane
    if math.degrees(math.atan(math.hypot(a, b))) > max_tilt_deg or abs(c) > max_offset:
        return None
    return plane


class FloorFilter(Node):
    def __init__(self):
        super().__init__('floor_filter')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('max_tilt_deg', 8.0)
        self.declare_parameter('max_offset', 0.06)
        self.base = self.get_parameter('base_frame').value
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.tf_cache = {}              # camera -> base is a fixed transform
        self.fails = 0
        self.pub = self.create_publisher(PointCloud2, 'camera/points_leveled',
                                         qos_profile_sensor_data)
        self.create_subscription(PointCloud2, 'camera/points', self.on_cloud,
                                 qos_profile_sensor_data)

    def transform(self, frame):
        if frame not in self.tf_cache:
            try:
                t = self.tf.lookup_transform(self.base, frame, rclpy.time.Time()).transform
            except TransformException:
                return None
            q, p = t.rotation, t.translation
            self.tf_cache[frame] = (quat_to_matrix(q.x, q.y, q.z, q.w),
                                    np.array([p.x, p.y, p.z]))
        return self.tf_cache[frame]

    def on_cloud(self, msg):
        tf = self.transform(msg.header.frame_id)
        if tf is None:
            return
        rot, trans = tf
        p = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        p = p[np.isfinite(p).all(axis=1)].astype(np.float64)
        p = p @ rot.T + trans
        plane = fit_floor(p, max_tilt_deg=self.get_parameter('max_tilt_deg').value,
                          max_offset=self.get_parameter('max_offset').value)
        if plane is None:
            # no trustworthy floor in view (e.g. facing a wall up close): keep the static floor
            self.fails += 1
            if self.fails % 50 == 1:
                self.get_logger().warn(f'no floor plane found ({self.fails} clouds so far)')
        else:
            a, b, c = plane
            p[:, 2] -= a * p[:, 0] + b * p[:, 1] + c
        header = Header(stamp=msg.header.stamp, frame_id=self.base)
        self.pub.publish(pc2.create_cloud_xyz32(header, p.astype(np.float32)))


def main(args=None):
    rclpy.init(args=args)
    node = FloorFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
