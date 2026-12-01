"""Tracks which floor cells the scrub deck has passed over while the cleaning tool is on.

  /coverage/cleaned   nav_msgs/OccupancyGrid aligned with /map: 100 = cleaned, 0 = not yet
                      (RViz: Map display, color scheme "costmap")
  /coverage/percent   std_msgs/Float32, cleaned share of the reachable floor [0..100]
  /coverage/reset     std_srvs/Trigger

"Reachable floor" = free map cells more than target_margin from obstacles. Cells hugging walls
cannot be reached by the deck, so counting them would cap the percentage well below 100.
"""
import math

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from cleaner_bot.coverage import target_mask


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class CoverageTracker(Node):
    def __init__(self):
        super().__init__('coverage_tracker')
        self.declare_parameter('clean_width', 0.55)     # scrub deck width [m]
        self.declare_parameter('deck_length', 0.30)     # deck size along x [m]
        self.declare_parameter('deck_offset_x', 0.22)   # deck centre ahead of base_footprint [m]
        self.declare_parameter('target_margin', 0.40)
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.map_info = None
        self.cleaned = None       # bool array, same shape as the map
        self.target = None
        self.tool_on = False
        self.last_pose = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, 'map', self.on_map, latched)
        self.create_subscription(Bool, 'cleaner/tool_on', self.on_tool, latched)
        self.grid_pub = self.create_publisher(OccupancyGrid, 'coverage/cleaned', latched)
        self.pct_pub = self.create_publisher(Float32, 'coverage/percent', 10)
        self.create_service(Trigger, 'coverage/reset', self.on_reset)

        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.mark)
        self.create_timer(1.0, self.publish)

    # ---------- inputs ----------
    def on_tool(self, msg):
        self.tool_on = msg.data
        self.last_pose = None

    def on_reset(self, req, res):
        if self.cleaned is not None:
            self.cleaned[:] = False
        res.success = True
        res.message = 'coverage cleared'
        self.get_logger().info(res.message)
        return res

    def on_map(self, msg):
        info = msg.info
        h, w = info.height, info.width
        grid = np.asarray(msg.data, dtype=np.int8).reshape(h, w)
        new = np.zeros((h, w), dtype=bool)
        old_info = self.map_info
        if self.cleaned is not None and abs(old_info.resolution - info.resolution) < 1e-6:
            # SLAM grows the map: copy what we already cleaned into the new grid
            dc = int(round((old_info.origin.position.x - info.origin.position.x) / info.resolution))
            dr = int(round((old_info.origin.position.y - info.origin.position.y) / info.resolution))
            oh, ow = self.cleaned.shape
            r0, c0 = max(0, dr), max(0, dc)
            r1, c1 = min(h, dr + oh), min(w, dc + ow)
            if r1 > r0 and c1 > c0:
                new[r0:r1, c0:c1] = self.cleaned[r0 - dr:r1 - dr, c0 - dc:c1 - dc]
        self.map_info = info
        self.cleaned = new
        self.target = target_mask(grid, float(self.get_parameter('target_margin').value),
                                  info.resolution)

    # ---------- marking ----------
    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.get_parameter('map_frame').value,
                                                self.get_parameter('base_frame').value,
                                                rclpy.time.Time())
        except TransformException:
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    def mark_rect(self, cx, cy, yaw, length, width):
        info = self.map_info
        res = info.resolution
        ox, oy = info.origin.position.x, info.origin.position.y
        c, s = math.cos(yaw), math.sin(yaw)
        hl, hw = length / 2, width / 2
        ext_x = abs(c) * hl + abs(s) * hw
        ext_y = abs(s) * hl + abs(c) * hw
        h, w = self.cleaned.shape
        c0 = max(0, int((cx - ext_x - ox) / res))
        c1 = min(w - 1, int((cx + ext_x - ox) / res))
        r0 = max(0, int((cy - ext_y - oy) / res))
        r1 = min(h - 1, int((cy + ext_y - oy) / res))
        if c1 < c0 or r1 < r0:
            return
        xs = ox + (np.arange(c0, c1 + 1) + 0.5) * res - cx
        ys = oy + (np.arange(r0, r1 + 1) + 0.5) * res - cy
        gx, gy = np.meshgrid(xs, ys)
        lx = gx * c + gy * s
        ly = -gx * s + gy * c
        inside = (np.abs(lx) <= hl) & (np.abs(ly) <= hw)
        self.cleaned[r0:r1 + 1, c0:c1 + 1] |= inside

    def mark(self):
        if self.cleaned is None or not self.tool_on:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        x, y, yaw = pose
        off = float(self.get_parameter('deck_offset_x').value)
        width = float(self.get_parameter('clean_width').value)
        length = float(self.get_parameter('deck_length').value)
        dx, dy = x + off * math.cos(yaw), y + off * math.sin(yaw)
        # fill the gap since the last tick so fast driving leaves no stripes
        if self.last_pose is not None:
            px, py, pyaw = self.last_pose
            dist = math.hypot(dx - px, dy - py)
            if 0.0 < dist < 1.0:
                n = int(dist / (self.map_info.resolution * 2)) + 1
                for i in range(1, n):
                    f = i / n
                    self.mark_rect(px + (dx - px) * f, py + (dy - py) * f, yaw, length, width)
        self.mark_rect(dx, dy, yaw, length, width)
        self.last_pose = (dx, dy, yaw)

    # ---------- outputs ----------
    def percent(self):
        total = int(self.target.sum())
        return 0.0 if total == 0 else 100.0 * int((self.cleaned & self.target).sum()) / total

    def publish(self):
        if self.cleaned is None:
            return
        msg = OccupancyGrid()
        msg.header.frame_id = self.get_parameter('map_frame').value
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info = self.map_info
        msg.data = (self.cleaned.astype(np.int8) * 100).ravel().tolist()
        self.grid_pub.publish(msg)
        self.pct_pub.publish(Float32(data=float(self.percent())))


def main(args=None):
    rclpy.init(args=args)
    node = CoverageTracker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
