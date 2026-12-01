"""Simulated traction battery for the cleaner.

Drains with time, speed and while the cleaning tool runs; charges while the robot stands on the
dock. Publishes sensor_msgs/BatteryState on /battery_state (percentage is 0..1 per the message spec).

Default rates are ACCELERATED for demos (a full charge lasts ~15 sim-minutes of scrubbing and
recharges in ~4 minutes). For realistic values use e.g. drain_tool_pct_min: 0.4, charge_pct_min: 0.8.

  ros2 param set /battery_sim level 15.0     # force a low battery to test return-to-dock
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


class BatterySim(Node):
    def __init__(self):
        super().__init__('battery_sim')
        self.declare_parameter('level', 100.0)              # % at start; settable at runtime
        self.declare_parameter('drain_idle_pct_min', 0.5)   # electronics, lidar, computer
        self.declare_parameter('drain_drive_pct_min', 4.0)  # per 1 m/s of driving
        self.declare_parameter('drain_tool_pct_min', 4.5)   # brushes + vacuum motor + pump
        self.declare_parameter('charge_pct_min', 25.0)
        self.declare_parameter('voltage_full', 25.2)        # 24 V lithium pack
        self.declare_parameter('voltage_empty', 21.0)
        self.declare_parameter('dock_x', 0.0)
        self.declare_parameter('dock_y', 0.0)
        self.declare_parameter('dock_radius', 0.35)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.level = float(self.get_parameter('level').value)
        self.speed = 0.0
        self.tool_on = False
        self.charging = False
        self.last_t = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'cleaner/tool_on', self.on_tool, latched)
        self.pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self.add_on_set_parameters_callback(self.on_params)
        self.create_timer(1.0, self.tick)

    def on_params(self, params):
        for p in params:
            if p.name == 'level' and p.type_ in (Parameter.Type.DOUBLE, Parameter.Type.INTEGER):
                self.level = min(100.0, max(0.0, float(p.value)))
                self.get_logger().info(f'Battery level set to {self.level:.1f}%')
        return SetParametersResult(successful=True)

    def on_odom(self, msg):
        self.speed = abs(msg.twist.twist.linear.x)

    def on_tool(self, msg):
        self.tool_on = msg.data

    def on_dock(self):
        p = self.get_parameter
        try:
            t = self.tf_buffer.lookup_transform(
                p('map_frame').value, p('base_frame').value, rclpy.time.Time())
        except TransformException:
            return False
        d = math.hypot(t.transform.translation.x - p('dock_x').value,
                       t.transform.translation.y - p('dock_y').value)
        return d < p('dock_radius').value and self.speed < 0.02

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        dt_min = 0.0 if self.last_t is None else max(0.0, now - self.last_t) / 60.0
        self.last_t = now
        p = lambda n: self.get_parameter(n).value  # noqa: E731

        charging = self.on_dock() and not self.tool_on
        if charging != self.charging:
            self.charging = charging
            self.get_logger().info('Charging started' if charging else 'Charging stopped')
        if charging:
            self.level += p('charge_pct_min') * dt_min
        else:
            self.level -= (p('drain_idle_pct_min') + p('drain_drive_pct_min') * self.speed
                           + (p('drain_tool_pct_min') if self.tool_on else 0.0)) * dt_min
        self.level = min(100.0, max(0.0, self.level))

        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = self.level / 100.0
        msg.voltage = p('voltage_empty') + (p('voltage_full') - p('voltage_empty')) * msg.percentage
        msg.present = True
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
        if charging:
            msg.power_supply_status = (BatteryState.POWER_SUPPLY_STATUS_FULL if self.level >= 100.0
                                       else BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = BatterySim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
