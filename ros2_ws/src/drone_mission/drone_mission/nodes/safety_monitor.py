"""reports close obstacles and lost data"""
import math

from ardupilot_msgs.msg import Status
from drone_mission.core.safety import (critical_reason, minimum_range,
                                       SafetyConfig, sector_minimum, valid_ranges)
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from . import common

DEFAULTS = {
    'check_period': 0.1,
    'moving_speed': 0.05,
    **{name: value.default
       for name, value in SafetyConfig.__dataclass_fields__.items()},
}


class SafetyMonitor(Node):

    def __init__(self):
        super().__init__('safety_monitor')
        params = common.declare(self, DEFAULTS)
        self._moving_speed = params['moving_speed']
        self._config = SafetyConfig(**{
            name: params[name] for name in SafetyConfig.__dataclass_fields__})
        self._transforms = common.TransformReader(self)
        self._scan = None
        self._command = (0.0, 0.0)
        self._received = {'scan': None, 'odometry': None, 'status': None}
        self.create_subscription(LaserScan, '/scan', self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry',
                                 lambda _: self._mark('odometry'), 10)
        self.create_subscription(Status, '/ap/v1/status',
                                 lambda _: self._mark('status'), 10)
        self.create_subscription(TwistStamped, '/ap/v1/cmd_vel', self._on_command, 10)
        self._safety_pub = self.create_publisher(String, common.SAFETY_TOPIC, 10)
        self.create_timer(params['check_period'], self._check)

    def _mark(self, name):
        self._received[name] = common.seconds(self)

    def _on_scan(self, message):
        self._scan = message
        self._mark('scan')

    def _on_command(self, message):
        self._command = (message.twist.linear.x, message.twist.linear.y)

    def _check(self):
        now = common.seconds(self)
        ages = {name: None if stamp is None else now - stamp
                for name, stamp in self._received.items()}
        pose = self._transforms.lookup()
        ages['tf'] = now - pose[2] if pose else None
        nearest = ahead = math.inf
        if self._scan is not None:
            scan = self._scan
            nearest = minimum_range(scan.ranges, scan.range_min, scan.range_max)
            if pose and math.hypot(*self._command) > self._moving_speed:
                ahead = self._range_ahead(scan, pose[1])
        self._safety_pub.publish(common.to_json(
            critical=critical_reason(ages, nearest, self._config),
            obstacle_close=ahead < self._config.stop_distance,
            nearest=nearest if math.isfinite(nearest) else None))

    def _range_ahead(self, scan, quaternion):
        x, y, z, w = quaternion
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment + yaw
        valid = valid_ranges(ranges, scan.range_min, scan.range_max)
        return sector_minimum(angles[valid], ranges[valid],
                              math.atan2(self._command[1], self._command[0]),
                              self._config.sector_half_angle)


def main():
    common.run_node(SafetyMonitor)
