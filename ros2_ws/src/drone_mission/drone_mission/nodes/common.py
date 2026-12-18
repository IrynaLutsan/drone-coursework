"""topics, json messages, transforms and node startup shared by all nodes"""
import json
import math

from drone_mission.core.grid_map import GridMap
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

GOAL_TOPIC = '/mission/goal'
PLAN_TOPIC = '/mission/plan'
PATH_TOPIC = '/mission/path'
BLOCKED_TOPIC = '/mission/path_blocked'
STATE_TOPIC = '/mission/state'
EVENT_TOPIC = '/mission/event'
SAFETY_TOPIC = '/mission/safety'
SCENARIO_TOPIC = '/mission/scenario'
FUSED_MAP_TOPIC = '/mission/fused_map'
MARKERS_TOPIC = '/mission/markers'
PLANNING_MAP_TOPIC = '/mission/planning_map'

MAP_FRAME = 'map'
ODOM_FRAME = 'odom'
BASE_FRAME = 'base_link'

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def to_json(**values):
    return String(data=json.dumps(values, ensure_ascii=False))


def from_json(message):
    return json.loads(message.data)


def declare(node, defaults):
    return {name: node.declare_parameter(name, value).value
            for name, value in defaults.items()}


def seconds(node):
    return node.get_clock().now().nanoseconds * 1e-9


def grid_from_message(message):
    data = np.array(message.data, dtype=np.int8).reshape(
        message.info.height, message.info.width)
    return GridMap(data, message.info.resolution,
                   message.info.origin.position.x, message.info.origin.position.y)


class TransformReader:
    def __init__(self, node):
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, node)

    def lookup(self, frame=BASE_FRAME, stamp=None):
        moment = Time() if stamp is None else Time.from_msg(stamp)
        try:
            result = self._buffer.lookup_transform(MAP_FRAME, frame, moment)
            # slam_toolbox is 2d and keeps z in the map frame near zero, so height comes from odom
            height = self._buffer.lookup_transform(
                ODOM_FRAME, frame, moment).transform.translation.z
        except TransformException:
            return None
        move, turn = result.transform.translation, result.transform.rotation
        stamp = result.header.stamp
        return ((move.x, move.y, height), (turn.x, turn.y, turn.z, turn.w),
                stamp.sec + stamp.nanosec * 1e-9)


def horizontal_speed(odometry):
    velocity = odometry.twist.twist.linear
    return math.hypot(velocity.x, velocity.y)


def run_node(factory):
    rclpy.init()
    node = factory()
    try:
        while rclpy.ok() and not getattr(node, 'done', False):
            rclpy.spin_once(node, timeout_sec=0.2)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
