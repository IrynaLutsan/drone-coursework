"""publishes velocity commands while the mission is in flight"""
from drone_mission.core.mission_fsm import AIRBORNE_STATES, State
from drone_mission.core.path_tracking import PathTracker, TrackingConfig
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import String

from . import common

DEFAULTS = {
    'cruise_altitude': 2.0,
    'altitude_gain': 0.5,
    'max_vertical_speed': 0.3,
    'command_period': 0.1,
    'state_timeout': 2.0,
    **{name: value.default
       for name, value in TrackingConfig.__dataclass_fields__.items()},
}
FLIGHT_STATES = {state.value for state in AIRBORNE_STATES}


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')
        self._params = common.declare(self, DEFAULTS)
        self._config = TrackingConfig(**{
            name: self._params[name] for name in TrackingConfig.__dataclass_fields__})
        self._transforms = common.TransformReader(self)
        self._tracker = None
        self._plan_id = None
        self._state = None
        self._state_time = None
        self.done = False
        self.create_subscription(String, common.PLAN_TOPIC, self._on_plan, 10)
        self.create_subscription(String, common.STATE_TOPIC, self._on_state, 10)
        self._command_pub = self.create_publisher(TwistStamped, '/ap/v1/cmd_vel', 10)
        self.create_timer(self._params['command_period'], self._step)

    def _on_plan(self, message):
        plan = common.from_json(message)
        if plan['found']:
            self._tracker = PathTracker(self._config, plan['points'])
            self._plan_id = plan['plan_id']

    def _on_state(self, message):
        self._state = common.from_json(message)
        self._state_time = common.seconds(self)
        self.done = self._state['state'] == State.FINISHED.value

    def _step(self):
        if self._state is None or self._state['state'] not in FLIGHT_STATES:
            return
        pose = self._transforms.lookup()
        fresh = common.seconds(self) - self._state_time <= self._params['state_timeout']
        velocity = (0.0, 0.0)
        # a plan with an old id is never executed
        if (pose and fresh and self._tracker
                and self._state['state'] == State.FOLLOWING.value
                and self._plan_id == self._state['plan_id']):
            velocity = self._tracker.command(pose[0][:2])
        self._publish(velocity, pose)

    def _publish(self, velocity, pose):
        command = TwistStamped()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = common.MAP_FRAME
        command.twist.linear.x, command.twist.linear.y = map(float, velocity)
        if pose:
            limit = self._params['max_vertical_speed']
            climb = self._params['altitude_gain'] * (
                self._params['cruise_altitude'] - pose[0][2])
            command.twist.linear.z = max(-limit, min(limit, climb))
        self._command_pub.publish(command)


def main():
    common.run_node(PathFollower)
