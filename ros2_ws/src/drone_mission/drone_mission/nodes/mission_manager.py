"""runs the mission state machine through ardupilot services"""
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from drone_mission.core.mission_fsm import (Action, FsmConfig, MissionFsm,
                                            Observation, State)
from drone_mission.core.route import Route
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from . import common

GUIDED_MODE = 4
LAND_MODE = 9

DEFAULTS = {
    'route': [0.0, 0.0],
    'offset_sign': 1,
    'control_period': 0.1,
    'finish_delay': 2.0,
    **{name: value.default for name, value in FsmConfig.__dataclass_fields__.items()},
}


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')
        params = common.declare(self, DEFAULTS)
        self._finish_delay = params['finish_delay']
        config = FsmConfig(**{name: params[name]
                              for name in FsmConfig.__dataclass_fields__})
        self._fsm = MissionFsm(
            Route.from_flat(params['route'], params['offset_sign']), config)
        self._transforms = common.TransformReader(self)
        self.done = False
        self._finished_at = None
        self._status = self._odometry = None
        self._map_ready = self._scenario_ready = False
        self._plan = {'plan_id': 0, 'found': False, 'reason': ''}
        self._blocked_id = 0
        self._safety = None
        self._reply = None
        self._call = 0

        self.create_subscription(Status, '/ap/v1/status', self._on_status, 10)
        self.create_subscription(Odometry, '/odometry', self._on_odometry, 10)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, common.LATCHED)
        self.create_subscription(String, common.PLAN_TOPIC, self._on_plan, 10)
        self.create_subscription(String, common.BLOCKED_TOPIC, self._on_blocked, 10)
        self.create_subscription(String, common.SAFETY_TOPIC, self._on_safety, 10)
        self.create_subscription(String, common.SCENARIO_TOPIC, self._on_scenario,
                                 common.LATCHED)
        self._goal_pub = self.create_publisher(String, common.GOAL_TOPIC, 10)
        self._state_pub = self.create_publisher(String, common.STATE_TOPIC, 10)
        self._event_pub = self.create_publisher(String, common.EVENT_TOPIC, 50)
        self._markers_pub = self.create_publisher(
            MarkerArray, common.MARKERS_TOPIC, common.LATCHED)

        self._prearm = self.create_client(Trigger, '/ap/v1/prearm_check')
        self._mode = self.create_client(ModeSwitch, '/ap/v1/mode_switch')
        self._arm = self.create_client(ArmMotors, '/ap/v1/arm_motors')
        self._takeoff = self.create_client(Takeoff, '/ap/v1/experimental/takeoff')
        self._actions = {
            Action.CHECK_PREARM: lambda: self._invoke(
                self._prearm, Trigger.Request(), lambda r: r.success),
            Action.SET_GUIDED: lambda: self._set_mode(GUIDED_MODE),
            Action.ARM: lambda: self._invoke(
                self._arm, ArmMotors.Request(arm=True), lambda r: r.result),
            Action.TAKE_OFF: lambda: self._invoke(
                self._takeoff, Takeoff.Request(alt=float(config.takeoff_altitude)),
                lambda r: r.status),
            Action.LAND: lambda: self._set_mode(LAND_MODE),
            Action.REQUEST_PATH: self._request_path,
        }
        self.create_timer(params['control_period'], self._step)

    def _on_status(self, message):
        self._status = message

    def _on_odometry(self, message):
        self._odometry = message

    def _on_map(self, _message):
        self._map_ready = True

    def _on_plan(self, message):
        self._plan = common.from_json(message)

    def _on_blocked(self, message):
        self._blocked_id = common.from_json(message)['plan_id']

    def _on_safety(self, message):
        self._safety = common.from_json(message)

    def _on_scenario(self, message):
        self._scenario_ready = common.from_json(message)['ready']

    def _system_ready(self, pose):
        clients = (self._prearm, self._mode, self._arm, self._takeoff)
        return (None not in (self._status, self._odometry, self._safety, pose)
                and self._map_ready and self._scenario_ready
                and not self._safety['critical']
                and all(client.service_is_ready() for client in clients))

    def _observe(self):
        pose = self._transforms.lookup()
        status, safety = self._status, self._safety or {}
        return Observation(
            time=common.seconds(self),
            system_ready=self._system_ready(pose),
            armed=bool(status and status.armed),
            flying=bool(status and status.flying),
            altitude=self._odometry.pose.pose.position.z if self._odometry else 0.0,
            speed=common.horizontal_speed(self._odometry) if self._odometry else 0.0,
            position=pose[0][:2] if pose else None,
            reply=self._reply,
            plan_id=self._plan['plan_id'],
            plan_found=self._plan['found'],
            plan_reason=self._plan['reason'],
            path_blocked=self._blocked_id == self._fsm.plan_id,
            obstacle_close=safety.get('obstacle_close', False),
            critical=safety.get('critical', '') or ('' if pose else 'data_lost:tf'))

    def _step(self):
        obs = self._observe()
        before = self._fsm.state
        action = self._fsm.update(obs)
        if self._fsm.state is not before:
            self._reply = None
            # ignore late replies from the previous state
            self._call += 1
        for event in self._fsm.pop_events():
            self.get_logger().info(str(event))
            self._event_pub.publish(common.to_json(**event))
            if event['event'] == 'takeoff_completed':
                self._publish_markers(event['targets'])
        if action is not None:
            self._actions[action]()
        self._state_pub.publish(common.to_json(
            state=self._fsm.state.value, plan_id=self._fsm.plan_id,
            target_index=self._fsm.target_index, targets=self._fsm.targets,
            replans=self._fsm.replans, success=self._fsm.succeeded,
            failure=self._fsm.failure))
        if self._fsm.state is State.FINISHED:
            self._finished_at = self._finished_at or obs.time
            self.done = obs.time - self._finished_at > self._finish_delay

    def _publish_markers(self, targets):
        markers = []
        for number, (x, y) in enumerate(targets, 1):
            for kind, shift, size in ((Marker.CYLINDER, 0.0, 0.25),
                                      (Marker.TEXT_VIEW_FACING, 0.35, 0.4)):
                marker = Marker(type=kind, id=len(markers), text=f'P{number}')
                marker.header.frame_id = common.MAP_FRAME
                marker.pose.position.x, marker.pose.position.y = x, y + shift
                marker.pose.position.z = 0.1
                marker.pose.orientation.w = 1.0
                marker.scale.x = marker.scale.y = marker.scale.z = size
                marker.color.r, marker.color.a = 0.8, 1.0
                markers.append(marker)
        self._markers_pub.publish(MarkerArray(markers=markers))

    def _request_path(self):
        self._goal_pub.publish(common.to_json(plan_id=self._fsm.plan_id,
                                              target=self._fsm.target))

    def _set_mode(self, mode):
        self._invoke(self._mode, ModeSwitch.Request(mode=mode),
                     lambda r: r.status and r.curr_mode == mode)

    def _invoke(self, client, request, accepted):
        self._call += 1
        call = self._call

        def finish(future):
            if call != self._call:
                return
            try:
                self._reply = bool(accepted(future.result()))
            except Exception as error:
                self.get_logger().error(f'Помилка сервісу: {error}')
                self._reply = False
            if not self._reply:
                self.get_logger().warn(f'ArduPilot відхилив {client.srv_name}')

        client.call_async(request).add_done_callback(finish)


def main():
    common.run_node(MissionManager)
