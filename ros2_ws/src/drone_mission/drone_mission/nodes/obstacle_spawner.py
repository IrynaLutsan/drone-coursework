"""creates static and dynamic scenario obstacles in gazebo"""
import random
import subprocess

from drone_mission.core.obstacle_placement import choose_position, PlacementRules
from drone_mission.core.mission_fsm import State
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from std_msgs.msg import String

from . import common
from .planner_node import DEFAULTS as PLANNER_DEFAULTS, make_planning_service

DEFAULTS = {
    **PLANNER_DEFAULTS,
    'world': 'maze',
    # flat list [x1, y1, ...], [0.0] means none
    'static_obstacles': [0.0],
    'dynamic_enabled': False,
    'dynamic_from_target': 1,
    # -1 gives a new position every time
    'dynamic_seed': -1,
    'dynamic_position': [0.0],
    'obstacle_size': 0.3,
    'obstacle_height': 3.0,
}

MODEL = (
    '<sdf version="1.9"><model name="{name}"><static>true</static>'
    '<pose>{x} {y} {z} 0 0 0</pose><link name="link">'
    '<collision name="collision"><geometry><box><size>{s} {s} {h}</size></box>'
    '</geometry></collision><visual name="visual"><geometry><box>'
    '<size>{s} {s} {h}</size></box></geometry><material><ambient>{color}</ambient>'
    '<diffuse>{color}</diffuse></material></visual></link></model></sdf>')
STATIC_COLOR = '0.1 0.3 0.9 1'
DYNAMIC_COLOR = '0.9 0.1 0.1 1'


class ObstacleSpawner(Node):

    def __init__(self):
        super().__init__('obstacle_spawner')
        self._params = common.declare(self, DEFAULTS)
        self._rules = PlacementRules(size=self._params['obstacle_size'])
        self._service = make_planning_service(self._params)
        seed = self._params['dynamic_seed']
        self._random = random.Random(None if seed < 0 else seed)
        self._transforms = common.TransformReader(self)
        self._grid = self._plan = self._state = None
        self._tried_plan = None
        self._pending_dynamic = self._params['dynamic_enabled']
        self.done = False
        self.create_subscription(OccupancyGrid, common.FUSED_MAP_TOPIC,
                                 self._on_grid, common.LATCHED)
        self.create_subscription(String, common.PLAN_TOPIC, self._on_plan, 10)
        self.create_subscription(String, common.STATE_TOPIC, self._on_state, 10)
        self._scenario_pub = self.create_publisher(
            String, common.SCENARIO_TOPIC, common.LATCHED)
        self._event_pub = self.create_publisher(String, common.EVENT_TOPIC, 10)
        self._spawn_static()

    def _spawn_static(self):
        values = self._params['static_obstacles']
        created = [self._spawn(f'static_{index}', position, STATIC_COLOR)
                   for index, position in enumerate(zip(values[::2], values[1::2]))]
        if not all(created):
            self.get_logger().error('Статичну перешкоду не створено, політ заборонено')
        self._scenario_pub.publish(common.to_json(ready=all(created)))

    def _on_grid(self, message):
        self._grid = common.grid_from_message(message)

    def _on_plan(self, message):
        plan = common.from_json(message)
        if plan['found']:
            self._plan = plan

    def _on_state(self, message):
        self._state = common.from_json(message)
        self.done = self._state['state'] == State.FINISHED.value
        if (self._pending_dynamic and self._state['state'] == State.FOLLOWING.value
                and self._state['target_index'] + 1 >= self._params['dynamic_from_target']
                and self._plan and self._plan['plan_id'] == self._state['plan_id']
                and self._tried_plan != self._plan['plan_id']
                and self._grid is not None):
            self._tried_plan = self._plan['plan_id']
            self._spawn_dynamic()

    def _spawn_dynamic(self):
        position = self._dynamic_position()
        if position is None:
            self.get_logger().info('На цьому відрізку немає допустимого місця')
            return
        self._pending_dynamic = not self._spawn('dynamic_0', position, DYNAMIC_COLOR)
        if not self._pending_dynamic:
            self._event_pub.publish(common.to_json(
                event='dynamic_obstacle', time=common.seconds(self), position=position))

    def _dynamic_position(self):
        fixed = self._params['dynamic_position']
        if len(fixed) == 2:
            return tuple(fixed)
        pose = self._transforms.lookup()
        if pose is None:
            return None
        targets = [tuple(t) for t in self._state['targets']]
        return choose_position(
            self._grid, [tuple(p) for p in self._plan['points']], pose[0][:2],
            targets[self._state['target_index']:], self._service, self._rules,
            self._random)

    def _spawn(self, name, position, color):
        height = self._params['obstacle_height']
        model = MODEL.format(name=name, x=position[0], y=position[1], z=height / 2,
                             s=self._params['obstacle_size'], h=height, color=color)
        request = 'sdf: "{}"'.format(model.replace('"', '\\"'))
        try:
            result = subprocess.run(
                ['gz', 'service', '-s', f"/world/{self._params['world']}/create",
                 '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
                 '--timeout', '10000', '--req', request],
                capture_output=True, text=True, timeout=20, check=False)
        except subprocess.TimeoutExpired:
            return False
        created = 'data: true' in result.stdout
        self.get_logger().info(
            f'Перешкода {name} ({position[0]:.2f}; {position[1]:.2f}): '
            f"{'створено' if created else 'помилка ' + result.stderr.strip()}")
        return created


def main():
    common.run_node(ObstacleSpawner)
