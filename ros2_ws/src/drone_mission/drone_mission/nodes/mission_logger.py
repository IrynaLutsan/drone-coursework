"""writes events, telemetry, the final map and a summary"""
import csv
import json
import math
from pathlib import Path as FilePath

from drone_mission.core.metrics import MissionMetrics
from drone_mission.core.mission_fsm import State
from drone_mission.core.safety import minimum_range
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from . import common

DEFAULTS = {'output_dir': 'results/last', 'label': 'mission',
            'telemetry_period': 0.2, 'finish_delay': 1.0,
            'dynamic_enabled': False}
GROUND_STATES = {State.WAITING_SYSTEM.value, State.PREARM.value,
                 State.SETTING_GUIDED.value, State.ARMING.value, State.FINISHED.value}


class MissionLogger(Node):

    def __init__(self):
        super().__init__('mission_logger')
        params = common.declare(self, DEFAULTS)
        self._label = params['label']
        self._finish_delay = params['finish_delay']
        self._dynamic_expected = params['dynamic_enabled']
        self._directory = FilePath(params['output_dir'])
        self._directory.mkdir(parents=True, exist_ok=True)
        self._events = open(self._directory / 'events.jsonl', 'w', encoding='utf-8')
        self._telemetry = open(self._directory / 'telemetry.csv', 'w', newline='',
                               encoding='utf-8')
        self._writer = csv.writer(self._telemetry)
        self._writer.writerow(['time', 'state', 'x', 'y', 'z', 'speed', 'nearest'])
        self._metrics = MissionMetrics()
        self._odometry = self._state = self._grid = None
        self._nearest = math.inf
        self._finished_at = None
        self.done = False
        self.create_subscription(Odometry, '/odometry', self._on_odometry, 50)
        self.create_subscription(LaserScan, '/scan', self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(String, common.PLAN_TOPIC, self._on_plan, 10)
        self.create_subscription(String, common.EVENT_TOPIC, self._on_event, 50)
        self.create_subscription(String, common.STATE_TOPIC, self._on_state, 10)
        self.create_subscription(OccupancyGrid, common.FUSED_MAP_TOPIC,
                                 self._on_grid, common.LATCHED)
        self.create_timer(params['telemetry_period'], self._write_telemetry)

    @property
    def _airborne(self):
        return self._state is not None and self._state['state'] not in GROUND_STATES

    def _on_odometry(self, message):
        self._odometry = message
        if self._airborne:
            position = message.pose.pose.position
            self._metrics.add_position((position.x, position.y),
                                       common.horizontal_speed(message))

    def _on_scan(self, message):
        self._nearest = minimum_range(message.ranges, message.range_min,
                                      message.range_max)
        if self._airborne and self._odometry.pose.pose.position.z > 1.0:
            self._metrics.add_range(self._nearest)

    def _on_grid(self, message):
        self._grid = common.grid_from_message(message)

    def _on_plan(self, message):
        plan = common.from_json(message)
        if plan['found']:
            self._metrics.add_plan(plan)
        self._write_event({'event': 'plan', 'time': common.seconds(self), **plan})

    def _on_event(self, message):
        event = common.from_json(message)
        if event.get('state') == State.TAKING_OFF.value:
            self._metrics.started = event['time']
        elif event.get('state') == State.FINISHED.value:
            self._metrics.finished = event['time']
        elif event['event'] == 'target_reached':
            self._metrics.errors.append(event['error'])
        elif event['event'] == 'dynamic_obstacle':
            self._metrics.dynamic_obstacle = event['position']
        self._write_event(event)

    def _on_state(self, message):
        self._state = common.from_json(message)
        if self._state['state'] != State.FINISHED.value:
            return
        now = common.seconds(self)
        if self._finished_at is None:
            self._finished_at = now
        elif now - self._finished_at > self._finish_delay and not self.done:
            self._save_summary()
            self.done = True

    def _write_event(self, event):
        self._events.write(json.dumps(event, ensure_ascii=False) + '\n')
        self._events.flush()

    def _write_telemetry(self):
        if self._odometry is None or self._state is None:
            return
        position = self._odometry.pose.pose.position
        self._writer.writerow([
            f'{common.seconds(self):.2f}', self._state['state'],
            f'{position.x:.3f}', f'{position.y:.3f}', f'{position.z:.3f}',
            f'{common.horizontal_speed(self._odometry):.3f}', f'{self._nearest:.3f}'])

    def _save_summary(self):
        self._metrics.replans = self._state['replans']
        self._metrics.success = self._state['success']
        self._metrics.failure = self._state['failure']
        if self._dynamic_expected and self._metrics.dynamic_obstacle is None:
            # without the obstacle the scenario was not tested
            self._metrics.success = False
            self._metrics.failure = self._metrics.failure or 'no_dynamic_obstacle'
        summary = {'label': self._label, **self._metrics.summary()}
        (self._directory / 'summary.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        if self._grid is not None:
            np.savez_compressed(
                self._directory / 'map.npz', data=self._grid.data,
                resolution=self._grid.resolution,
                origin=(self._grid.origin_x, self._grid.origin_y))
        self.get_logger().info(f'Підсумок: {summary}')

    def destroy_node(self):
        self._events.close()
        self._telemetry.close()
        super().destroy_node()


def main():
    common.run_node(MissionLogger)
