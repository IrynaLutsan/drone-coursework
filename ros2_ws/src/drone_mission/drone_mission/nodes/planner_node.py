"""plans paths on the slam map merged with lidar data and watches for blockage"""
import time

from drone_mission.core.geometry import rotate_by_quaternion
from drone_mission.core.grid_map import blocked_mask
from drone_mission.core.path_planning import PathPlanningService, path_is_blocked
from drone_mission.core.planners import create_planner
from drone_mission.core.safety import valid_ranges
from drone_mission.core.scan_overlay import ScanOverlay
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from . import common

DEFAULTS = {
    'algorithm': 'astar',
    'heuristic': 'manhattan',
    'connectivity': 4,
    'heuristic_weight': 1.0,
    'unknown_cost': 3.0,
    'clearance': 0.8,
    'smoothing': 'until_stable',
    'blocked_clearance': 0.6,
    'min_obstacle_height': 0.5,
    'map_publish_period': 1.0,
}


def make_planning_service(params):
    planner = create_planner(
        params['algorithm'], heuristic=params['heuristic'],
        connectivity=params['connectivity'], weight=params['heuristic_weight'],
        unknown_cost=params['unknown_cost'])
    return PathPlanningService(planner, params['clearance'], params['smoothing'])


class PlannerNode(Node):

    def __init__(self):
        super().__init__('planner')
        self._params = common.declare(self, DEFAULTS)
        self._service = make_planning_service(self._params)
        self._overlay = ScanOverlay()
        self._transforms = common.TransformReader(self)
        self._map = None
        self._active = None

        self.create_subscription(OccupancyGrid, '/map', self._on_map, common.LATCHED)
        self.create_subscription(LaserScan, '/scan', self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(String, common.GOAL_TOPIC, self._on_goal, 10)
        self._plan_pub = self.create_publisher(String, common.PLAN_TOPIC, 10)
        self._path_pub = self.create_publisher(Path, common.PATH_TOPIC, common.LATCHED)
        self._blocked_pub = self.create_publisher(String, common.BLOCKED_TOPIC, 10)
        self._fused_pub = self.create_publisher(
            OccupancyGrid, common.FUSED_MAP_TOPIC, common.LATCHED)
        self._planning_pub = self.create_publisher(
            OccupancyGrid, common.PLANNING_MAP_TOPIC, common.LATCHED)
        self.create_timer(self._params['map_publish_period'], self._publish_maps)

    def _on_map(self, message):
        self._map = common.grid_from_message(message)

    def _on_scan(self, scan):
        if self._map is None:
            return
        pose = self._transforms.lookup(scan.header.frame_id, scan.header.stamp)
        if pose is None:
            pose = self._transforms.lookup(scan.header.frame_id)
        if pose is None:
            return
        position, quaternion, _ = pose
        ranges = np.array(scan.ranges)
        angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
        valid = valid_ranges(ranges, scan.range_min, scan.range_max)
        # a beam without a return means free space up to the maximum range
        reach = np.where(valid, ranges, np.where(np.isposinf(ranges), scan.range_max, 0.0))
        local = np.stack([reach * np.cos(angles), reach * np.sin(angles),
                          np.zeros(len(ranges))], axis=1)
        points = rotate_by_quaternion(local, quaternion) + np.array(position)
        offsets = points[:, :2] - np.array(position[:2])
        hits = points[valid & (points[:, 2] > self._params['min_obstacle_height'])]
        usable = reach > 0.0
        self._overlay.update(
            self._map, position[:2], hits[:, :2],
            np.arctan2(offsets[usable, 1], offsets[usable, 0]),
            np.hypot(offsets[usable, 0], offsets[usable, 1]))
        self._check_active_path(position[:2])

    def _check_active_path(self, position):
        if self._active is None:
            return
        plan_id, points = self._active
        remaining = self._remaining(points, position)
        if path_is_blocked(self._overlay.apply(self._map), remaining,
                           self._params['blocked_clearance']):
            self._active = None
            self.get_logger().warn(f'Шлях {plan_id} заблоковано перешкодою')
            self._blocked_pub.publish(common.to_json(plan_id=plan_id))

    @staticmethod
    def _remaining(points, position):
        best, projection, index = None, points[0], 0
        for i, (a, b) in enumerate(zip(points, points[1:])):
            start, vector = np.array(a), np.array(b) - np.array(a)
            norm = float(vector @ vector)
            ratio = 0.0 if norm == 0 else float(
                np.clip((np.array(position) - start) @ vector / norm, 0, 1))
            point = start + ratio * vector
            gap = float(np.hypot(*(point - np.array(position))))
            if best is None or gap <= best:
                best, projection, index = gap, tuple(point), i
        return [projection, *points[index + 1:]]

    def _on_goal(self, message):
        received = time.perf_counter()
        goal = common.from_json(message)
        pose = self._transforms.lookup()
        if self._map is None or pose is None:
            self._publish_failure(goal['plan_id'], 'no_map_or_transform')
            return
        plan = self._service.plan(self._overlay.apply(self._map), pose[0][:2],
                                  tuple(goal['target']))
        if not plan.found:
            self._publish_failure(goal['plan_id'], plan.reason)
            return
        self._path_pub.publish(self._path_message(plan.points))
        elapsed = (time.perf_counter() - received) * 1000.0
        self._active = (goal['plan_id'], plan.points)
        self._plan_pub.publish(common.to_json(
            plan_id=goal['plan_id'], found=True, reason='ok', points=plan.points,
            planning_ms=elapsed, expanded=plan.expanded, length=plan.length,
            raw_length=plan.raw_length, straight_moves=plan.straight_moves,
            diagonal_moves=plan.diagonal_moves, turns=plan.turns,
            smoothing_passes=plan.smoothing_passes))
        self.get_logger().info(
            f"План {goal['plan_id']}: {plan.length:.2f} м, точок {len(plan.points)}, "
            f'розгорнуто {plan.expanded}, {elapsed:.0f} мс')

    def _publish_failure(self, plan_id, reason):
        self.get_logger().warn(f'План {plan_id} не побудовано: {reason}')
        self._plan_pub.publish(common.to_json(plan_id=plan_id, found=False,
                                              reason=reason, points=[]))

    def _path_message(self, points):
        path = Path()
        path.header.frame_id = common.MAP_FRAME
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped(header=path.header)
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path

    def _publish_maps(self):
        if self._map is None:
            return
        grid = self._overlay.apply(self._map)
        self._fused_pub.publish(self._grid_message(grid, grid.data))
        inflated = np.where(blocked_mask(grid, self._params['clearance']), 100, grid.data)
        self._planning_pub.publish(self._grid_message(grid, inflated))

    def _grid_message(self, grid, data):
        message = OccupancyGrid()
        message.header.frame_id = common.MAP_FRAME
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.resolution = grid.resolution
        message.info.height, message.info.width = grid.shape
        message.info.origin.position.x = grid.origin_x
        message.info.origin.position.y = grid.origin_y
        message.info.origin.orientation.w = 1.0
        message.data = data.astype(np.int8).ravel().tolist()
        return message


def main():
    common.run_node(PlannerNode)
