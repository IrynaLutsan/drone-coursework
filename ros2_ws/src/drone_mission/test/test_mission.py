import math
import random

from conftest import empty_grid
from drone_mission.core.geometry import distance
from drone_mission.core.metrics import MissionMetrics
from drone_mission.core.mission_fsm import (Action, FsmConfig, MissionFsm,
                                            Observation, State)
from drone_mission.core.obstacle_placement import (choose_position, PlacementRules,
                                                   point_along)
from drone_mission.core.path_planning import PathPlanningService
from drone_mission.core.planners import create_planner
from drone_mission.core.route import Route
import pytest

ROUTE = Route.from_flat([1, 0, 2, 0, 3, 0, 4, 0])


class World:
    def __init__(self, **config):
        self.fsm = MissionFsm(ROUTE, FsmConfig(**config))
        self.obs = Observation(time=0.0, system_ready=True, position=(0.0, 0.0))
        self.actions = []
        self.refuse = set()
        self.plan_found = True

    def step(self, dt=0.5, **changes):
        self.obs.time += dt
        for name, value in changes.items():
            setattr(self.obs, name, value)
        before = self.fsm.state
        action = self.fsm.update(self.obs)
        if self.fsm.state is not before:
            self.obs.reply = None
        if action:
            self.actions.append(action)
            self.obs.reply = action not in self.refuse
        if action is Action.ARM and self.obs.reply:
            self.obs.armed = True
        elif action is Action.TAKE_OFF and self.obs.reply:
            self.obs.flying, self.obs.altitude = True, 2.0
        elif action is Action.REQUEST_PATH:
            self.obs.plan_id = self.fsm.plan_id
            self.obs.plan_found = self.plan_found
            self.obs.plan_reason = 'ok' if self.plan_found else 'no_path'
            self.obs.path_blocked = False
        elif action is Action.LAND and self.obs.reply:
            self.obs.flying = self.obs.armed = False
        return action

    def run_to(self, state, limit=400, **changes):
        for _ in range(limit):
            if self.fsm.state is state:
                return
            self.step(**changes)
        raise AssertionError(f'{state} не досягнуто, зараз {self.fsm.state}')

    def fly(self):
        for _ in range(400):
            if self.fsm.state is State.FINISHED:
                return
            if self.fsm.state is State.FOLLOWING:
                self.obs.position = self.fsm.target
            self.step()


def test_full_mission_succeeds():
    world = World()
    world.fly()
    assert world.fsm.succeeded and world.fsm.replans == 0
    assert world.actions[:4] == [Action.CHECK_PREARM, Action.SET_GUIDED,
                                 Action.ARM, Action.TAKE_OFF]
    assert world.actions.count(Action.REQUEST_PATH) == 4
    assert world.actions[-1] is Action.LAND
    reached = [e for e in world.fsm.pop_events() if e['event'] == 'target_reached']
    assert [e['index'] for e in reached] == [1, 2, 3, 4]
    assert world.fsm.pop_events() == []
    assert world.step() is None


def test_targets_are_relative_to_actual_start():
    world = World()
    world.run_to(State.FOLLOWING, position=(0.5, -0.2))
    assert world.fsm.targets[0] == (1.5, -0.2)


def test_blocked_path_stops_then_replans():
    world = World()
    world.run_to(State.FOLLOWING)
    old_plan = world.fsm.plan_id
    world.step(path_blocked=True, speed=0.4)
    assert world.fsm.state is State.STOPPING
    world.step()
    assert world.fsm.state is State.STOPPING
    assert world.step(speed=0.0) is Action.REQUEST_PATH
    assert world.fsm.plan_id == old_plan + 1 and world.fsm.replans == 1
    world.fly()
    assert world.fsm.succeeded


def test_lidar_obstacle_also_stops():
    world = World()
    world.run_to(State.FOLLOWING)
    world.step(obstacle_close=True)
    assert world.fsm.state is State.STOPPING


def test_lands_when_no_path_found_in_time():
    world = World(planning_timeout=10.0)
    world.plan_found = False
    world.run_to(State.FINISHED)
    assert world.fsm.failure == 'planning_timeout:no_path'
    assert Action.LAND in world.actions and not world.fsm.succeeded
    assert 4 <= world.actions.count(Action.REQUEST_PATH) <= 6


@pytest.mark.parametrize('changes, failure', [
    ({'critical': 'data_lost:scan'}, 'data_lost:scan'),
    ({'armed': False}, 'unexpected_disarm'),
    ({'altitude': 2.6}, 'altitude_deviation'),
    ({'altitude': 1.4}, 'altitude_deviation')])
def test_aborts_in_flight(changes, failure):
    world = World()
    world.run_to(State.FOLLOWING)
    assert world.step(**changes) is Action.LAND
    assert world.fsm.failure == failure


@pytest.mark.parametrize('config, failure', [
    ({'segment_timeout': 5.0}, 'segment_timeout'),
    ({'mission_timeout': 5.0}, 'mission_timeout')])
def test_flight_timeouts(config, failure):
    world = World(**config)
    world.run_to(State.FINISHED)
    assert world.fsm.failure == failure


def test_system_timeout_without_arming():
    world = World(system_timeout=3.0)
    world.run_to(State.FINISHED, system_ready=False)
    assert world.fsm.failure == 'system_timeout' and world.actions == []


def test_rejected_arm_is_retried_then_fails_on_ground():
    world = World(service_timeout=10.0)
    world.refuse = {Action.ARM}
    world.run_to(State.FINISHED)
    assert world.fsm.failure == 'arm_rejected'
    assert world.actions.count(Action.ARM) > 1
    assert Action.TAKE_OFF not in world.actions


def test_takeoff_timeout_lands():
    world = World(takeoff_timeout=5.0)
    world.refuse = {Action.TAKE_OFF}
    world.run_to(State.FINISHED)
    assert world.fsm.failure == 'takeoff_timeout' and world.actions[-1] is Action.LAND


def test_landing_rejection_is_retried_until_timeout():
    world = World(landing_timeout=9.0)
    world.run_to(State.FOLLOWING)
    world.refuse = {Action.LAND}
    world.run_to(State.FINISHED, critical='critical_distance')
    assert world.fsm.failure == 'critical_distance'
    assert world.actions.count(Action.LAND) > 2


def test_drift_after_stop_requests_new_path():
    world = World()
    world.run_to(State.FOLLOWING)
    world.step(position=(0.85, 0.0))
    assert world.fsm.state is State.SETTLING
    world.run_to(State.PLANNING, position=(0.7, 0.0))
    assert world.fsm.target_index == 0


def test_metrics_summary():
    metrics = MissionMetrics(started=10.0, finished=70.5, success=True)
    plan = {'length': 5.0, 'raw_length': 6.0, 'planning_ms': 20.0, 'expanded': 100,
            'straight_moves': 60, 'diagonal_moves': 0, 'turns': 1}
    metrics.add_plan(plan)
    metrics.add_plan({**plan, 'planning_ms': 40.0})
    for x in (0.0, 0.001, 0.5, 1.0):
        metrics.add_position((x, 0.0), speed=x)
    metrics.add_range(1.2)
    metrics.add_range(0.9)
    metrics.errors += [0.1, 0.2]
    summary = metrics.summary()
    assert summary['planned_length_m'] == 10.0 and summary['travelled_m'] == 1.0
    assert summary['planning_mean_ms'] == 30.0 and summary['expanded_cells'] == 200
    assert summary['duration_s'] == 60.5 and summary['min_range_m'] == 0.9
    assert summary['mean_error_m'] == 0.15 and summary['max_speed_mps'] == 1.0


def test_empty_metrics_summary():
    summary = MissionMetrics().summary()
    assert summary['duration_s'] is None and summary['min_range_m'] is None
    assert summary['mean_error_m'] is None and summary['planning_mean_ms'] is None


def test_point_along():
    path = [(0, 0), (2, 0), (2, 2)]
    assert point_along(path, 3.0) == (2, 1)
    assert point_along(path, 99.0) == (2, 2)


def test_random_obstacle_is_on_path_and_leaves_bypass(maze):
    service = PathPlanningService(create_planner('astar'), 0.8)
    start = (0.0, 0.0)
    targets = [(5.2, 1.1), (4.0, 0.8)]
    path = service.plan(maze, start, targets[0]).points
    rules = PlacementRules()
    for seed in range(5):
        center = choose_position(maze, path, start, targets, service, rules,
                                 random.Random(seed))
        assert distance(center, start) >= rules.min_drone_distance
        assert all(distance(center, t) >= rules.min_target_distance for t in targets)
        assert abs(math.dist(path[0], center) + math.dist(center, path[-1])
                   - math.dist(path[0], path[-1])) < 0.1


def test_no_place_for_obstacle():
    service = PathPlanningService(create_planner('astar'), 0.5, map_margin=0.0)
    rules = PlacementRules(attempts=5)
    corridor = empty_grid(16, 100, 0.1)
    corridor = corridor.with_occupied([(row, col) for row in (0, 15) for col in range(100)])
    goal = (9.0, 0.8)
    path = [(1.0, 0.8), goal]
    assert choose_position(corridor, path, path[0], [goal], service, rules,
                           random.Random(1)) is None
    near = [(1.0, 0.8), (2.0, 0.8)]
    assert choose_position(corridor, near, near[0], [near[1]], service,
                           rules, random.Random(1)) is None
    on_wall = [(1.0, 0.05), (9.0, 0.05)]
    assert choose_position(corridor, on_wall, on_wall[0], [], service, rules,
                           random.Random(1)) is None
