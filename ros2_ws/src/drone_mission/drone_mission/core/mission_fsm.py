"""mission state machine, independent of ros"""
from dataclasses import dataclass, field
from enum import Enum

from .geometry import distance


class State(Enum):
    WAITING_SYSTEM = 'WAITING_SYSTEM'
    PREARM = 'PREARM'
    SETTING_GUIDED = 'SETTING_GUIDED'
    ARMING = 'ARMING'
    TAKING_OFF = 'TAKING_OFF'
    PLANNING = 'PLANNING'
    FOLLOWING = 'FOLLOWING'
    STOPPING = 'STOPPING'
    SETTLING = 'SETTLING'
    LANDING = 'LANDING'
    FINISHED = 'FINISHED'


class Action(Enum):
    CHECK_PREARM = 'CHECK_PREARM'
    SET_GUIDED = 'SET_GUIDED'
    ARM = 'ARM'
    TAKE_OFF = 'TAKE_OFF'
    REQUEST_PATH = 'REQUEST_PATH'
    LAND = 'LAND'


AIRBORNE_STATES = frozenset({State.PLANNING, State.FOLLOWING, State.STOPPING,
                             State.SETTLING})
# state: (service action, next state)
SERVICE_STEPS = {
    State.PREARM: (Action.CHECK_PREARM, State.SETTING_GUIDED),
    State.SETTING_GUIDED: (Action.SET_GUIDED, State.ARMING),
    State.ARMING: (Action.ARM, State.TAKING_OFF),
}


@dataclass(frozen=True)
class FsmConfig:
    tolerance: float = 0.20
    takeoff_altitude: float = 2.0
    altitude_fraction: float = 0.95
    max_altitude_error: float = 0.5
    stopped_speed: float = 0.08
    settle_time: float = 1.0
    retry_period: float = 2.0
    system_timeout: float = 300.0
    service_timeout: float = 120.0
    takeoff_timeout: float = 60.0
    planning_timeout: float = 30.0
    segment_timeout: float = 180.0
    mission_timeout: float = 900.0
    landing_timeout: float = 90.0


@dataclass
class Observation:
    time: float
    system_ready: bool = False
    armed: bool = False
    flying: bool = False
    altitude: float = 0.0
    speed: float = 0.0
    position: tuple = None
    reply: bool = None
    plan_id: int = 0
    plan_found: bool = False
    plan_reason: str = ''
    path_blocked: bool = False
    obstacle_close: bool = False
    critical: str = ''


@dataclass
class MissionFsm:
    route: object
    config: FsmConfig
    state: State = State.WAITING_SYSTEM
    targets: list = field(default_factory=list)
    target_index: int = 0
    plan_id: int = 0
    replans: int = 0
    failure: str = ''
    events: list = field(default_factory=list)
    _entered: float = None
    _requested: float = None
    _started: float = None
    _segment_started: float = None

    @property
    def target(self):
        if self.target_index < len(self.targets):
            return self.targets[self.target_index]
        return None

    @property
    def succeeded(self):
        return (self.state is State.FINISHED and not self.failure
                and bool(self.targets) and self.target_index == len(self.targets))

    def pop_events(self):
        events, self.events = self.events, []
        return events

    def update(self, obs):
        if self._entered is None:
            self._entered = obs.time
        if self.state in AIRBORNE_STATES or self.state is State.TAKING_OFF:
            reason = self._abort_reason(obs)
            if reason:
                return self._abort(reason, obs)
        if self.state in SERVICE_STEPS:
            return self._service_step(obs)
        return getattr(self, '_on_' + self.state.value.lower())(obs)

    def _on_waiting_system(self, obs):
        if obs.system_ready:
            self._enter(State.PREARM, obs)
        elif self._elapsed(obs) > self.config.system_timeout:
            self._finish_on_ground('system_timeout', obs)

    def _service_step(self, obs):
        action, following = SERVICE_STEPS[self.state]
        if obs.reply and self._requested is not None:
            self._enter(following, obs)
            return None
        if self._elapsed(obs) > self.config.service_timeout:
            self._finish_on_ground(f'{action.value.lower()}_rejected', obs)
            # motors may be armed without a confirmed reply
            return Action.LAND if obs.armed else None
        return self._request(action, obs)

    def _on_taking_off(self, obs):
        config = self.config
        if obs.altitude >= config.altitude_fraction * config.takeoff_altitude:
            self.targets = self.route.targets(obs.position)
            self._started = self._segment_started = obs.time
            self._event('takeoff_completed', obs, start=obs.position,
                        targets=self.targets)
            return self._ask_path(obs)
        if self._elapsed(obs) > config.takeoff_timeout:
            return self._abort('takeoff_timeout', obs)
        if obs.reply:
            return None
        return self._request(Action.TAKE_OFF, obs)

    def _on_planning(self, obs):
        if obs.plan_id == self.plan_id and obs.plan_found:
            self._enter(State.FOLLOWING, obs)
            return None
        if self._elapsed(obs) > self.config.planning_timeout:
            return self._abort(f'planning_timeout:{obs.plan_reason}', obs)
        return self._request(Action.REQUEST_PATH, obs)

    def _on_following(self, obs):
        if distance(obs.position, self.target) <= self.config.tolerance:
            self._enter(State.SETTLING, obs)
        elif obs.path_blocked or obs.obstacle_close:
            self.replans += 1
            self._event('path_blocked', obs, replans=self.replans,
                        cause='map' if obs.path_blocked else 'lidar')
            self._enter(State.STOPPING, obs)

    def _on_stopping(self, obs):
        if obs.speed <= self.config.stopped_speed:
            self._event('stopped', obs)
            return self._ask_path(obs)
        return None

    def _on_settling(self, obs):
        settled = (obs.speed <= self.config.stopped_speed
                   and self._elapsed(obs) >= self.config.settle_time)
        if not settled:
            return None
        error = distance(obs.position, self.target)
        if error > self.config.tolerance:
            return self._ask_path(obs)
        self._event('target_reached', obs, index=self.target_index + 1,
                    target=self.target, error=error)
        self.target_index += 1
        self._segment_started = obs.time
        if self.target is None:
            self._enter(State.LANDING, obs)
            return self._request(Action.LAND, obs)
        return self._ask_path(obs)

    def _on_landing(self, obs):
        if not obs.armed or not obs.flying and obs.reply:
            self._enter(State.FINISHED, obs)
            self._event('landed', obs, success=self.succeeded)
            return None
        if self._elapsed(obs) > self.config.landing_timeout:
            self.failure = self.failure or 'landing_timeout'
            self._enter(State.FINISHED, obs)
            return None
        if obs.reply:
            return None
        return self._request(Action.LAND, obs)

    def _on_finished(self, _obs):
        return None

    def _abort_reason(self, obs):
        config = self.config
        if obs.critical:
            return obs.critical
        if self.state is State.TAKING_OFF:
            return ''
        if not obs.armed:
            return 'unexpected_disarm'
        if abs(obs.altitude - config.takeoff_altitude) > config.max_altitude_error:
            # lidar does not see the walls from above
            return 'altitude_deviation'
        if obs.time - self._started > config.mission_timeout:
            return 'mission_timeout'
        if obs.time - self._segment_started > config.segment_timeout:
            return 'segment_timeout'
        return ''

    def _abort(self, reason, obs):
        self.failure = reason
        self._event('aborted', obs, reason=reason)
        self._enter(State.LANDING, obs)
        return self._request(Action.LAND, obs)

    def _finish_on_ground(self, reason, obs):
        self.failure = reason
        self._event('aborted', obs, reason=reason)
        self._enter(State.FINISHED, obs)

    def _ask_path(self, obs):
        self._enter(State.PLANNING, obs)
        self.plan_id += 1
        return self._request(Action.REQUEST_PATH, obs)

    def _request(self, action, obs):
        if (self._requested is not None
                and obs.time - self._requested < self.config.retry_period):
            return None
        self._requested = obs.time
        return action

    def _elapsed(self, obs):
        return obs.time - self._entered

    def _enter(self, state, obs):
        self.state = state
        self._entered = obs.time
        self._requested = None
        self._event('state', obs, state=state.value)

    def _event(self, name, obs, **details):
        self.events.append({'event': name, 'time': obs.time, **details})
