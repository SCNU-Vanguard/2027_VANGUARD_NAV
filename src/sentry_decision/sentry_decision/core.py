"""2027 mission blackboard and asynchronous behaviour-tree actions (no ROS)."""
from dataclasses import dataclass
import math
from typing import Optional
from .tree import BehaviourTree, Status
from .geometry import inside


@dataclass(frozen=True)
class Match:
    is_play: int
    mode: int
    hp: int
    ammo: int
    outpost_hp: int


@dataclass(frozen=True)
class Output:
    phase: str
    reason: str
    target: Optional[str] = None
    navigation_enabled: bool = False
    speed_multiplier: float = 0.0
    posture: int = 3
    spin: bool = False
    scan: bool = False
    terrain: bool = False
    fire: bool = False


class DecisionEngine:
    def __init__(self, config):
        self.cfg, self.t = config, config['thresholds']
        self.tree = BehaviourTree(config['tree'])
        self.match = self.match_time = None
        self.trusted = False
        self.localization_time = self.pose = self.pose_time = None
        self.enemy_time = self.enemy_seen = None
        self.enemy_visible = self.enemy_aligned = False
        self.odom_time = self.stopped_since = None
        self.nav_idle = False
        self.phase = 'WAIT'
        self.trace = []
        self.output = Output('WAIT', 'startup')
        self.reset_mission()

    def reset_mission(self):
        self.outbound_index = 0
        self.supplying = False
        self.return_route = []
        self.return_index = 0
        self.patrol_index = 0
        self.dwell_until = None
        self.selected = None
        # Breadcrumbs include partial edges, so interruption inside a tunnel retraces
        # the entry instead of treating the unacknowledged exit as already crossed.
        self.breadcrumbs = [self.cfg['supply_point']]

    @staticmethod
    def fresh(stamp, now, timeout):
        return stamp is not None and 0 <= now - stamp <= timeout

    def update_match(self, match, now):
        if match.is_play == 4 and (self.match is None or self.match.is_play != 4):
            self.reset_mission()
            self.enemy_time = self.enemy_seen = None
            self.enemy_visible = self.enemy_aligned = False
        self.match, self.match_time = match, now

    def update_localization(self, trusted, now):
        self.trusted, self.localization_time = trusted, now

    def update_pose(self, x, y, now):
        if all(math.isfinite(v) for v in (x,y)):
            self.pose, self.pose_time = (x,y), now

    def update_enemy(self, visible, aligned, confidence, now):
        self.enemy_time = now
        self.enemy_visible = bool(visible) and math.isfinite(confidence) and confidence >= self.t['enemy_confidence']
        self.enemy_aligned = self.enemy_visible and bool(aligned)
        if self.enemy_visible:
            self.enemy_seen = now

    def update_motion(self, linear, angular, now):
        if not self.fresh(self.odom_time,now,self.t['odom_timeout']):
            self.stopped_since = None
        self.odom_time = now
        stopped = (math.isfinite(linear) and math.isfinite(angular)
                   and abs(linear) <= self.t['stop_linear'] and abs(angular) <= self.t['stop_angular'])
        if not stopped:
            self.stopped_since = None
        elif self.stopped_since is None:
            self.stopped_since = now

    def at(self, name):
        return self.pose is not None and math.dist(self.pose, self.cfg['points'][name][:2]) <= self.t['arrival_radius']

    def reached(self, phase, target):
        if self.selected != (phase,target) or self.phase != phase or not self.at(target):
            return False
        if phase == 'OUTBOUND':
            self.outbound_index += 1
            if self.breadcrumbs[-1] != target:
                self.breadcrumbs.append(target)
        elif phase == 'RETURN_SUPPLY':
            self.return_index += 1
        elif phase == 'PATROL':
            # Anchor the return at the final route point; patrol points lie in one
            # convex fence and have a straight return to this anchor.
            self.dwell_until = self.now + self.t['patrol_dwell']
        else:
            return False
        self.selected = None
        return True

    def _halt(self, action):
        self.trace.append(f'halt:{action}')
        self.selected = None

    def _move(self, phase, target):
        self.selected = (phase,target)
        tunnel = target in self.cfg['tunnel_points']
        # Also slow down the segment leaving a tunnel waypoint in either direction.
        if self.pose:
            tunnel |= any(math.dist(self.pose,self.cfg['points'][p][:2]) < 0.8 for p in self.cfg['tunnel_points'])
        speed = self.t['tunnel_speed_multiplier'] if tunnel else self.t['default_speed_multiplier']
        self.output = Output(phase, 'navigate', target, True, speed, terrain=tunnel)
        return Status.RUNNING

    def _resupply(self):
        if self.return_index < len(self.return_route):
            return self._move('RETURN_SUPPLY', self.return_route[self.return_index])
        if not self.at(self.cfg['supply_point']):
            # Wait for a Nav2 success even if pose enters the tolerance transiently.
            self.return_route.append(self.cfg['supply_point'])
            return self._move('RETURN_SUPPLY', self.cfg['supply_point'])
        self.selected = None
        self.output = Output('RESUPPLY', 'waiting_for_hp_and_ammo')
        return Status.RUNNING

    def _engage(self):
        self.selected = None
        observed = self.fresh(self.enemy_time,self.now,self.t['enemy_timeout']) and self.enemy_visible
        stopped = (self.fresh(self.odom_time,self.now,self.t['odom_timeout'])
                   and self.stopped_since is not None
                   and self.now-self.stopped_since >= self.t['stop_settle_time'])
        fire = observed and self.enemy_aligned and stopped and self.nav_idle and self.match.ammo > 0
        reason = ('simulation_fire_ready' if fire else 'stopping_or_aiming') if observed else 'target_lost_hold'
        self.output = Output('ENGAGE', reason, fire=fire)
        return Status.RUNNING

    def _outbound(self):
        return self._move('OUTBOUND',self.cfg['outbound'][self.outbound_index])

    def _patrol(self):
        if not inside(self.pose,self.cfg['patrol']['polygon'],self.cfg['patrol']['boundary_margin']):
            self.selected = None
            self.output = Output('SAFE_HOLD','outside_patrol_boundary')
            return Status.RUNNING
        if self.dwell_until is not None:
            if self.now < self.dwell_until:
                self.selected = None
                self.output = Output('PATROL','patrol_dwell')
                return Status.RUNNING
            self.dwell_until = None
            self.patrol_index = (self.patrol_index+1) % len(self.cfg['patrol']['points'])
        return self._move('PATROL',self.cfg['patrol']['points'][self.patrol_index])

    def step(self, now, match_timeout=1.0, localization_timeout=1.0,
             pose_timeout=0.5, require_localization=True):
        self.now, self.trace = now, []
        reason = None
        if not self.fresh(self.match_time,now,match_timeout):
            reason = 'match_missing_or_stale'
        elif self.match.is_play != 4:
            reason = 'match_not_running'
        elif require_localization and (not self.trusted or not self.fresh(self.localization_time,now,localization_timeout)):
            reason = 'localization_untrusted_or_stale'
        elif not self.fresh(self.pose_time,now,pose_timeout):
            reason = 'map_pose_missing_or_stale'
        if reason:
            self.tree.halt(self._halt)
            self.selected = None
            self.phase = 'WAIT' if reason == 'match_not_running' else 'SAFE_HOLD'
            return Output(self.phase,reason)
        low = self.match.hp <= self.t['supply_hp'] or self.match.ammo < self.t['supply_ammo']
        ready = self.match.hp >= self.t['exit_hp'] and self.match.ammo >= self.t['exit_ammo']
        if not self.supplying and low:
            self.supplying = True
            self.return_route = list(reversed(self.breadcrumbs))
            # Already-at breadcrumbs may be skipped ONLY while selecting the route;
            # each actual traversed segment still needs an action success.
            while self.return_route and self.at(self.return_route[0]):
                self.return_route.pop(0)
            self.return_index = 0
        if self.supplying and ready and self.return_index == len(self.return_route) and self.at(self.cfg['supply_point']):
            self.reset_mission()
        conditions = {
            'supply_required':lambda:self.supplying,
            'enemy_present':lambda:self.fresh(self.enemy_seen,now,self.t['enemy_lost_hold']),
            'outbound_pending':lambda:self.outbound_index < len(self.cfg['outbound'])}
        self.tree.tick(conditions,{'resupply':self._resupply,'engage':self._engage,
                       'outbound':self._outbound,'patrol':self._patrol,
                       'hold':lambda:Status.RUNNING},self.trace,self._halt)
        self.phase = self.output.phase
        return self.output
