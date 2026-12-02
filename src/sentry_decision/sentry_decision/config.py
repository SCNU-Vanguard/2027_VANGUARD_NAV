"""Validate the 2027 mission; old 2026 strategy files deliberately fail validation."""
import math
from pathlib import Path
import yaml
from .tree import validate_tree
from .geometry import inside

CONDITIONS = {'supply_required', 'enemy_present', 'outbound_pending'}
ACTIONS = {'resupply', 'engage', 'outbound', 'patrol', 'hold'}


def number(value, name, minimum=0.0, positive=False):
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        raise ValueError(f'{name} must be numeric')
    if not math.isfinite(value) or value < minimum or (positive and value <= minimum):
        raise ValueError(f'Invalid {name}: {value}')
    return float(value)


def load_strategy(path):
    with Path(path).open(encoding='utf-8') as stream:
        cfg = yaml.safe_load(stream)
    if not isinstance(cfg, dict) or cfg.get('schema') != 'rmuc_2027_patrol_v1':
        raise ValueError('Expected rmuc_2027_patrol_v1; legacy decisions are retired')
    points = cfg.get('points')
    if not isinstance(points, dict) or not points:
        raise ValueError('points must be a nonempty mapping')
    for name, pose in points.items():
        if not isinstance(name, str) or not isinstance(pose, list) or len(pose) != 3:
            raise ValueError('Points must contain [x, y, yaw]')
        for value in pose:
            number(value, name, minimum=-float('inf'))
    route = cfg.get('outbound')
    patrol = cfg.get('patrol', {})
    for name, names in [('outbound', route), ('patrol.points', patrol.get('points'))]:
        if not isinstance(names, list) or not names or any(p not in points for p in names):
            raise ValueError(f'{name} must reference existing points')
        if len(set(names)) != len(names):
            raise ValueError(f'{name} must not repeat points')
    if cfg.get('supply_point') not in points:
        raise ValueError('supply_point must exist')
    if cfg['supply_point'] in route:
        raise ValueError('outbound must exclude supply point')
    polygon = patrol.get('polygon')
    if not isinstance(polygon, list) or len(polygon) < 3:
        raise ValueError('patrol.polygon needs at least three vertices')
    for vertex in polygon:
        if not isinstance(vertex, list) or len(vertex) != 2:
            raise ValueError('polygon vertices must be [x,y]')
        for v in vertex:
            number(v, 'polygon', minimum=-float('inf'))
    for a, b in zip(polygon, polygon[1:] + polygon[:1]):
        if math.dist(a, b) < 1e-6:
            raise ValueError('polygon has duplicate vertices')
        for c in polygon:
            if (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0]) < -1e-9:
                raise ValueError('polygon must be convex and counterclockwise')
    area = sum(a[0]*b[1]-a[1]*b[0] for a,b in zip(polygon,polygon[1:]+polygon[:1]))
    if area <= 1e-6:
        raise ValueError('polygon has no area')
    margin = number(patrol.get('boundary_margin'), 'boundary_margin', positive=True)
    for p in patrol['points'] + [route[-1]]:
        if not inside(points[p][:2], polygon, margin):
            raise ValueError(f'{p} outside inset patrol polygon')
    t = cfg.get('thresholds', {})
    for name in ('supply_hp', 'supply_ammo', 'exit_hp', 'exit_ammo', 'arrival_radius',
                 'default_speed_multiplier', 'tunnel_speed_multiplier', 'enemy_timeout',
                 'enemy_lost_hold', 'enemy_confidence', 'stop_linear', 'stop_angular',
                 'stop_settle_time', 'odom_timeout', 'patrol_dwell', 'fire_period',
                 'patrol_plan_timeout'):
        number(t.get(name), name, positive=name not in ('supply_hp','supply_ammo'))
    if t['exit_hp'] <= t['supply_hp'] or t['exit_ammo'] <= t['supply_ammo']:
        raise ValueError('supply recovery needs hysteresis')
    for name in ('default_speed_multiplier','tunnel_speed_multiplier','enemy_confidence'):
        if t[name] > 1:
            raise ValueError(f'{name} must be <= 1')
    if t['enemy_lost_hold'] < t['enemy_timeout']:
        raise ValueError('enemy_lost_hold must cover enemy_timeout')
    if margin <= t['arrival_radius']:
        raise ValueError('boundary_margin must exceed arrival_radius')
    tunnel = cfg.get('tunnel_points')
    if not isinstance(tunnel, list) or any(p not in route for p in tunnel):
        raise ValueError('tunnel_points must be in outbound route')
    validate_tree(cfg.get('tree'), CONDITIONS, ACTIONS)
    # Mission guard branches cannot be reordered below navigation by YAML edits.
    expected = [
        {'sequence':[{'condition':'supply_required'},{'action':'resupply'}]},
        {'sequence':[{'condition':'enemy_present'},{'action':'engage'}]},
        {'sequence':[{'condition':'outbound_pending'},{'action':'outbound'}]},
        {'action':'patrol'}]
    if cfg['tree'] != {'selector': expected}:
        raise ValueError('tree must prioritize resupply, engage, outbound, patrol')
    return cfg
