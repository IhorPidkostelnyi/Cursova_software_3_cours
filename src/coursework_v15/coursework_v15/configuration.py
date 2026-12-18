from copy import deepcopy
from pathlib import Path
import math
import yaml


def load_config(path, speed=None, scenario=None):
    with Path(path).open(encoding='utf-8-sig') as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError('configuration_must_be_mapping')
    config = deepcopy(config)
    if speed is not None and speed > 0:
        config['motion']['max_speed_mps'] = float(speed)
    if scenario:
        config['experiment']['scenario'] = scenario
    planner = config['planner']
    if (planner['algorithm'], planner['heuristic'], planner['neighbors'],
            planner['heuristic_weight']) != ('astar', 'manhattan', 4, 1.0):
        raise ValueError('unsupported_variant_algorithm')
    if len(config['offsets_m']) < 4 or any(len(p) != 2 or
            not all(math.isfinite(x) for x in p) for p in config['offsets_m']):
        raise ValueError('invalid_route')
    if not 0.3 <= config['motion']['max_speed_mps'] <= 1.0:
        raise ValueError('speed_outside_manual_range')
    if config['map']['clearance_m'] < 0.3 or config['map']['control_reserve_m'] < 0:
        raise ValueError('invalid_clearance')
    if config['map']['unknown_policy'] not in ('blocked', 'penalized'):
        raise ValueError('unsafe_unknown_policy')
    if not 0 < config['motion']['goal_tolerance_m']:
        raise ValueError('invalid_goal_tolerance')
    for group in ('motion', 'safety', 'timeouts_s'):
        for key, value in config[group].items():
            if isinstance(value, (int, float)) and (not math.isfinite(value) or value <= 0):
                raise ValueError('invalid_parameter:' + group + '.' + key)
    shadow = config['map']
    for name, default in {'shadow_depth_m': .65, 'shadow_detection_m': .47,
                          'shadow_association_m': .48, 'shadow_scan_horizon_m': 3.5,
                          'shadow_padding_m': .05, 'replan_observation_s': .3}.items():
        value = shadow.setdefault(name, default)
        if not math.isfinite(value) or value <= 0:
            raise ValueError('invalid_parameter:map.' + name)
    if config['safety']['critical_range_m'] >= shadow['clearance_m']:
        raise ValueError('invalid_safety_threshold_order')
    return config
