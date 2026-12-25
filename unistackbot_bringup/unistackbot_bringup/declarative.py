"""Compile robot/2 topology to existing UnifiedController parameters."""
import re

from .config_sources import mapping, merge
from .model_config import number


def names(value, field, allowed=None, *, empty=False):
    if (not isinstance(value, list) or (not value and not empty)
            or not all(isinstance(x, str) and x and (allowed is None or x in allowed) for x in value)
            or len(set(value)) != len(value)):
        raise ValueError(f'{field}: invalid or duplicate names {value}')
    return value


MOTION = ('position', 'velocity', 'effort')
GAINS = {'stiffness': 'kp', 'damping': 'kd'}


def command_channels(spec, resource):
    result = ['position']
    for layer in (spec.get('defaults', {}), spec.get('resource_overrides', {}).get(resource, {})):
        mapping(layer, resource)
        if 'channel' in layer and 'channels' in layer:
            raise ValueError(f'{resource}: channel and channels are mutually exclusive')
        if 'channel' in layer or 'channels' in layer:
            result = names(layer.get('channels', [layer.get('channel')]), 'channels', MOTION + tuple(GAINS))
            if not set(result).intersection(MOTION):
                raise ValueError(f'{resource}: channels require a motion interface')
    return result


def private_yaml(profile, joints):
    params = mapping(profile.get('params', {}), 'params').copy()
    injection = profile.get('limits_injection', 'none')
    if injection == 'none':
        return params
    if injection == 'joint_position_v1':
        params['schema'] = 'joint_position_algorithm/1'
        params['joints'] = {name: {k: row[k] for k in ('unit', 'min', 'max', 'max_velocity')}
                            for name, row in joints.items()}
    elif injection == 'external_adapter_v1':
        step = number(params.pop('default_max_step_delta', 0.002), 'default_max_step_delta', positive=True)
        params['joints'] = {
            name: dict(min_pos=row['min'], max_pos=row['max'], max_vel=row['max_velocity'],
                       max_effort=row['max_effort'] if 'effort' in row['channels'] else 0.0,
                       max_step_delta=row.get('max_step_delta', step),
                       **{k: row[k] for k in ('max_kp', 'max_kd', 'default_kp', 'default_kd') if k in row})
            for name, row in joints.items()}
    else:
        raise ValueError(f'unknown limits_injection {injection}')
    return params


def bindings(joints, sensors, observe, root):
    obs = dict(resource=[], kind=[], unit=[], interface=[])

    def add(resource, kind, unit, interface=''):
        if kind not in ('position', 'velocity', 'effort', 'discrete', 'raw') or unit not in (
                'rad', 'metre', 'rad_per_s', 'metre_per_s', 'nm', 'newton', 'count', 'raw'):
            raise ValueError(f'invalid observation {resource}/{kind}/{unit}')
        for key, value in zip(obs, (resource, kind, unit, interface)):
            obs[key].append(value)

    for kind in ('position', 'velocity', 'effort'):
        for name, row in joints.items():
            if kind in row['observations']:
                unit = row['unit']
                add(name, kind, {'position': unit, 'velocity': unit + '_per_s',
                                 'effort': 'nm' if unit == 'rad' else 'newton'}[kind])
    available = {s.get('name'): {i.get('name') for i in s.findall('state_interface')}
                 for s in root.findall('ros2_control/sensor')}
    for sensor in names(observe, 'observe_sensors', sensors, empty=True):
        spec = mapping(sensors[sensor], sensor)
        if type(spec.get('optional', False)) is not bool:
            raise ValueError(f'{sensor}.optional must be boolean')
        for interface in names(spec.get('interfaces'), 'interfaces'):
            if interface not in available.get(sensor, set()):
                if spec.get('optional', False):
                    continue
                raise ValueError(f'missing sensor {sensor}/{interface}')
            add(sensor, spec.get('kind', 'raw'), spec.get('unit', 'raw'), interface)
    if not any(obs['interface']):
        del obs['interface']
    pairs = [(name, c) for name, row in joints.items() for c in row['channels']]
    return dict(command_bindings=dict(resource=[n for n, _ in pairs], channel=[c for _, c in pairs]),
                estop_policies=[r['estop_policy'] for r in joints.values()], observation_bindings=obs)


def topology(spec, limits, root, runtime, mode, algorithm_mode):
    groups = mapping(spec.get('groups'), 'groups')
    for key, group in groups.items():
        names(group, key, limits)
    hosts = mapping(spec.get('controllers'), 'controllers')
    plan = mapping(spec.get('modes'), 'modes').get(mode)
    if not isinstance(plan, dict):
        raise ValueError(f'undefined mode {mode}')
    active = names(plan.get('by_algorithm', {}).get(algorithm_mode, plan.get('active')), 'active', hosts)
    if 'inactive' in plan:
        inactive = names(plan['inactive'], f'{mode}.inactive', hosts, empty=True)
        if set(active).intersection(inactive):
            raise ValueError(f'{mode}: overlapping active and inactive controllers')
    else:
        inactive = [h for h in hosts if h not in active]
    defaults = merge(dict(observations=['position', 'velocity'],
                          estop_policy='hold_position'), spec.get('defaults', {}))
    overrides = mapping(spec.get('resource_overrides', {}), 'resource_overrides')
    if overrides.keys() - limits.keys():
        raise ValueError('unknown resource_overrides')
    manager = {'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'}}
    # JSB 只做状态汇聚, 高接口数机型 (G1/R1 Pro) 500Hz 满频发布徒增负载并加剧
    # Humble 停机竞态: 独立封顶 50Hz, 不超过主频 (低频机型按自身 update_rate_hz 走)。
    jsb_rate = max(1, min(50, int(runtime['update_rate_hz'])))
    controllers = {'/**': {'ros__parameters': {}}, 'controller_manager': {'ros__parameters': manager},
                   'joint_state_broadcaster': {'ros__parameters': {'update_rate': jsb_rate}}}
    claimed = set()
    owned = {}
    for host, config in hosts.items():
        if host == 'controllers' or not re.fullmatch('[a-zA-Z_][a-zA-Z0-9_]*', host) or host in controllers or host in manager:
            raise ValueError(f'invalid controller name {host}')
        if mapping(config, host).keys() - {'groups', 'observe_sensors', 'dt_s', 'algorithm_config',
                                           'inline_rt_budget_us', 'end_frames'}:
            raise ValueError(f'{host}: unknown controller parameter')
        group_names = names(config.get('groups'), host, groups)
        resources = names([n for g in group_names for n in groups[g]], host)
        if host in active:
            if claimed.intersection(resources):
                raise ValueError('overlapping active controllers')
            claimed.update(resources)
        owned[host] = {}
        for n in resources:
            settings = merge(defaults, overrides.get(n, {}))
            settings.pop('channel', None)
            settings['channels'] = command_channels(spec, n)
            names(settings['observations'], 'observations', MOTION)
            if set(settings) - {'channels', 'observations', 'estop_policy'}:
                raise ValueError(f'{n}: invalid resource settings')
            if settings['estop_policy'] not in ('hold_position', 'zero_velocity', 'zero_effort', 'delegate_to_algorithm'):
                raise ValueError(f'{n}: invalid estop_policy')
            owned[host][n] = dict(limits[n], **settings)
        params = bindings(owned[host], spec.get('sensors', {}), config.get('observe_sensors', []), root)
        params['dt_s'] = number(config.get('dt_s', 1.0 / runtime['update_rate_hz']), 'dt_s', positive=True)
        if 'inline_rt_budget_us' in config:
            params['inline_rt_budget_us'] = config['inline_rt_budget_us']
        if 'end_frames' in config:
            params['end_frames'] = names(config['end_frames'], f'{host}.end_frames')
        controllers[host] = {'ros__parameters': params}
        manager[host] = {'type': 'unistackbot_controller/UnifiedController'}
    return controllers, owned, active, inactive


def algorithms(sources, directory, spec, choice, patch):
    hosts = spec['controllers']
    selected = spec['profiles']['algorithms'].get(choice)
    if selected is None:
        if '/' not in choice and not choice.endswith('.yaml'):
            raise ValueError(f'undefined algorithm profile: {choice}')
        selected = choice
    if isinstance(selected, str):
        selected = {'default': selected}
    by_host = mapping(selected.get('by_controller', {}), 'by_controller')
    if by_host.keys() - hosts.keys() or patch.keys() - hosts.keys():
        raise ValueError('unknown algorithm controller')
    result = {}
    for host, cfg in hosts.items():
        uri = cfg.get('algorithm_config', by_host.get(host, selected.get('default')))
        profile = sources.profile(uri, directory, 'algorithm_profile')
        profile = merge(profile, patch.get(host, {}))
        if not isinstance(profile.get('algorithm'), str) or not profile['algorithm']:
            raise ValueError(f'{host}: expected algorithm')
        result[host] = profile
    return result
