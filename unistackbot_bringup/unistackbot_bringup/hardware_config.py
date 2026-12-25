"""Validate hardware/2 and compile ordered bus and joint parameters."""
from ipaddress import IPv4Address
import xml.etree.ElementTree as ET

from .declarative import command_channels, GAINS as GAIN_CHANNELS
from .config_sources import mapping, merge
from .model_config import number, set_param

VERSION = 'unistackbot.hardware/2'
GAINS = {'kp', 'kd', 'pcl_kp', 'pcl_kd'}
SLOTS = ('arm_head', 'wheel_drive', 'steer', 'lift')
UDP_FIELDS = {'connection', 'board_layout_file', 'board_ctrl_words', 'feedback_timeout_s'}


def fields(data, allowed, context):
    unknown = mapping(data, context).keys() - allowed
    if unknown:
        raise ValueError(f'{context}: unknown fields {unknown}')
    return data


def table(data, key):
    result = mapping(data.get(key, {}), key)
    for name in result:
        string(name, key)
    return result


def string(value, field, choices=None):
    if not isinstance(value, str) or not value.strip() or (choices is not None and value not in choices):
        raise ValueError(f'invalid {field}: {value}')
    return value


def integer(value, field, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f'{field} must be integer in [{low}, {high}]')
    return value


def flag(value, field):
    if type(value) is not bool:
        raise ValueError(f'{field} must be boolean')
    return value


def nonnegative(value, field):
    result = number(value, field)
    if result < 0:
        raise ValueError(f'negative {field}')
    return result


def bus_parameters(name, bus):
    fields(bus, UDP_FIELDS | {'backend', 'endpoint', 'protocol', 'statemachine', 'rate_hz',
                              'wait_ready_s', 'baudrate', 'stale_cycles', 'timing_mode', 'command_timeout_s', 'export_bus_state', 'scheduling',
                              'execution_mode', 'io_budget_us', 'max_rx_frames_per_cycle'}, name)
    backend = string(bus.get('backend'), 'backend', ('serial', 'udp', 'canfd'))
    if backend != 'udp' and UDP_FIELDS.intersection(bus):
        raise ValueError(f'{name}: UDP-only parameters')
    if ('endpoint' in bus) == ('connection' in bus):
        raise ValueError(f'{name}: specify endpoint or connection exclusively')
    if 'connection' in bus:
        c = fields(bus['connection'], {'peer_ip', 'peer_port', 'bind_port'}, 'connection')
        ip = IPv4Address(string(c.get('peer_ip'), 'peer_ip'))
        peer = integer(c.get('peer_port'), 'peer_port', 1, 65535)
        bind = integer(c.get('bind_port', peer), 'bind_port', 1, 65535)
        endpoint = f'{ip}:{peer}:{bind}'
    else:
        endpoint = string(bus['endpoint'], 'endpoint')
    params = dict(bus=backend, endpoint=endpoint, rate_hz=number(bus.get('rate_hz', 500), 'rate_hz', positive=True),
                  wait_ready_s=nonnegative(bus.get('wait_ready_s', 3), 'wait_ready_s'),
                  export_bus_state=flag(bus.get('export_bus_state', False), 'export_bus_state'),
                  allow_legacy_motion_params=True)
    if 'timing_mode' in bus:
        params['timing_mode'] = string(bus['timing_mode'], 'timing_mode',
                                       ('detached', 'time_grid', 'phase_lock', 'hardware_paced'))
    if 'command_timeout_s' in bus:
        params['command_timeout_s'] = number(bus['command_timeout_s'], 'command_timeout_s', positive=True)
    for key in ('protocol', 'statemachine', 'board_layout_file'):
        if key in bus:
            params[key] = string(bus[key], key)
    for key, high in [('baudrate', 2**31-1), ('stale_cycles', 2**63-1)]:
        if key in bus:
            params[key] = integer(bus[key], key, 1, high)
    if 'feedback_timeout_s' in bus:
        params['board_feedback_timeout_s'] = number(bus['feedback_timeout_s'], 'feedback_timeout_s', positive=True)
    if 'board_ctrl_words' in bus:
        words = bus['board_ctrl_words']
        if not isinstance(words, list) or len(words) != 4:
            raise ValueError('board_ctrl_words requires four bytes')
        params['board_ctrl_words'] = ','.join(f'0x{integer(w, "board_ctrl_words", 0, 255):02x}' for w in words)
    raw_scheduling = bus.get('scheduling')
    scheduling = {} if raw_scheduling is None else fields(raw_scheduling, {'thread_priority', 'cpu_affinity'}, 'scheduling')
    execution = string(bus.get('execution_mode', 'threaded'), 'execution_mode',
                       ('threaded', 'external_driven'))
    if 'execution_mode' in bus:
        params['execution_mode'] = execution
    if execution == 'external_driven':
        if backend == 'serial':
            raise ValueError(f'{name}: serial does not support external_driven')
        if scheduling:
            raise ValueError(f'{name}: external_driven excludes scheduling')
        if params.get('timing_mode', 'detached') != 'detached':
            raise ValueError(f'{name}: external_driven requires detached timing')
    if 'io_budget_us' in bus:
        if execution != 'external_driven':
            raise ValueError(f'{name}: io_budget_us requires external_driven')
        params['io_budget_us'] = integer(bus['io_budget_us'], 'io_budget_us', 1, (2**64 - 1) // 1000)
    if 'max_rx_frames_per_cycle' in bus:
        params['max_rx_frames_per_cycle'] = integer(bus['max_rx_frames_per_cycle'], 'max_rx_frames_per_cycle', 1, 2**32 - 1)
    for key, value in scheduling.items():
        params[key] = integer(value, key, -2**31, 2**31-1)
    return params


def device_params(data):
    params = {}
    if 'ratio' in data:
        params['ratio'] = nonnegative(data['ratio'], 'ratio')
    if 'disabled_policy' in data:
        params['disabled_policy'] = string(data['disabled_policy'], 'disabled_policy', ('hold_position', 'stop'))
    return params


def gains(data):
    return {('slot_' if k.startswith('pcl_') else '') + k:
            nonnegative(v, k)
            for k, v in fields(data, GAINS, 'gains').items()}


def address_params(address):
    fields(address, {'id', 'can_send_id', 'can_recv_id', 'slot_kind', 'slot_bus', 'slot_motor',
                     'direction', 'rx_extra_sign'}, 'address')
    params = {}
    for key, value in address.items():
        if key == 'slot_kind':
            params[key] = string(value, key, SLOTS)
        elif key in ('direction', 'rx_extra_sign'):
            params['slot_' + key] = number(value, key)
        else:
            params['node_id' if key == 'id' else key] = integer(value, key, 0, 2**32-1 if key.startswith('can_') else 255)
    return params


def validate_limits(data):
    fields(data, {'min', 'max', 'max_effort', 'max_velocity', 'max_step_delta', 'max_kp', 'max_kd', 'allow_exceed_urdf'}, 'limits')
    for key, value in data.items():
        if key == 'allow_exceed_urdf':
            flag(value, key)
        elif key in ('max_effort', 'max_kp', 'max_kd'):
            nonnegative(value, key)
        else:
            number(value, key, positive=key in ('max_step_delta', 'max_velocity'))
    if 'min' in data and 'max' in data and data['min'] >= data['max']:
        raise ValueError('invalid position limits')


def compile_hardware(hw):
    fields(hw, {'schema', 'buses', 'device_profiles', 'gain_sets', 'parts', 'limits',
                'allow_exceed_urdf', 'xacro_args'}, VERSION)
    flag(hw.get('allow_exceed_urdf', False), 'allow_exceed_urdf')
    for value in table(hw, 'xacro_args').values():
        if type(value) not in (int, float, str, bool):
            raise ValueError('xacro_args requires scalar values')
    buses = {name: (bus_parameters(name, bus), {}) for name, bus in table(hw, 'buses').items()}
    profiles = {}
    for name, profile in table(hw, 'device_profiles').items():
        fields(profile, {'protocol', 'statemachine', 'ratio', 'disabled_policy', 'slot_kind', 'gains'}, name)
        params = device_params(profile)
        for key in ('protocol', 'statemachine'):
            if key in profile:
                params[key] = string(profile[key], key)
        if 'slot_kind' in profile:
            params['slot_kind'] = string(profile['slot_kind'], 'slot_kind', SLOTS)
        params.update(gains(profile.get('gains', {})))
        profiles[name] = params
    sets = table(hw, 'gain_sets')
    for name, columns in sets.items():
        for key, values in fields(columns, GAINS, name).items():
            if not isinstance(values, list):
                raise ValueError(f'{name}.{key} must be a list')
            for value in values:
                gains({key: value})
    local = {}
    for label, part in table(hw, 'parts').items():
        fields(part, {'enabled', 'bus', 'profile', 'gain_set', 'joint_order', 'joints'}, label)
        axes = table(part, 'joints')
        if axes or 'bus' in part:
            bus = string(part.get('bus'), 'bus', buses.keys())
        enabled = flag(part.get('enabled', True), 'enabled')
        if 'profile' in part:
            string(part['profile'], 'profile', profiles.keys())
        order = part.get('joint_order', list(axes))
        if (not isinstance(order, list) or not all(isinstance(n, str) for n in order)
                or len(order) != len(axes) or set(order) != axes.keys()):
            raise ValueError(f'{label}: joint_order must list each joint once')
        columns = {}
        if 'gain_set' in part:
            if 'joint_order' not in part:
                raise ValueError(f'{label}: gain_set requires joint_order')
            columns = sets[string(part['gain_set'], 'gain_set', sets.keys())]
            if any(values and len(values) != len(order) for values in columns.values()):
                raise ValueError(f'{label}: gain_set length mismatch')
        for i, joint in enumerate(order):
            if joint in local:
                raise ValueError(f'duplicate joint {joint}')
            axis = fields(axes[joint], {'profile', 'motion', 'disabled_policy', 'ratio',
                                        'address', 'gains', 'limits'}, joint)
            if 'profile' in axis:
                string(axis['profile'], 'profile', profiles.keys())
            params = profiles.get(axis.get('profile', part.get('profile')), {}).copy()
            params['motion'] = flag(axis.get('motion', enabled), 'motion')
            if not enabled and params['motion']:
                raise ValueError(f'{joint}: motion=true in disabled part')
            params.update(device_params(axis))
            params.update(address_params(axis.get('address', {})))
            params.update(gains({k: v[i] for k, v in columns.items() if v}))
            params.update(gains(axis.get('gains', {})))
            buses[bus][1][joint] = params
            local[joint] = axis.get('limits', {})
            validate_limits(local[joint])
    for limits in table(hw, 'limits').values():
        validate_limits(limits)
    # Empty entries also make joint_limits check every part against movable geometry.
    hw['limits'] = merge(local, hw.get('limits', {}))
    for _, axes in buses.values():
        for joint, params in axes.items():
            for key in ('kp', 'kd'):
                cap = 'max_' + key
                if cap in hw['limits'][joint]:
                    params[cap] = hw['limits'][joint][cap]
                    if max(params.get(key, 0), params.get('slot_pcl_' + key, 0)) > params[cap]:
                        raise ValueError(f'{joint}: default gain exceeds {cap}')
    active = {name: entry for name, entry in buses.items() if entry[1] or 'board_layout_file' in entry[0]}
    if not active:
        raise ValueError('no connected buses or board inventory')
    return active


def generate_systems(root, buses, spec, limits):
    for old in root.findall('ros2_control'):
        root.remove(old)
    for gazebo in root.findall('gazebo'):
        for plugin in gazebo.findall('plugin'):
            if 'ros2_control' in (plugin.get('filename', '') + plugin.get('name', '')):
                gazebo.remove(plugin)
    for name, (params, axes) in buses.items():
        control = ET.SubElement(root, 'ros2_control', name=name, type='system')
        hardware = ET.SubElement(control, 'hardware')
        ET.SubElement(hardware, 'plugin').text = 'unistackbot_robot_system/RobotSystem'
        for k, v in params.items():
            set_param(hardware, k, v)
        for resource, settings in axes.items():
            joint = ET.SubElement(control, 'joint', name=resource)
            for channel in command_channels(spec, resource):
                ET.SubElement(joint, 'command_interface', name=channel)
                if channel in GAIN_CHANNELS:
                    cap = 'max_' + GAIN_CHANNELS[channel]
                    if settings.get('motion', True) and not limits[resource].get(cap, 0) > 0:
                        raise ValueError(f'{resource}: missing positive {cap}')
                    set_param(joint, 'dynamic_gains', True)
            for state in ('position', 'velocity', 'effort', 'feedback_valid', 'feedback_stamp_hi', 'feedback_stamp_lo'):
                ET.SubElement(joint, 'state_interface', name=state)
            for k, v in settings.items():
                set_param(joint, k, v)
            set_param(joint, 'max_velocity', limits[resource]['max_velocity'])
