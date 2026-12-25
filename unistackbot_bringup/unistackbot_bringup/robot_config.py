"""Resolve a unistackbot.robot/1 or /2 manifest before creating launch actions."""
from copy import deepcopy
from dataclasses import dataclass, field
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

from .config_sources import Sources, discover_robots, mapping, merge, read_yaml, resolve_file
from .declarative import GAINS, algorithms, private_yaml, topology
from .hardware_config import VERSION, compile_hardware, generate_systems
from .model_config import set_param, expand, joint_limits, number


class ParameterDumper(yaml.SafeDumper):
    def ignore_aliases(self, data):
        return True


@dataclass
class RobotConfig:
    robot: str
    backend: str
    model: Path
    controllers: dict
    active: list
    inactive: list
    use_supervisor: bool = False
    supervisor_params: dict = field(default_factory=dict)
    loaded_files: list = field(default_factory=list)
    private_configs: dict = field(default_factory=dict)
    urdf_xml: str = ''
    limits: dict = field(default_factory=dict)

    def write_parameters(self, directory):
        directory = Path(directory)
        if self.urdf_xml and any(
                'model_path' in cfg.get('ros__parameters', {})
                for cfg in self.controllers.values() if isinstance(cfg, dict)):
            (directory / 'model.urdf').write_text(self.urdf_xml)
        for host, config in self.private_configs.items():
            (directory / f'{host}.yaml').write_text(yaml.safe_dump(config))
        path = directory / 'controllers.yaml'
        path.write_text(yaml.dump(self.controllers, Dumper=ParameterDumper))
        return path


EXECUTION_FIELDS = ('execution_mode', 'async_worker_wakeup', 'async_output_timeout_ms', 'inline_rt_budget_us',
                    'inline_rt_max_consecutive_overruns', 'inline_rt_overrun_policy')


def validate_execution(params):
    for key, choices in [('execution_mode', ('async_worker', 'inline_rt')),
                         ('async_worker_wakeup', ('polling', 'event')),
                         ('inline_rt_overrun_policy', ('latch_hold', 'warn_only'))]:
        if key in params and params[key] not in choices:
            raise ValueError(f'{key} must be one of {choices}')
    for key, low, high in [('inline_rt_budget_us', 0, (2**63 - 1) // 1000),
                           ('inline_rt_max_consecutive_overruns', 1, 2**63 - 1)]:
        if key in params and (type(params[key]) is not int or not low <= params[key] <= high):
            raise ValueError(f'{key} must be an integer in [{low}, {high}]')


_THREAD_KEYS = {'policy', 'priority', 'nice', 'cpu', 'cpus'}


def _thread_spec(raw, label, default_nice=0):
    spec = mapping(raw, label)
    unknown = spec.keys() - _THREAD_KEYS
    if unknown:
        raise ValueError(f'{label}: unknown threading fields {unknown}')
    policy = spec.get('policy', 'other')
    if policy not in ('other', 'fifo', 'rr'):
        raise ValueError(f'{label}.policy must be other, fifo or rr')
    rt = policy != 'other'
    priority = spec.get('priority', 0)
    nice = spec.get('nice', 0 if rt else default_nice)
    if type(priority) is not int or not (1 <= priority <= 99 if rt else priority == 0):
        raise ValueError(f'{label}.priority invalid for {policy}')
    if type(nice) is not int or not (nice == 0 if rt else -20 <= nice <= 19):
        raise ValueError(f'{label}.nice invalid for {policy}')
    if 'cpu' in spec and 'cpus' in spec:
        raise ValueError(f'{label}.cpu and cpus are mutually exclusive')
    cpu, cpus = spec.get('cpu', -1), spec.get('cpus', [])
    if type(cpu) is not int or not -1 <= cpu < 1024:
        raise ValueError(f'{label}.cpu outside Linux cpu_set_t range')
    if (not isinstance(cpus, list) or any(type(c) is not int or not 0 <= c < 1024 for c in cpus)
            or len(set(cpus)) != len(cpus)):
        raise ValueError(f'{label}.cpus must contain unique CPU indices')
    result = dict(policy=policy, priority=priority, nice=nice)
    if cpus:
        result['cpus'] = cpus
    elif cpu >= 0:
        result['cpu'] = cpu
    return result


def _cores(spec):
    return {spec['cpu']} if 'cpu' in spec else set(spec.get('cpus', []))


def _compile_threading(runtime, buses, controllers, active, hosts, cli_mode):
    table = mapping(runtime.get('threading', {}), 'runtime.threading')
    unknown = table.keys() - {'cm', 'worker_default', 'flight_recorder', 'by_controller'}
    if unknown:
        raise ValueError(f'unknown runtime.threading fields {unknown}')
    overrides = mapping(table.get('by_controller', {}), 'threading.by_controller')
    if overrides.keys() - set(hosts):
        raise ValueError(f'unknown threading controller {overrides.keys() - set(hosts)}')
    raw_cm = dict(mapping(table.get('cm', {}), 'threading.cm'))
    lock_memory = raw_cm.pop('lock_memory', None)
    if 'lock_memory' in table.get('cm', {}) and type(lock_memory) is not bool:
        raise ValueError('threading.cm.lock_memory must be a boolean')
    cm = _thread_spec(raw_cm, 'threading.cm')
    default = mapping(table.get('worker_default', {}), 'threading.worker_default')
    if cli_mode != 'inline_rt':
        _thread_spec(default, 'threading.worker_default')
    dump = _thread_spec(table.get('flight_recorder', {}), 'threading.flight_recorder', 10)
    reserved = {c: 'CM' for c in _cores(cm)}
    priorities = []
    for name, (params, _) in buses.items():
        if params.get('execution_mode') == 'external_driven':
            continue
        cpu = params.get('cpu_affinity', 2)
        if cpu >= 0:
            if reserved.get(cpu) == 'CM':
                raise ValueError(f'CM and bus {name} both reserve CPU {cpu}')
            reserved[cpu] = f'bus {name}'
        priorities.append(params.get('thread_priority', 85))

    if 'cm' in table:
        compiled_cm = deepcopy(cm)
        if lock_memory is not None:
            compiled_cm['lock_memory'] = lock_memory
        if not _cores(cm) and reserved:
            compiled_cm['excluded_cpus'] = sorted(reserved)
        controllers['controller_manager']['ros__parameters']['cm_thread'] = compiled_cm

    def isolate(spec, owner):
        for cpu in _cores(spec):
            if cpu in reserved:
                raise ValueError(f'{owner}: CPU {cpu} reserved by {reserved[cpu]}')
        if reserved:
            spec['excluded_cpus'] = sorted(reserved)

    isolate(dump, 'flight_recorder')
    occupied = {}
    for host in hosts:
        params = controllers[host]['ros__parameters']
        flight = params.get('flight_recorder', {})
        if flight.get('enabled') and ('flight_recorder' in table or reserved):
            flight['thread'] = deepcopy(dump)
        patch = dict(mapping(overrides.get(host, {}), host))
        mode = patch.pop('execution_mode', params.get('execution_mode', 'async_worker'))
        if 'async_worker_wakeup' in patch:
            params['async_worker_wakeup'] = patch.pop('async_worker_wakeup')
        validate_execution(params)
        if (cli_mode or mode) == 'inline_rt' and 'async_worker_wakeup' in params:
            raise ValueError(f'{host}: async_worker_wakeup is only valid for async_worker')
        if mode not in ('async_worker', 'inline_rt'):
            raise ValueError(f'{host}: invalid threading execution_mode')
        if host in overrides or cli_mode:
            params['execution_mode'] = cli_mode or mode
        if cli_mode == 'inline_rt':
            if patch.keys() - _THREAD_KEYS:
                raise ValueError(f'{host}: unknown worker fields')
            continue
        if (cli_mode or mode) == 'inline_rt':
            if patch:
                raise ValueError(f'{host}: inline_rt has no worker thread')
            continue
        # A controller-specific mask replaces either form of the inherited mask.
        merged = dict(default)
        if 'cpu' in patch or 'cpus' in patch:
            merged.pop('cpu', None)
            merged.pop('cpus', None)
        worker = _thread_spec({**merged, **patch}, host)
        isolate(worker, host)
        if worker['policy'] != 'other':
            priority = worker['priority']
            if cm['policy'] != 'other' and priority >= cm['priority']:
                raise ValueError(f'{host}: worker priority must be below CM priority')
            if priorities and priority >= min(priorities):
                raise ValueError(f'{host}: worker priority must be below bus priority {min(priorities)}')
            cores = _cores(worker)
            if host in active and len(cores) == 1:
                cpu, = cores
                if cpu in occupied:
                    raise ValueError(f'{host} and {occupied[cpu]} share RT CPU {cpu}, '
                                     'assign separate cores or use policy other')
                occupied[cpu] = host
        if default or patch or reserved:
            params['worker'] = worker


def load_hardware(sources, directory, name, profile):
    """Only a missing implicit default is optional. Never suppress a profile error."""
    optional = profile in (None, '')
    if optional:
        profile = 'default'
    if not isinstance(profile, str):
        raise ValueError('hardware profile must be a name or a file path')
    if '/' in profile or profile.endswith('.yaml'):
        return sources.profile(profile, directory, 'hardware')
    if name in ('.', '..') or '/' in name:
        raise ValueError(f'invalid robot name for hardware lookup: {name}')

    uri = f'package://unistackbot_bus/config/robots/{name}/{profile}.yaml'
    local = directory / 'hardware' / f'{profile}.yaml'
    try:
        path = resolve_file(uri, directory, sources.share)
    except ValueError:
        if local.is_file():
            path = local
        elif optional:
            return {}
        else:
            raise ValueError(f'hardware profile {profile!r} not found; tried {uri} and {local}') from None
    return sources.profile(str(path), directory, 'hardware')


def load_robot(share, *, robot='', config='', backend='', mode='', algorithm_mode='internal',
               algorithm='', state_publish_rate_hz='', real_description='', use_supervisor='',
               execution_mode='', runtime_profile='', hardware_profile='', algorithm_profile='',
               overlay='', urdf_xml=None, output_dir=None, expand_model=False):
    sources = Sources(share)
    available = {} if config else discover_robots(share)
    try:
        path = sources.resolve(config, Path.cwd()) if config else sources.record(available[robot])
    except (LookupError, ValueError) as error:
        choices = ', '.join(sorted(available or discover_robots(share)))
        raise ValueError(f'{error}; available robots: {choices}') from error
    spec = read_yaml(path)
    directory = path.parent
    version = spec.get('schema')
    if version not in ('unistackbot.robot/1', 'unistackbot.robot/2'):
        raise ValueError(f'{path}: unsupported schema {version}')
    legacy = version == 'unistackbot.robot/1'
    site = resolve_file(overlay, Path.cwd(), share) if overlay else None
    patch = read_yaml(site, strict=True) if site else {}
    hw_patch = patch.pop('hardware', {})
    algo_patch = mapping(patch.pop('algorithms', {}), 'algorithms')
    if 'schema' in patch:
        raise ValueError('overlay must not change schema')
    spec = merge(spec, patch)
    name = spec.get('robot')
    if not isinstance(name, str) or not name.strip():
        raise ValueError(f'{path}: missing robot name')
    runtime = mapping(spec.get('runtime', {}), 'runtime')
    private, hw, supervisor_params, buses = {}, {}, {}, {}
    if not legacy:
        allowed = {'schema', 'robot', 'description', 'groups', 'defaults', 'resource_overrides',
                   'sensors', 'controllers', 'modes', 'profiles', 'runtime'}
        if spec.keys() - allowed:
            raise ValueError(f'unknown robot fields: {spec.keys() - allowed}')
        profiles = mapping(spec.get('profiles'), 'profiles')
        preset = runtime_profile or profiles.get('runtime', 'default')
        if '/' not in preset and not preset.endswith('.yaml'):
            preset = f'package://unistackbot_bringup/config/runtime/{preset}.yaml'
        runtime = merge(sources.profile(preset, directory, 'runtime'), runtime)
        allowed_runtime = {'default_backend', 'default_mode', 'update_rate_hz', 'state_publish_rate_hz',
                           'estop_topic', 'health_source_mode', 'stream_default_ttl_ms', 'flight_recorder',
                           'supervisor', 'threading', *EXECUTION_FIELDS}
        if runtime.keys() - allowed_runtime:
            raise ValueError(f'unknown runtime fields: {runtime.keys() - allowed_runtime}')
        if type(runtime.get('update_rate_hz')) is not int or runtime['update_rate_hz'] <= 0:
            raise ValueError('update_rate_hz must be a positive integer')
        supervisor_spec = mapping(runtime.get('supervisor', {}), 'supervisor')
        if supervisor_spec.keys() - {'enabled', 'host_timeout_s', 'joint_state_timeout_s', 'publish_hz'}:
            raise ValueError('unknown supervisor parameter')
        supervisor = supervisor_spec.get('enabled', False)
        for key, dest in [('publish_hz', 'publish_hz'), ('host_timeout_s', 'host_silent_timeout_s'),
                          ('joint_state_timeout_s', 'js_dropout_timeout_s')]:
            if key in supervisor_spec:
                supervisor_params[dest] = number(supervisor_spec[key], key, positive=True)
        choice = algorithm_profile or algorithm_mode
        # Record the manifest after its runtime defaults in merge order.
        sources.files.remove(str(path))
        sources.record(path)
        profiles_by_host = algorithms(sources, directory, spec, choice, algo_patch)
        hardware = hardware_profile or profiles.get('hardware')
        hw = load_hardware(sources, directory, name, hardware)
        if 'schema' in mapping(hw_patch, 'hardware'):
            raise ValueError('overlay must not change hardware schema')
        if site and hw.get('schema') == VERSION:
            sources.layouts(hw_patch, site.parent)
        hw = merge(hw, hw_patch)
        if hw.get('schema') == VERSION:
            buses = compile_hardware(hw)
        elif set(hw) - {'schema', 'limits', 'allow_exceed_urdf', 'robot_system', 'bus', 'xacro_args'}:
            raise ValueError('unknown hardware parameter')
    else:
        supervisor = runtime.get('supervisor', False)
    if site:
        sources.record(site)
    mode = mode or runtime.get('default_mode', 'single')
    if not isinstance(supervisor, bool):
        raise ValueError('runtime.supervisor must be a boolean')
    if use_supervisor not in ('', 'true', 'false'):
        raise ValueError('use_supervisor must be true or false')
    if use_supervisor:
        supervisor = use_supervisor == 'true'
    backend = backend or runtime.get('default_backend', 'mock')
    if backend not in ('mock', 'mujoco', 'gz', 'real'):
        raise ValueError(f'unsupported backend: {backend}')
    description = mapping(spec.get('description'), 'description')
    entry = description.get('sim')
    if backend == 'real':
        entry = real_description or description.get('real') or (entry if buses else None)
    model = sources.resolve(entry, directory)
    out = Path(output_dir).resolve() if output_dir else Path()
    xml = ''
    limits = {}
    if expand_model or not legacy or output_dir or urdf_xml is not None:
        root = expand(model, backend, hw, out / 'controllers.yaml', sources, urdf_xml, generate=bool(buses))
        if not legacy:
            limits = joint_limits(root, hw)
        if backend == 'real' and buses:
            generate_systems(root, buses, spec, limits)
        xml = ET.tostring(root, encoding='unicode')
    if legacy:
        controllers = read_yaml(sources.resolve(spec.get('controllers_file'), directory))
        modes = mapping(spec.get('modes'), 'modes')
        if mode not in modes or algorithm_mode not in mapping(modes[mode], mode):
            raise ValueError(f'{name}: undefined mode {mode}/{algorithm_mode}')
        plan = mapping(modes[mode][algorithm_mode], 'mode configuration')
    else:
        controllers, owned, active, inactive = topology(spec, limits, root, runtime, mode, choice)
        # Include standby controllers. A hot switch cannot add hardware interfaces.
        params_by_axis = {name: params for _, axes in buses.values() for name, params in axes.items()}
        for joints in owned.values():
            for name, row in joints.items():
                dynamic = set(row['channels']).intersection(GAINS)
                if dynamic and backend in ('mujoco', 'gz'):
                    raise ValueError('mujoco_ros2_control/gz_ros2_control only support position/velocity/effort; '
                                     'use effort software PD or stiffness/damping on mock/real')
                params = params_by_axis.get(name, {})
                for channel in dynamic:
                    key = GAINS[channel]
                    cap = 'max_' + key
                    if row.get(cap, 0) <= 0:
                        raise ValueError(f'{name}: {channel} requires positive {cap}')
                    default = params.get(key, params.get('slot_pcl_' + key))
                    if default is not None:
                        row['default_' + key] = default
                if dynamic or len(row['channels']) > 1:
                    joint = root.find(f"ros2_control/joint[@name='{name}']")
                    if joint is None:
                        raise ValueError(f'{name}: missing hardware joint')
                    if backend == 'mock':
                        for old in joint.findall('command_interface'):
                            joint.remove(old)
                        for c in row['channels']:
                            ET.SubElement(joint, 'command_interface', name=c)
                        for c in dynamic:
                            key = GAINS[c]
                            set_param(joint, 'max_' + key, row['max_' + key])
                            set_param(joint, key, row.get('default_' + key, 0))
                            if joint.find(f"state_interface[@name='{c}']") is None:
                                ET.SubElement(joint, 'state_interface', name=c)
        xml = ET.tostring(root, encoding='unicode')
        plan = dict(active=active, inactive=inactive)
        for host, joints in owned.items():
            profile = profiles_by_host[host]
            private[host] = private_yaml(profile, joints)
            params = controllers[host]['ros__parameters']
            params.update(algorithm=profile['algorithm'], private_config_path=str(out / f'{host}.yaml'))
            if 'needs_model' in profile:
                if type(profile['needs_model']) is not bool:
                    raise ValueError(f'{host}: needs_model must be boolean')
                if profile['needs_model']:
                    params['model_path'] = str(out / 'model.urdf')
    manager = mapping(mapping(controllers.get('controller_manager'), 'controller_manager')
                      .get('ros__parameters'), 'controller_manager.ros__parameters')
    if 'update_rate_hz' in runtime:
        rate = runtime['update_rate_hz']
        if type(rate) is not int or rate <= 0:
            raise ValueError('update_rate_hz must be a positive integer')
        manager['update_rate'] = rate
        if '/**' in controllers:
            controllers['/**']['ros__parameters']['update_rate'] = rate
    active, inactive = plan.get('active'), plan.get('inactive', [])
    if not isinstance(active, list) or not active or not isinstance(inactive, list):
        raise ValueError('expected non-empty active list and optional inactive list')
    hosts = active + inactive
    if not all(isinstance(h, str) and h for h in hosts) or len(set(hosts)) != len(hosts):
        raise ValueError('host names must be unique across active and inactive')
    overrides = mapping(plan.get('overrides', {}), 'overrides')
    if set(overrides) - set(hosts):
        raise ValueError('overrides must refer to hosts in the selected mode')
    for host in hosts:
        if mapping(manager.get(host), f'controller_manager.{host}').get('type') != 'unistackbot_controller/UnifiedController':
            raise ValueError(f'{host} is not registered as a UnifiedController')
        # Break YAML aliases so overrides for one host cannot mutate a sibling.
        controllers[host] = deepcopy(mapping(controllers.get(host), host))
        params = mapping(controllers[host].get('ros__parameters'), host)
        params.update({key: runtime[key] for key in ('state_publish_rate_hz', 'estop_topic', 'health_source_mode',
                        'stream_default_ttl_ms', *EXECUTION_FIELDS)
                       if key in runtime and (legacy or key not in params)})
        params.setdefault('health_source_mode', 'strict' if backend in ('mock', 'real') else 'derived_from_host_clock')
        override = mapping(overrides.get(host, {}), f'overrides.{host}')
        flight = {}
        for source in (params, runtime, override):
            flight.update(mapping(source.get('flight_recorder', {}), 'flight_recorder'))
        params.update(override)
        if execution_mode != '':
            params['execution_mode'] = execution_mode
        validate_execution(params)
        if flight:
            for key, value in flight.items():
                if key in ('enabled', 'lock_memory'):
                    valid = type(value) is bool
                elif key in ('capacity', 'post_trigger_frames'):
                    valid = type(value) is int and value >= (1 if key == 'capacity' else 0)
                else:
                    valid = key == 'output_dir' and isinstance(value, str) and value.strip()
                if not valid:
                    raise ValueError(f'{host}: invalid flight_recorder.{key}')
            params['flight_recorder'] = flight
        if algorithm and host in active:
            params['algorithm'] = algorithm
        if state_publish_rate_hz != '':
            params['state_publish_rate_hz'] = float(state_publish_rate_hz)
        if 'state_publish_rate_hz' in params:
            rate = params['state_publish_rate_hz']
            if type(rate) not in (float, int) or not 0 < rate <= 500:
                raise ValueError(f'{host}: expected 0 < state_publish_rate_hz <= 500')
            params['state_publish_rate_hz'] = float(rate)
        if legacy:
            params['private_config_path'] = str(sources.resolve(params.get('private_config_path'), directory))
        timeout = params.get('async_output_timeout_ms', 0)
        if type(timeout) is not int or not -1 <= timeout <= (2**63-1)//1000000:
            raise ValueError('invalid async_output_timeout_ms')
        ttl = params.get('stream_default_ttl_ms', 500)
        if type(ttl) is not int or not 0 < ttl <= (2**64-1)//1000000:
            raise ValueError('invalid stream_default_ttl_ms')
        if params['health_source_mode'] not in ('strict', 'derived_from_host_clock'):
            raise ValueError('invalid health_source_mode')
    _compile_threading(runtime, buses if backend == 'real' else {}, controllers, active, hosts, execution_mode)
    # Only the selected active hosts share the current controller manager cycle.
    inline = [controllers[h]['ros__parameters'] for h in active
              if controllers[h]['ros__parameters'].get('execution_mode') == 'inline_rt']
    direct = {bus: params.get('io_budget_us', 100) for bus, (params, _) in buses.items()
              if backend == 'real' and params.get('execution_mode') == 'external_driven'}
    if inline or direct:
        rate = manager.get('update_rate', controllers.get('/**', {}).get('ros__parameters', {}).get('update_rate'))
        if type(rate) is not int or rate <= 0:
            raise ValueError('inline_rt and external_driven require a positive integer controller_manager update_rate')
        period_us = 1e6 / rate
        for bus, budget in direct.items():
            if budget > period_us:
                raise ValueError(f'{bus}: io_budget_us exceeds the CM cycle period')
        total = sum(direct.values())
        for params in inline:
            dt = params.get('dt_s', 0.002)
            if type(dt) not in (float, int) or not 2 <= dt * 1e6 < (2**63 - 1) // 1000:
                raise ValueError('invalid inline_rt dt_s')
            budget = params.get('inline_rt_budget_us', int(0.5 * dt * 1e6))
            if budget > min(period_us, dt * 1e6):
                raise ValueError('inline_rt_budget_us exceeds the cycle period')
            total += budget
        if total > 0.5 * period_us + 1e-6:
            raise ValueError(f'inline_rt hosts and external_driven buses share one serial CM cycle: {total} us total. '
                             f'Split budgets to <= 50% ({period_us / 2:g} us) or use async_worker')
    return RobotConfig(name, backend, model, controllers, active, inactive, supervisor,
                       supervisor_params, sources.files, private, xml, limits)
