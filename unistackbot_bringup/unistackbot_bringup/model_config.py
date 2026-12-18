"""One expansion for launch, limit extraction and audit."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

from .config_sources import mapping


def number(value, key, *, positive=False):
    if type(value) not in (int, float) or not math.isfinite(value) or (positive and value <= 0):
        raise ValueError(f'invalid {key}: {value}')
    return float(value)


def set_param(element, name, value):
    param = element.find(f"param[@name='{name}']")
    if param is None:
        param = ET.SubElement(element, 'param', name=name)
    param.text = str(value).lower() if isinstance(value, bool) else str(value)


def configure_real(root, hw):
    bus = mapping(hw.get('bus', {}), 'bus')
    system = mapping(hw.get('robot_system', {}), 'robot_system')
    if set(bus) - {'type', 'endpoint'} or set(system) - {'export_bus_state', 'disabled_hold_policy'}:
        raise ValueError('unsupported bus or robot_system parameter')
    systems = [s for s in root.findall('ros2_control')
               if s.findtext('hardware/plugin') == 'unistackbot_robot_system/RobotSystem']
    if not systems or ((bus or system) and len(systems) != 1):
        raise ValueError('real_description must select an unambiguous RobotSystem')
    for control in systems:
        hardware = control.find('hardware')
        for key, value in bus.items():
            set_param(hardware, 'bus' if key == 'type' else key, value)
        if 'export_bus_state' in system:
            if type(system['export_bus_state']) is not bool:
                raise ValueError('export_bus_state must be boolean')
            set_param(hardware, 'export_bus_state', system['export_bus_state'])
        if 'disabled_hold_policy' in system:
            policy = system['disabled_hold_policy']
            if policy not in ('hold_position', 'stop'):
                raise ValueError('invalid disabled_hold_policy')
            for joint in control.findall('joint'):
                if joint.find("param[@name='disabled_policy']") is None:
                    set_param(joint, 'disabled_policy', policy)


def expand(model, backend, hw, controllers_file, sources, xml=None, *, generate=False):
    if xml is None:
        import xacro
        args = {'headless': 'true'}
        if backend == 'real':
            args.update({k: str(v).lower() if isinstance(v, bool) else str(v)
                         for k, v in mapping(hw.get('xacro_args', {}), 'xacro_args').items()})
        args.update(use_ros2_control='false' if generate and backend == 'real' else 'true', use_gazebo={'gz': 'ign', 'mujoco': 'mujoco'}.get(backend, 'false'))
        if backend == 'gz':
            args['controllers_file'] = str(controllers_file)
        start = len(xacro.all_includes)
        xml = xacro.process_file(str(model), mappings=args).toxml()
        for path in xacro.all_includes[start:]:
            sources.record(Path(path).resolve())
    root = ET.fromstring(xml)
    if backend == 'real' and not generate:
        configure_real(root, hw)
    elif backend == 'gz':
        # Legacy /1 models may omit the Gazebo plugin or use a static path.
        root.find('ros2_control/hardware/plugin').text = 'gz_ros2_control/GazeboSimSystem'
        plugin = root.find("gazebo/plugin[@filename='gz_ros2_control-system']")
        if plugin is None:
            plugin = ET.SubElement(ET.SubElement(root, 'gazebo'), 'plugin',
                                   filename='gz_ros2_control-system', name='gz_ros2_control::GazeboSimROS2ControlPlugin')
        params = plugin.find('parameters')
        if params is None:
            params = ET.SubElement(plugin, 'parameters')
        params.text = str(controllers_file)
    return root


def joint_limits(root, hardware):
    overrides = mapping(hardware.get('limits', {}), 'hardware.limits')
    result = {}
    for joint in root.findall('joint'):
        kind = joint.get('type')
        if kind == 'fixed':
            continue
        name = joint.attrib['name']
        if name in result or kind not in ('revolute', 'continuous', 'prismatic'):
            raise ValueError(f'{name}: duplicate or unsupported joint {kind}')
        soft = mapping(overrides.get(name, {}), name)
        if set(soft) - {'min', 'max', 'max_velocity', 'max_effort', 'max_step_delta', 'max_kp', 'max_kd', 'allow_exceed_urdf'}:
            raise ValueError(f'{name}: unknown limit')
        allow = soft.get('allow_exceed_urdf', hardware.get('allow_exceed_urdf', False))
        if type(allow) is not bool:
            raise ValueError('allow_exceed_urdf must be boolean')
        limit = joint.find('limit')
        hard = {} if limit is None else limit.attrib
        row = {'unit': 'metre' if kind == 'prismatic' else 'rad', 'type': kind}
        for field, attr in [('min', 'lower'), ('max', 'upper'), ('max_velocity', 'velocity'), ('max_effort', 'effort')]:
            bound = float(hard[attr]) if attr in hard else None
            if kind == 'continuous' and field in ('min', 'max'):
                # Finite sentinels required by external_adapter_v1 for unbounded wheels.
                bound = None
                default = -1e12 if field == 'min' else 1e12
            else:
                default = 0.0 if bound is None and field == 'max_effort' else bound
            value = number(soft.get(field, default), f'{name}.{field}', positive=field == 'max_velocity')
            if field == 'max_effort' and value < 0:
                raise ValueError(f'{name}: negative effort')
            if bound is not None and math.isfinite(bound) and not allow:
                if ((field == 'min' and value < bound) or (field == 'max' and value > bound)
                        or (field.startswith('max_') and bound > 0 and value > bound)):
                    raise ValueError(f'{name}.{field} exceeds URDF')
            row[field] = value
        if row['min'] >= row['max']:
            raise ValueError(f'{name}: invalid position limits')
        if 'max_step_delta' in soft:
            row['max_step_delta'] = number(soft['max_step_delta'], 'max_step_delta', positive=True)
        for cap in ('max_kp', 'max_kd'):
            if cap in soft:
                row[cap] = number(soft[cap], cap)
                if row[cap] < 0:
                    raise ValueError(f'{name}: negative {cap}')
        result[name] = row
    if set(overrides) - result.keys():
        raise ValueError(f'unknown hardware limits: {set(overrides) - result.keys()}')
    return result
