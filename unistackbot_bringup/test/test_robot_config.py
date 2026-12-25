from pathlib import Path
import shutil
import json
import os
import subprocess
from unittest.mock import patch
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

import yaml

PIPER_HARDWARE = 'package://unistackbot_bus/config/robots/piper/default.yaml'
BRINGUP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BRINGUP))
from unistackbot_bringup.robot_config import discover_robots, load_robot, resolve_file


class RobotConfigTest(unittest.TestCase):
    def share(self, package):
        source = BRINGUP.parent / package
        if source.is_dir():
            return source
        models = BRINGUP.parents[1] / 'unistackbot_robots' / package
        if models.is_dir():
            return models
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(package))

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        shutil.copytree(BRINGUP.parent / 'test/fixtures/real_udp_loopback', self.root, dirs_exist_ok=True)
        self.path = self.root / 'robot.yaml'
        self.spec = yaml.safe_load(self.path.read_text())
        # Construct an external v1 manifest with an inactive peer.
        self.spec['runtime']['default_backend'] = 'mock'
        self.spec['description']['sim'] = 'arm.urdf'
        self.spec['modes']['single']['internal'].update(
            active=['piper_controller'], inactive=['piper_external_controller'])
        controllers = self.root / 'controllers.yaml'
        data = yaml.safe_load(controllers.read_text())
        for host in ['piper_controller', 'piper_external_controller']:
            data[host] = data['arm_controller']
            data['controller_manager']['ros__parameters'][host] = {'type': 'unistackbot_controller/UnifiedController'}
        controllers.write_text(yaml.safe_dump(data))

    def external(self, **kwargs):
        self.path.write_text(yaml.safe_dump(self.spec))
        return load_robot(self.share, config=str(self.path), **kwargs)

    def threaded(self, table, backend='real', **kwargs):
        path = self.root / 'site.yaml'
        path.write_text(yaml.safe_dump({'runtime': {'threading': table, 'flight_recorder': {'enabled': True}}}))
        return load_robot(self.share, robot='r1_pro', mode='split', backend=backend, overlay=str(path), **kwargs)

    def test_threading_r1_pro(self):
        cfg = self.threaded(dict(cm=dict(policy='fifo', priority=80, cpu=1),
                                 worker_default=dict(cpus=[8, 9]),
                                 by_controller=dict(
                                     left_arm_controller=dict(policy='rr', priority=40, cpu=6),
                                     right_arm_controller=dict(policy='fifo', priority=41, cpu=7),
                                     chassis_controller=dict(execution_mode='inline_rt'))))
        for host in cfg.active + cfg.inactive:
            params = cfg.controllers[host]['ros__parameters']
            dump = params['flight_recorder']['thread']
            self.assertEqual(dump, dict(policy='other', priority=0, nice=10, excluded_cpus=[1, 2, 3, 4, 5]))
            if host == 'chassis_controller':
                self.assertEqual(params['execution_mode'], 'inline_rt')
                self.assertNotIn('worker', params)
                continue
            self.assertEqual(params['execution_mode'], 'async_worker')
            worker = params['worker']
            self.assertEqual(worker['excluded_cpus'], [1, 2, 3, 4, 5])
            if host in ('left_arm_controller', 'right_arm_controller'):
                expected = ('rr', 40, 6) if host == 'left_arm_controller' else ('fifo', 41, 7)
                self.assertEqual((worker['policy'], worker['priority'], worker['cpu']), expected)
                self.assertNotIn('cpus', worker)
            else:
                self.assertEqual(worker['cpus'], [8, 9])
        self.assertNotIn('threading', cfg.controllers['controller_manager']['ros__parameters'])

    def test_cm_thread_parameters(self):
        def params(config):
            return config.controllers['controller_manager']['ros__parameters']

        self.assertNotIn('cm_thread', params(self.threaded({})))
        self.assertEqual(params(self.threaded(dict(cm=dict(policy='other', cpu=1, nice=5))))['cm_thread'],
                         dict(policy='other', priority=0, cpu=1, nice=5))
        self.assertEqual(params(self.threaded(dict(cm=dict(lock_memory=True))))['cm_thread'],
                         dict(policy='other', priority=0, nice=0, lock_memory=True, excluded_cpus=[2, 3, 4, 5]))
        self.assertNotIn('excluded_cpus', params(self.threaded(dict(cm={}), backend='mock'))['cm_thread'])
        with self.assertRaisesRegex(ValueError, 'lock_memory'):
            self.threaded(dict(cm=dict(lock_memory=1)))

    def test_threading_collision_gates(self):
        def worker(**kwargs):
            return dict(by_controller=dict(left_arm_controller=kwargs))

        cases = [
            (dict(typo={}), 'unknown'),
            (dict(by_controller=dict(typo={})), 'unknown'),
            (worker(typo=1), 'unknown'),
            (worker(execution_mode='inline_rt', cpu=7), 'inline_rt'),
            (worker(execution_mode='inline_rt', policy='other'), 'inline_rt'),
            (dict(cm=dict(cpu=1), **worker(cpu=1)), 'CM'),
            (worker(cpus=[4, 9]), 'torso_can'),
            (dict(cm=dict(cpus=[1, 2])), 'left_arm_can'),
            (dict(cm=dict(cpu=1), flight_recorder=dict(cpu=1)), 'CM'),
            (dict(flight_recorder=dict(cpu=5)), 'chassis_can'),
            (dict(by_controller=dict(left_arm_controller=dict(policy='fifo', priority=40, cpu=7),
                                     chassis_controller=dict(policy='rr', priority=30, cpus=[7]))), 'RT CPU'),
            (dict(cm=dict(policy='fifo', priority=60), **worker(policy='rr', priority=60)), 'CM priority'),
            (worker(policy='fifo', priority=90), 'bus priority'),
            (worker(policy='other', priority=1), 'priority'),
            (worker(policy='fifo', priority=10, nice=1), 'nice'),
            (worker(cpu=1, cpus=[7]), 'mutually exclusive'),
            (worker(cpus=[1, 1]), 'unique'),
            (worker(cpu=True), 'cpu'),
            (worker(policy='rr', priority=0), 'priority'),
            (worker(policy='bogus'), 'policy')]
        for table, reason in cases:
            with self.subTest(table=table), self.assertRaisesRegex(ValueError, reason):
                self.threaded(table)

    def test_threading_cli_and_bus_defaults(self):
        cfg = self.threaded(dict(cm=dict(cpu=2), by_controller=dict(
            left_arm_controller=dict(execution_mode='inline_rt'))), backend='mock', execution_mode='async_worker')
        left = cfg.controllers['left_arm_controller']['ros__parameters']
        self.assertEqual(left['execution_mode'], 'async_worker')
        self.assertEqual(left['worker']['excluded_cpus'], [2])
        path = self.root / 'site.yaml'
        path.write_text(yaml.safe_dump(dict(runtime=dict(threading=dict(
            worker_default=dict(cpu=2), by_controller=dict(piper_controller=dict(cpu=2)))))))
        cfg = load_robot(self.share, robot='piper', backend='real', execution_mode='inline_rt', overlay=str(path))
        self.assertNotIn('worker', cfg.controllers['piper_controller']['ros__parameters'])
        def loopback(patch):
            path.write_text(yaml.safe_dump(patch))
            return load_robot(self.share, config=str(self.root / 'v2/robot.yaml'), backend='real',
                              overlay=str(path)).controllers['arm_controller']['ros__parameters']
        self.assertEqual(loopback({})['worker']['excluded_cpus'], [2])
        with self.assertRaisesRegex(ValueError, 'bus priority'):
            loopback(dict(runtime=dict(threading=dict(worker_default=dict(policy='rr', priority=85)))))
        self.assertNotIn('worker', loopback(dict(hardware=dict(
            buses=dict(loopback=dict(scheduling=dict(cpu_affinity=-1)))))))

    def test_builtin_modes(self):
        for name in ('piper', 'xarm7', 'xarm7_dual', 'r1_pro', 'g1'):
            for mode in (('single', 'split') if name in ('xarm7_dual', 'r1_pro', 'g1') else ('single',)):
                for algorithm_mode in ('internal', 'external'):
                    with self.subTest(name=name, mode=mode, algorithm_mode=algorithm_mode):
                        cfg = load_robot(self.share, robot=name, mode=mode, algorithm_mode=algorithm_mode)
                        split_count = {'g1': 5, 'r1_pro': 4}.get(name, 2)
                        self.assertEqual(len(cfg.active), split_count if mode == 'split' else 1)
                        for host in cfg.active:
                            params = cfg.controllers[host]['ros__parameters']
                            self.assertIn(host, cfg.private_configs)
                            external = algorithm_mode == 'external' or (
                                name == 'r1_pro' and host in ('chassis_controller', 'whole_body_controller'))
                            self.assertEqual(params['algorithm'], 'external_algorithm_adapter'
                                             if external else 'joint_position_adapter')

    def test_joint_state_broadcaster_rate(self):
        cfg = load_robot(self.share, robot='piper')
        self.assertEqual(cfg.controllers['joint_state_broadcaster']['ros__parameters']['update_rate'], 50)
        cfg = load_robot(self.share, robot='piper', overlay=self.site(runtime=dict(update_rate_hz=20)))
        self.assertEqual(cfg.controllers['joint_state_broadcaster']['ros__parameters']['update_rate'], 20)

    def test_external_paths_and_precedence(self):
        self.spec['robot'] = 'custom'
        self.spec['runtime'].update(default_backend='gz', state_publish_rate_hz=87)
        self.spec['description']['real'] = str(self.root / 'hardware.xml')
        (self.root / 'hardware.xml').touch()
        self.spec['modes']['single']['internal']['overrides'] = {
            'piper_controller': {'algorithm': 'custom_plugin', 'state_publish_rate_hz': 125}}
        cfg = self.external(robot='nonexistent')
        self.assertEqual((cfg.robot, cfg.backend), ('custom', 'gz'))
        self.assertEqual(cfg.controllers['piper_controller']['ros__parameters']['state_publish_rate_hz'], 125)
        cfg = self.external(backend='real', algorithm='cli_plugin', state_publish_rate_hz='300')
        self.assertEqual(cfg.model, self.root / 'hardware.xml')
        params = cfg.controllers['piper_controller']['ros__parameters']
        self.assertEqual((params['algorithm'], params['state_publish_rate_hz']), ('cli_plugin', 300.))
        self.assertEqual(params['private_config_path'], str(self.root / 'joint_algorithm.yaml'))

    def test_package_model_in_arbitrary_morphology(self):
        model = self.root / 'humanoids' / 'lab' / 'model.urdf'
        model.parent.mkdir(parents=True)
        model.touch()
        self.spec['description']['sim'] = 'package://lab_description/humanoids/lab/model.urdf'
        self.spec['controllers_file'] = str(self.root / 'controllers.yaml')
        self.path.write_text(yaml.safe_dump(self.spec))
        def share(name):
            return self.root if name == 'lab_description' else self.share(name)
        cfg = load_robot(share, config='package://lab_description/robot.yaml')
        self.assertEqual(cfg.model, model)
        self.assertEqual(cfg.backend, 'mock')

    def test_execution(self):
        runtime = self.spec['runtime']
        runtime.update(execution_mode='inline_rt', inline_rt_budget_us=400,
                       inline_rt_overrun_policy='warn_only', inline_rt_max_consecutive_overruns=5)
        overrides = self.spec['modes']['single']['internal'].setdefault('overrides', {})
        overrides['piper_controller'] = dict(inline_rt_budget_us=500)
        params = self.external().controllers['piper_controller']['ros__parameters']
        self.assertEqual(params['execution_mode'], 'inline_rt')
        self.assertEqual(params['inline_rt_budget_us'], 500)
        self.assertEqual(params['inline_rt_overrun_policy'], 'warn_only')
        self.assertEqual(params['inline_rt_max_consecutive_overruns'], 5)
        cfg = self.external(execution_mode='async_worker')
        self.assertEqual(cfg.controllers['piper_controller']['ros__parameters']['execution_mode'], 'async_worker')
        for key, bad in [('execution_mode', 'inline'), ('inline_rt_overrun_policy', 'ignore'),
                         ('inline_rt_budget_us', -1), ('inline_rt_budget_us', True),
                         ('inline_rt_max_consecutive_overruns', 0)]:
            overrides['piper_controller'] = {key: bad}
            with self.assertRaisesRegex(ValueError, key):
                self.external()

    def test_worker_wakeup_overlay(self):
        path = self.root / 'site.yaml'
        path.write_text('runtime: {async_worker_wakeup: event, threading: {by_controller: {piper_controller: {async_worker_wakeup: polling}}}}')
        cfg = self.external(overlay=str(path))
        self.assertEqual(cfg.controllers['piper_controller']['ros__parameters']['async_worker_wakeup'], 'polling')
        self.assertEqual(cfg.controllers['piper_external_controller']['ros__parameters']['async_worker_wakeup'], 'event')
        with self.assertRaisesRegex(ValueError, 'async_worker_wakeup'):
            self.external(overlay=str(path), execution_mode='inline_rt')

    def test_external_driven_budget_and_topology(self):
        path = self.root / 'site.yaml'
        site = dict(hardware=dict(buses={
            'left_can': dict(execution_mode='external_driven', scheduling=None,
                             io_budget_us=100, max_rx_frames_per_cycle=32),
            'right_can': dict(execution_mode='external_driven', scheduling=None),
        }), runtime=dict(inline_rt_budget_us=400))
        def load():
            path.write_text(yaml.safe_dump(site))
            return load_robot(self.share, robot='xarm7_dual', backend='real', mode='split',
                              execution_mode='inline_rt', overlay=str(path))
        def parameters(config):
            return config.controllers['controller_manager']['ros__parameters']
        site['runtime']['threading'] = dict(cm=dict(cpu=2))
        cfg = load()
        self.assertEqual(parameters(cfg)['cm_thread']['cpu'], 2)
        self.assertIn('external_driven', cfg.urdf_xml)
        site['runtime']['inline_rt_budget_us'] = 401
        with self.assertRaisesRegex(ValueError, '50%'):
            load()
        site['runtime']['inline_rt_budget_us'] = 350
        left = site['hardware']['buses']['left_can']
        left['timing_mode'] = 'phase_lock'
        with self.assertRaisesRegex(ValueError, 'detached timing'):
            load()
        del left['timing_mode']
        left['scheduling'] = dict(cpu_affinity=4)
        with self.assertRaisesRegex(ValueError, 'excludes scheduling'):
            load()

    def test_inline_budget(self):
        self.external(execution_mode='inline_rt')  # inactive sibling excluded
        runtime = self.spec['runtime']
        runtime.update(execution_mode='inline_rt', inline_rt_budget_us=2001)
        with self.assertRaisesRegex(ValueError, 'cycle period'):
            self.external()
        runtime.update(inline_rt_budget_us=0)
        self.external()
        runtime.update(inline_rt_budget_us=1001)
        with self.assertRaisesRegex(ValueError, '50%'):
            self.external()

    def test_shared_inline_budget(self):
        for robot in ('xarm7_dual', 'r1_pro', 'g1'):
            with self.assertRaisesRegex(ValueError, '50%'):
                load_robot(self.share, robot=robot, mode='split', execution_mode='inline_rt')
        site = self.root / 'site.yaml'
        site.write_text('runtime: {inline_rt_budget_us: 500}')
        cfg = load_robot(self.share, robot='xarm7_dual', mode='split', runtime_profile='inline_rt', overlay=str(site))
        self.assertEqual(len(cfg.active), 2)
        site.write_text('runtime: {inline_rt_budget_us: 500}\ncontrollers: {left_arm_controller: {inline_rt_budget_us: 501}}')
        with self.assertRaisesRegex(ValueError, '50%'):
            load_robot(self.share, robot='xarm7_dual', mode='split', runtime_profile='inline_rt', overlay=str(site))

    def test_supervisor(self):
        self.assertFalse(self.external().use_supervisor)
        self.assertTrue(self.external(use_supervisor='true').use_supervisor)
        self.spec['runtime']['supervisor'] = True
        self.assertTrue(self.external().use_supervisor)
        self.assertFalse(self.external(use_supervisor='false').use_supervisor)
        with self.assertRaisesRegex(ValueError, 'use_supervisor'):
            self.external(use_supervisor='yes')
        for invalid in ('false', 1, None, {}):
            self.spec['runtime']['supervisor'] = invalid
            with self.assertRaisesRegex(ValueError, 'runtime.supervisor'):
                self.external()

    def test_flight_recorder(self):
        self.spec['runtime']['flight_recorder'] = dict(enabled=True, capacity=2048, post_trigger_frames=150)
        self.spec['modes']['single']['internal']['overrides'] = {
            'piper_controller': {'flight_recorder': {'capacity': 1024}}}
        cfg = self.external()
        for host, size in [('piper_controller', 1024), ('piper_external_controller', 2048)]:
            flight = cfg.controllers[host]['ros__parameters']['flight_recorder']
            self.assertEqual(flight, dict(enabled=True, capacity=size, post_trigger_frames=150))
        for key, value in [('enabled', 1), ('capacity', 0), ('post_trigger_frames', -1),
                           ('output_dir', ''), ('lock_memory', 'false'), ('typo', True)]:
            self.spec['runtime']['flight_recorder'] = {key: value}
            with self.assertRaisesRegex(ValueError, 'flight_recorder'):
                self.external()

    def test_invalid(self):
        for mode in ('other', 'split'):
            with self.assertRaisesRegex(ValueError, 'undefined mode'):
                self.external(mode=mode)
        plan = self.spec['modes']['single']['internal']
        for patch in ({'active': ['missing']}, {'inactive': ['piper_controller']}, {'overrides': {'ghost': {}}}):
            saved = dict(plan)
            plan.update(patch)
            with self.assertRaises(ValueError):
                self.external()
            plan.clear()
            plan.update(saved)
        self.spec['schema'] = 'invalid'
        with self.assertRaisesRegex(ValueError, 'schema'):
            self.external()
        for kwargs in ({}, {'config': '/missing'}, {'robot': 'not_here'}):
            with self.assertRaisesRegex(ValueError, 'available robots:.*g1.*piper.*r1_pro.*xarm7_dual'):
                load_robot(self.share, **kwargs)

    def test_g1_limits_and_bindings(self):
        cfg = load_robot(self.share, robot='g1')
        self.assertEqual(list(cfg.active), ['whole_body_controller'])
        split = load_robot(self.share, robot='g1', mode='split')
        self.assertEqual(set(split.active), set(cfg.inactive))
        self.assertEqual(set(split.inactive), set(cfg.active))
        urdf = ET.parse(cfg.model.with_name('g1_macro.xacro'))
        limits = {j.get('name'): tuple(float(j.find('limit').get(k))
                                       for k in ('lower', 'upper', 'velocity'))
                  for j in urdf.findall(".//joint[@type='revolute']")}
        self.assertEqual(len(limits), 29)
        control = ET.parse(cfg.model.with_name('g1.ros2_control.xacro'))
        self.assertEqual({j.get('name'): tuple(float(j.get(k)) for k in ('lo', 'hi', 'vmax'))
                          for j in control.findall('.//{*}g1_joint')}, limits)
        mj = ET.parse(cfg.model.parents[1] / 'mujoco/g1.xml')
        bounds = {n: values[:2] for n, values in limits.items()}
        self.assertEqual({j.get('name'): tuple(map(float, j.get('range').split()))
                          for j in mj.findall('.//joint')}, bounds)
        self.assertEqual({a.get('joint'): tuple(map(float, a.get('ctrlrange').split()))
                          for a in mj.findall('actuator/position')}, bounds)

        for algorithm in ('internal', 'external'):
            for mode in ('split', 'single'):
                current = load_robot(self.share, robot='g1', mode=mode, algorithm_mode=algorithm)
                claimed = []
                for host in current.active:
                    params = current.controllers[host]['ros__parameters']
                    names = params['command_bindings']['resource']
                    claimed.extend(names)
                    obs = params['observation_bindings']
                    self.assertEqual(obs['resource'], names * 2)
                    self.assertEqual(obs['kind'], ['position'] * len(names) + ['velocity'] * len(names))
                    self.assertEqual(params['estop_policies'], ['hold_position'] * len(names))
                    joints = current.private_configs[host]['joints']
                    if algorithm == 'external':
                        keys = ('min_pos', 'max_pos', 'max_vel')
                        expected = {n: limits[n] for n in names}
                    else:
                        keys = ('min', 'max', 'max_velocity')
                        expected = {n: limits[n] for n in names}
                    self.assertEqual({n: tuple(j[k] for k in keys) for n, j in joints.items()}, expected)
                self.assertCountEqual(claimed, list(limits))

    def test_xarm7_limits_and_bindings(self):
        for robot, prefixes in [('xarm7', ['']), ('xarm7_dual', ['left_', 'right_'])]:
            axes = [f'{prefix}joint{i}' for prefix in prefixes for i in range(1, 8)]
            cfg = load_robot(self.share, robot=robot, backend='mujoco')
            root = ET.fromstring(cfg.urdf_xml)
            limits = {j.get('name'): tuple(float(j.find('limit').get(k))
                                           for k in ('lower', 'upper', 'velocity'))
                      for j in root.findall("joint[@type='revolute']")}
            self.assertEqual(list(limits), axes)
            keys = ('min', 'max', 'max_velocity')
            control = root.find('ros2_control')
            self.assertEqual({j.get('name'): tuple(float(j.findtext(f"param[@name='{k}']")) for k in keys)
                              for j in control.findall('joint')}, limits)
            mj = ET.parse(control.findtext("hardware/param[@name='mujoco_model']"))
            for path, key, field in [('worldbody//joint', 'name', 'range'),
                                     ('actuator/position', 'joint', 'ctrlrange')]:
                rows = mj.findall(path)
                self.assertEqual([e.get(key) for e in rows], axes)
                for e in rows:
                    self.assertEqual(tuple(map(float, e.get(field).split())), limits[e.get(key)][:2])
            for mode in (['single', 'split'] if len(prefixes) == 2 else ['single']):
                for algo in ('internal', 'external'):
                    current = load_robot(self.share, robot=robot, mode=mode, algorithm_mode=algo)
                    claimed = []
                    for host in current.active:
                        params = current.controllers[host]['ros__parameters']
                        names = params['command_bindings']['resource']
                        claimed.extend(names)
                        self.assertEqual(params['estop_policies'], ['hold_position'] * len(names))
                        private = current.private_configs[host]['joints']
                        fields = keys if algo == 'internal' else ('min_pos', 'max_pos', 'max_vel')
                        self.assertEqual({n: tuple(j[k] for k in fields) for n, j in private.items()},
                                         {n: limits[n] for n in names})
                    self.assertEqual(claimed, axes)

    def test_r1_pro_limits_and_bindings(self):
        cfg = load_robot(self.share, robot='r1_pro', mode='split')
        self.assertEqual(cfg.active, ['left_arm_controller', 'right_arm_controller', 'torso_controller', 'chassis_controller'])
        self.assertEqual(cfg.inactive, ['whole_body_controller'])
        control = ET.parse(cfg.model.with_name('r1_pro.ros2_control.xacro'))
        # Read the macro calls directly.
        macro = control.find(".//{*}macro[@name='r1_joint']")
        default = float(macro.get('params').split('vmax:=')[1])
        limits = {j.get('name'): (float(j.get('lo')), float(j.get('hi')), float(j.get('vmax', default)))
                  for j in control.findall('.//{*}r1_joint')}
        self.assertEqual(len(limits), 18)
        for call in control.findall('.//{*}r1_wheel_joint'):
            for j in control.findall(".//{*}macro[@name='r1_wheel_joint']/joint"):
                name = j.get('name').replace('${idx}', call.get('idx'))
                limits[name] = tuple(float(j.findtext(f"param[@name='{key}']"))
                                     for key in ('min', 'max', 'max_velocity'))
        self.assertEqual(len(limits), 24)
        model = ET.parse(cfg.model.parents[1] / 'mujoco/r1_pro.xml')
        actuators = {a.get('name'): a for a in model.find('actuator')}
        self.assertEqual(set(actuators), set(limits))
        split = []
        for host in cfg.active + cfg.inactive:
            params = cfg.controllers[host]['ros__parameters']
            bindings = params['command_bindings']
            names = bindings['resource']
            if host in cfg.active:
                split.extend(names)
            else:
                self.assertCountEqual(names, limits.keys())
            private = cfg.private_configs[host]
            self.assertCountEqual(names, private['joints'].keys())
            keys = (('min', 'max', 'max_velocity') if params['algorithm'] == 'joint_position_adapter'
                    else ('min_pos', 'max_pos', 'max_vel'))
            for name, channel, policy in zip(names, bindings['channel'], params['estop_policies'], strict=True):
                drive = name.startswith('wheel_motor')
                self.assertEqual(channel, 'velocity' if drive else 'position')
                self.assertEqual(policy, 'zero_velocity' if drive else 'hold_position')
                # URDF exports round R1 position bounds to eight decimal places.
                for value, expected in zip((private['joints'][name][k] for k in keys), limits[name]):
                    self.assertAlmostEqual(value, expected, delta=1e-8)
                actuator = actuators[name]
                self.assertEqual((actuator.tag, actuator.get('joint')), (channel, name))
                lo, hi, vel = limits[name]
                self.assertEqual(tuple(map(float, actuator.get('ctrlrange').split())),
                                 (-vel, vel) if drive else (lo, hi))
        self.assertCountEqual(split, limits.keys())

    def test_sources(self):
        self.assertTrue({'piper', 'g1', 'xarm7', 'xarm7_dual', 'r1_pro'} <= discover_robots(self.share).keys())
        def missing(name):
            raise LookupError(name)
        fake = self.root / 'share/test_package/preset.yaml'
        fake.parent.mkdir(parents=True)
        fake.touch()
        for env in ('COLCON_PREFIX_PATH', 'CMAKE_PREFIX_PATH', 'AMENT_PREFIX_PATH'):
            with patch.dict(os.environ, {env: str(self.root)}, clear=True):
                self.assertEqual(resolve_file('package://test_package/preset.yaml', self.root, missing), fake)
        with patch.dict(os.environ, {}, clear=True):
            path = resolve_file(PIPER_HARDWARE, self.root, missing)
            profile = yaml.safe_load(path.read_text())
            self.assertEqual(profile['buses']['arm_can']['backend'], 'canfd')
            self.assertEqual(profile['buses']['arm_can']['endpoint'], 'can0')
        with self.assertRaises(ValueError):
            resolve_file('package://bad/../config', self.root, missing)

    def site(self, **patches):
        path = self.root / 'site.yaml'
        path.write_text(yaml.safe_dump(patches))
        return str(path)

    def test_limit_guards(self):
        base = load_robot(self.share, robot='piper')
        def compile_with(xml=base.urdf_xml, **limit):
            return load_robot(self.share, robot='piper', urdf_xml=xml,
                              overlay=self.site(hardware={'limits': {'joint1': limit}}))
        for limits in [dict(min=-4), dict(max=4), dict(max_velocity=6), dict(max_velocity=0),
                       dict(min=1, max=0), dict(allow_exceed_urdf='true', max=4)]:
            with self.assertRaises(ValueError):
                compile_with(**limits)
        self.assertEqual(compile_with(max=4, allow_exceed_urdf=True).limits['joint1']['max'], 4)
        self.assertEqual(compile_with(max=1).private_configs['piper_controller']['joints']['joint1']['max'], 1)
        for key, field in [('lower', 'min'), ('upper', 'max'), ('velocity', 'max_velocity')]:
            root = ET.fromstring(base.urdf_xml)
            del root.find("joint[@name='joint1']/limit").attrib[key]
            xml = ET.tostring(root)
            with self.assertRaisesRegex(ValueError, field):
                compile_with(xml)
            compile_with(xml, **{field: base.limits['joint1'][field]})

    def test_async_output_timeout(self):
        for timeout in (-1, 0, 75):
            cfg = load_robot(self.share, robot='piper',
                             overlay=self.site(runtime=dict(async_output_timeout_ms=timeout)))
            params = cfg.controllers[cfg.active[0]]['ros__parameters']
            self.assertEqual(params['async_output_timeout_ms'], timeout)
        for invalid in (-2, 1.5, True, 2**63):
            with self.assertRaisesRegex(ValueError, 'async_output_timeout_ms'):
                load_robot(self.share, robot='piper',
                           overlay=self.site(runtime=dict(async_output_timeout_ms=invalid)))

    def test_overlay_and_sensors(self):
        base = load_robot(self.share, robot='xarm7_dual')
        root = ET.fromstring(base.urdf_xml)
        imu = ET.SubElement(root.find('ros2_control'), 'sensor', name='imu')
        ET.SubElement(imu, 'state_interface', name='angular_velocity.z')
        site = self.site(runtime=dict(update_rate_hz=250, default_mode='split', stream_default_ttl_ms=80,
                                      supervisor=dict(enabled=True, publish_hz=10, host_timeout_s=2,
                                                      joint_state_timeout_s=3)),
                         controllers={'left_arm_controller': dict(observe_sensors=['imu'], dt_s=0.003)},
                         sensors={'imu': dict(unit='rad_per_s', kind='velocity', optional=True,
                                              interfaces=['angular_velocity.z', 'missing'])})
        cfg = load_robot(self.share, robot='xarm7_dual', overlay=site, urdf_xml=ET.tostring(root))
        self.assertEqual(len(cfg.active), 2)
        left, right = [cfg.controllers[h]['ros__parameters'] for h in cfg.active]
        self.assertEqual((left['dt_s'], right['dt_s'], left['stream_default_ttl_ms']), (0.003, 0.004, 80))
        self.assertEqual(left['observation_bindings']['interface'][-1], 'angular_velocity.z')
        self.assertTrue(cfg.use_supervisor)
        self.assertEqual(cfg.supervisor_params, dict(publish_hz=10., host_silent_timeout_s=2., js_dropout_timeout_s=3.))

    def test_third_party(self):
        profile = self.root / 'custom.yaml'
        profile.write_text('schema: unistackbot.algorithm_profile/1\nalgorithm: /tmp/custom.so\nparams: {gain: 4}')
        cfg = load_robot(self.share, robot='g1', algorithm_profile=str(profile))
        self.assertEqual(cfg.private_configs['whole_body_controller'], {'gain': 4})
        self.assertIn(str(profile), cfg.loaded_files)

    def test_real_hardware_profile(self):
        legacy = self.root / 'legacy.yaml'
        legacy.write_text('schema: unistackbot.hardware/1\nbus: {type: canfd, endpoint: can0}\n'
                          'robot_system: {export_bus_state: false, disabled_hold_policy: hold_position}\n')
        hw = self.root / 'hardware.yaml'
        hw.write_text(f'schema: unistackbot.hardware/1\nextends: {legacy}\n'
                      'bus:\n  type: serial\n  endpoint: /dev/ttyUSB0\n')
        xml = load_robot(self.share, robot='piper').urdf_xml.replace(
            'unistackbot_sim_control/SimControlHardware', 'unistackbot_robot_system/RobotSystem')
        for profile, bus, endpoint in [(str(legacy), 'canfd', 'can0'), (str(hw), 'serial', '/dev/ttyUSB0')]:
            with self.subTest(profile=profile):
                cfg = load_robot(self.share, robot='piper', backend='real', real_description=str(self.root/'arm.urdf'),
                                 hardware_profile=profile, urdf_xml=xml)
                control = ET.fromstring(cfg.urdf_xml).find('ros2_control')
                self.assertEqual(control.findtext("hardware/param[@name='bus']"), bus)
                self.assertEqual(control.findtext("hardware/param[@name='endpoint']"), endpoint)
                self.assertEqual(control.findtext("hardware/param[@name='export_bus_state']"), 'false')
                self.assertEqual(control.findtext("joint/param[@name='disabled_policy']"), 'hold_position')

    def test_builtin_hardware_sources(self):
        for name in ('piper', 'xarm7', 'xarm7_dual', 'r1_pro', 'g1'):
            with self.subTest(robot=name):
                cfg = load_robot(self.share, robot=name)
                uri = f'package://unistackbot_bus/config/robots/{name}/default.yaml'
                self.assertIn(str(resolve_file(uri, self.root, self.share)), cfg.loaded_files)
                self.assertFalse((discover_robots(self.share)[name].parent / 'hardware').exists())
                self.assertIsNone(ET.fromstring(cfg.urdf_xml).find("ros2_control/hardware/param[@name='bus']"))

    def custom_manifest(self):
        self.spec = yaml.safe_load(discover_robots(self.share)['piper'].read_text())
        self.spec['robot'] = 'lab_arm'
        del self.spec['profiles']['hardware']

    def test_optional_hardware(self):
        self.custom_manifest()
        site = self.site(hardware={'limits': {'joint1': {'max_velocity': 0.8}}})
        for profiles in ({}, {'hardware': None}, {'hardware': ''}):
            self.spec['profiles'].update(profiles)
            cfg = self.external(overlay=site)
            self.assertEqual(cfg.limits['joint1']['max_velocity'], 0.8)
            self.assertFalse(any('/hardware/' in f for f in cfg.loaded_files))

    def test_local_hardware_and_precedence(self):
        self.custom_manifest()
        directory = self.root / 'hardware'
        directory.mkdir()
        for name, speed in [('custom', 0.4), ('default', 1.0)]:
            (directory / f'{name}.yaml').write_text(
                f'schema: unistackbot.hardware/1\nlimits:\n  joint1:\n    max_velocity: {speed}\n')
        self.assertEqual(self.external().limits['joint1']['max_velocity'], 1.0)
        self.spec['profiles']['hardware'] = 'custom'
        cfg = self.external()
        self.assertEqual(cfg.limits['joint1']['max_velocity'], 0.4)
        self.assertIn(str(directory/'custom.yaml'), cfg.loaded_files)
        self.spec['robot'] = 'piper'
        cfg = self.external(hardware_profile='default')
        self.assertIn(str(resolve_file(PIPER_HARDWARE, self.root, self.share)), cfg.loaded_files)
        self.assertNotIn(str(directory/'default.yaml'), cfg.loaded_files)
        self.assertEqual(self.external(hardware_profile='hardware/default.yaml').limits['joint1']['max_velocity'], 1.0)

    def test_missing_hardware(self):
        self.custom_manifest()
        for name in ('default', 'nonexistent'):
            with self.assertRaises(ValueError) as error:
                self.external(hardware_profile=name)
            self.assertIn(f'package://unistackbot_bus/config/robots/lab_arm/{name}.yaml', str(error.exception))
            self.assertIn(str(self.root/'hardware'/f'{name}.yaml'), str(error.exception))
        self.spec['profiles']['hardware'] = 'default'
        with self.assertRaisesRegex(ValueError, 'default.yaml'):
            self.external()
        for path in ('missing.yaml', 'package://unistackbot_bus/missing.yaml'):
            with self.assertRaisesRegex(ValueError, 'missing.yaml'):
                self.external(hardware_profile=path)

    def test_broken_default_is_not_optional(self):
        self.custom_manifest()
        directory = self.root / 'hardware'
        directory.mkdir()
        (directory / 'default.yaml').write_text('schema: unistackbot.hardware/1\nextends: missing.yaml')
        with self.assertRaisesRegex(ValueError, 'missing.yaml'):
            self.external()

    def test_dump(self):
        result = subprocess.check_output([sys.executable, str(BRINGUP / 'scripts/dump_robot_config.py'),
                                          '--robot', 'g1', '--runtime-profile', 'inline_rt', '--format', 'json'])
        report = json.loads(result)
        self.assertEqual(len(report['private_configs']['whole_body_controller']['joints']), 29)
        self.assertIn('controller_manager', report['controllers'])
        self.assertEqual(report['validation']['limits'], 'passed')

    def test_duplicate_and_single_expansion(self):
        import xacro
        for name in ('a', 'b'):
            directory = self.root / 'share' / name / 'robots/sample'
            directory.mkdir(parents=True)
            (directory / 'robot.yaml').touch()
        with patch('ament_index_python.resources.get_resources', return_value={'a': self.root, 'b': self.root}):
            with self.assertRaisesRegex(ValueError, 'duplicate robot'):
                discover_robots()
        with patch.object(xacro, 'process_file', wraps=xacro.process_file) as expand:
            cfg = load_robot(self.share, robot='xarm7_dual', backend='gz', output_dir=self.root)
            expand.assert_called_once()
        params = cfg.write_parameters(self.root)
        self.assertEqual(ET.fromstring(cfg.urdf_xml).findtext('gazebo/plugin/parameters'), str(params))
        self.assertEqual(yaml.safe_load(params.read_text()), cfg.controllers)
        for host in cfg.private_configs:
            private = Path(cfg.controllers[host]['ros__parameters']['private_config_path'])
            self.assertEqual(yaml.safe_load(private.read_text()), cfg.private_configs[host])

    def test_hardware_v2_models(self):
        for name, expected in [('xarm7', {'arm_can': 7}),
                               ('xarm7_dual', {'left_can': 7, 'right_can': 7}),
                               ('piper', {'arm_can': 7}),
                               ('r1_pro', {'left_arm_can': 7, 'right_arm_can': 7, 'torso_can': 4, 'chassis_can': 6}),
                               ('g1', {'legs_can': 12, 'upper_can': 17})]:
            with self.subTest(robot=name):
                real = load_robot(self.share, robot=name, backend='real')
                root = ET.fromstring(real.urdf_xml)
                systems = root.findall('ros2_control')
                self.assertEqual([s.get('name') for s in systems], list(expected))
                self.assertNotIn('SimControlHardware', real.urdf_xml)
                all_axes = set()
                for i, system in enumerate(systems):
                    self.assertEqual(system.findtext('hardware/plugin'), 'unistackbot_robot_system/RobotSystem')
                    bus = {p.get('name'): p.text for p in system.findall('hardware/param')}
                    self.assertEqual((bus['bus'], bus['endpoint'], bus['allow_legacy_motion_params']),
                                     ('canfd', f'can{i}', 'true'))
                    self.assertEqual(len(system.findall('joint')), expected[system.get('name')])
                    for j, axis in enumerate(system.findall('joint'), 1):
                        n = axis.get('name')
                        self.assertNotIn(n, all_axes)
                        all_axes.add(n)
                        params = {p.get('name'): p.text for p in axis.findall('param')}
                        self.assertEqual(float(params['max_velocity']), real.limits[n]['max_velocity'])
                        self.assertEqual({s.get('name') for s in axis.findall('state_interface')},
                                         {'position', 'velocity', 'effort', 'feedback_valid', 'feedback_stamp_hi', 'feedback_stamp_lo'})
                        drive = n.startswith('wheel_motor')
                        self.assertEqual(axis.find('command_interface').get('name'), 'velocity' if drive else 'position')
                        self.assertEqual(params['disabled_policy'], 'stop' if drive else 'hold_position')
                        if name in ('xarm7', 'xarm7_dual'):
                            self.assertEqual(params['protocol'], 'dm4340' if j <= 3 else 'dm4310')
                            self.assertEqual((int(params['can_send_id']), int(params['can_recv_id'])), (j, 16+j))
                            self.assertEqual(real.limits[n]['max_velocity'], 3.14)
                self.assertEqual(len(all_axes), sum(expected.values()))
                for backend in ('mock', 'mujoco', 'gz'):
                    cfg = load_robot(self.share, robot=name, backend=backend)
                    self.assertEqual(cfg.limits, real.limits)
                    self.assertEqual(cfg.private_configs, real.private_configs)
                    for host in cfg.active + cfg.inactive:
                        for key in ('command_bindings', 'observation_bindings', 'estop_policies'):
                            self.assertEqual(cfg.controllers[host]['ros__parameters'][key],
                                             real.controllers[host]['ros__parameters'][key])

    def test_dynamic_gains(self):
        self.spec = yaml.safe_load((self.share('unistackbot_description')/'robots/piper/robot.yaml').read_text())
        channels = ['position', 'velocity', 'effort', 'stiffness', 'damping']
        self.spec['resource_overrides'] = {'joint1': {'channels': channels}}
        axis = dict(gains=dict(kp=20, kd=2), limits=dict(max_kp=40, max_kd=4))

        def load(backend):
            overlay = self.site(hardware={'parts': {'piper': {'joints': {'joint1': axis}}}})
            return self.external(backend=backend, overlay=overlay, algorithm_mode='external')

        for backend in ('mock', 'real'):
            cfg = load(backend)
            joint = ET.fromstring(cfg.urdf_xml).find("ros2_control/joint[@name='joint1']")
            self.assertEqual([c.get('name') for c in joint.findall('command_interface')], channels)
            if backend == 'real':
                self.assertEqual(joint.findtext("param[@name='dynamic_gains']"), 'true')
            host = 'piper_external_controller'
            binding = cfg.controllers[host]['ros__parameters']['command_bindings']
            self.assertEqual(binding['resource'][:5], ['joint1'] * 5)
            self.assertEqual(binding['channel'][:5], channels)
            rows = cfg.private_configs[host]['joints']
            self.assertNotIn('max_kp', rows['joint2'])
            self.assertEqual([rows['joint1'][k] for k in ('max_kp', 'max_kd', 'default_kp', 'default_kd')],
                             [40, 4, 20, 2])
        for backend in ('mujoco', 'gz'):
            with self.assertRaisesRegex(ValueError, 'software PD'):
                load(backend)
        for limits in ({}, {'max_kp': 40}, {'max_kp': 19, 'max_kd': 4}, {'max_kd': 4}):
            axis['limits'] = limits
            with self.assertRaises(ValueError):
                load('mock')
        axis['limits'] = dict(max_kp=40, max_kd=4)
        for bad in ([], ['position'] * 2, ['stiffness'], ['unsupported']):
            self.spec['resource_overrides']['joint1']['channels'] = bad
            with self.assertRaises(ValueError):
                load('mock')
        self.spec['resource_overrides']['joint1'] = dict(channel='position', channels=channels)
        with self.assertRaises(ValueError):
            load('mock')

    def test_board_generation(self):
        fixture = BRINGUP.parent/'test/fixtures/real_udp_loopback/v2'
        self.assertNotIn('<ros2_control', (fixture/'arm.urdf').read_text())
        hw = self.root/'udp.yaml'
        hw.write_text(f"""schema: unistackbot.hardware/2
extends: {fixture/'board.yaml'}
buses:
  loopback:
    command_timeout_s: 0.125
    timing_mode: detached
device_profiles:
  arm_motor:
    gains: {{kp: 1, kd: 2, pcl_kp: 3}}
gain_sets:
  test:
    kp: [10, 20, 30, 40, 50, 60]
    pcl_kp: [1, 2, 3, 4, 5, 6]
parts:
  arm:
    gain_set: test
    joint_order: [joint2, joint1, joint3, joint4, joint5, joint6]
    joints:
      joint2:
        gains: {{kp: 11}}
        limits: {{max_velocity: 0.9}}
""")
        site = self.site(hardware={'parts': {'arm': {'enabled': False, 'joints': {
            'joint1': {'limits': {'max_velocity': 0.8}}}}}, 'limits': {'joint2': {'max_velocity': 0.6}}})
        cfg = load_robot(self.share, config=str(fixture/'robot.yaml'), backend='real',
                         hardware_profile=str(hw), overlay=site)
        system = ET.fromstring(cfg.urdf_xml).find('ros2_control')
        self.assertEqual(system.findtext("hardware/param[@name='endpoint']"), '127.0.0.1:39001:39002')
        self.assertEqual(system.findtext("hardware/param[@name='board_ctrl_words']"), '0x04,0x00,0x00,0x00')
        self.assertEqual(system.findtext("hardware/param[@name='timing_mode']"), "detached")
        self.assertEqual(system.findtext("hardware/param[@name='command_timeout_s']"), "0.125")
        self.assertEqual(system.find('joint').get('name'), 'joint2')
        rows = {j.get('name'): {p.get('name'): p.text for p in j.findall('param')} for j in system.findall('joint')}
        self.assertTrue(all(p['motion'] == 'false' for p in rows.values()))
        self.assertEqual([float(rows['joint2'][k]) for k in ('kp','kd','slot_pcl_kp','max_velocity')], [11,2,1,0.6])
        self.assertEqual(float(rows['joint1']['kp']), 20)
        self.assertEqual(cfg.limits['joint1']['max_velocity'], 0.8)
        self.assertEqual(cfg.private_configs['arm_controller']['joints']['joint2']['max_velocity'], 0.6)

    def test_hardware_v2_rejections(self):
        fixture = BRINGUP.parent/'test/fixtures/real_udp_loopback/v2/robot.yaml'
        for patch_data in [
                {'safety_groups': {}}, {'device_profiles': {'arm_motor': {'adrc': 1}}},
                {'buses': {'loopback': {'endpoint': 'bad'}}},
                {'buses': {'loopback': {'connection': {'bind_ip': '127.0.0.1'}}}},
                {'buses': {'loopback': {'board_ctrl_words': [0, 0, 0, 256]}}},
                {"buses": {"loopback": {"command_timeout_s": 0}}},
                {"buses": {"loopback": {"timing_mode": "invalid"}}},
                {'buses': {'loopback': {'rate_hz': '500'}}},
                {'parts': {'arm': {'bus': 'missing'}}},
                {'parts': {'arm': {'enabled': False, 'joints': {'joint1': {'motion': True}}}}},
                {'parts': {'arm': {'joints': {'ghost': {}}}}},
                {'parts': {'arm': {'joints': {'joint1': {'address': {'slot_motor': 256}}}}}},
                {'parts': {'arm': {'joints': {'joint1': {'limits': {'max': 2}}}}}},
                {'parts': {'other': {'bus': 'loopback', 'joints': {'joint1': {}}}}},
                {'parts': {'arm': {'gain_set': 'g', 'joint_order': [f'joint{i}' for i in range(1, 7)]}},
                 'gain_sets': {'g': {'kp': [1]}}}]:
            with self.subTest(patch=patch_data), self.assertRaises(ValueError):
                load_robot(self.share, config=str(fixture), backend='real', overlay=self.site(hardware=patch_data))

    def test_hardware_versions(self):
        hw = self.root/'hw.yaml'
        base = self.root/'base.yaml'
        for version, parent in [(1, 2), (2, 1), (2, 2)]:
            hw.write_text(f'schema: unistackbot.hardware/{version}\nextends: base.yaml')
            extra = '\nextends: hw.yaml' if version == parent else ''
            base.write_text(f'schema: unistackbot.hardware/{parent}{extra}')
            with self.assertRaisesRegex(ValueError, 'cyclic|same schema'):
                load_robot(self.share, robot='piper', hardware_profile=str(hw))
        hw.write_text('schema: unistackbot.hardware/2\nbuses: {}\nbuses: {}')
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            load_robot(self.share, robot='piper', hardware_profile=str(hw))

    def test_wbc_model_and_end_frames(self):
        out = self.root / 'wbc_out'
        out.mkdir()
        wbc_profile = self.root / 'wbc_profile.yaml'
        wbc_profile.write_text(yaml.safe_dump(dict(
            schema='unistackbot.algorithm_profile/1',
            algorithm='unistackbot_wbc_plugins/wbc_arm',
            needs_model=True,
            limits_injection='none',
            params=dict(default_max_velocity=2.0),
        )))
        chassis_profile = self.root / 'chassis_profile.yaml'
        chassis_profile.write_text(yaml.safe_dump(dict(
            schema='unistackbot.algorithm_profile/1',
            algorithm='unistackbot_chassis_plugins/swerve_chassis',
            limits_injection='none',
            params={},
        )))
        site = self.site(algorithms=dict(
            upper_body_controller=dict(algorithm='unistackbot_wbc_plugins/wbc_arm', needs_model=True),
        ))
        cfg = load_robot(
            self.share, robot='r1_pro', mode='wheeled_manipulator',
            algorithm_profile='internal', overlay=site, output_dir=str(out))
        self.assertEqual(cfg.active, ['upper_body_controller', 'chassis_controller'])
        self.assertEqual(cfg.inactive, ['whole_body_controller'])
        upper = cfg.controllers['upper_body_controller']['ros__parameters']
        self.assertEqual(upper['end_frames'], ['left_arm_link7', 'right_arm_link7'])
        self.assertEqual(upper['model_path'], str((out / 'model.urdf').resolve()))
        cfg.write_parameters(out)
        self.assertTrue((out / 'model.urdf').is_file())
        self.assertIn('<robot', (out / 'model.urdf').read_text())
        bad_site = self.site(algorithms=dict(upper_body_controller=dict(needs_model='yes')))
        with self.assertRaisesRegex(ValueError, 'needs_model'):
            load_robot(self.share, robot='r1_pro', mode='wheeled_manipulator', overlay=bad_site)
        del wbc_profile, chassis_profile
