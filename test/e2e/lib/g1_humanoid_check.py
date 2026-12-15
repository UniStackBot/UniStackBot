"""Exercise the G1 command contract through public ROS interfaces."""
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_prefix
from controller_manager_msgs.srv import ListControllers, ListHardwareComponents, SwitchController
from std_msgs.msg import Bool
from unistackbot_interface.msg import SystemAlert
from unistackbot_interface.srv import EmergencyStop

from host_closed_loop import Checks


def bilateral(side, parts):
    return [f'{side}_{part}_joint' for part in parts.split()]


LEG = 'hip_pitch hip_roll hip_yaw knee ankle_pitch ankle_roll'
ARM = 'shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw'
GROUPS = {
    'left_leg_controller': bilateral('left', LEG),
    'right_leg_controller': bilateral('right', LEG),
    'waist_controller': bilateral('waist', 'yaw roll pitch'),
    'left_arm_controller': bilateral('left', ARM),
    'right_arm_controller': bilateral('right', ARM),
}
SPLIT = list(GROUPS)
SINGLE = ['whole_body_controller']
ALL = sum(GROUPS.values(), [])
GROUPS[SINGLE[0]] = ALL


def interface(name):
    return name + '/position'


def latched(client):
    s = client.state
    return (s.protection_latched and s.protection_reason == 'emergency_stop_active'
            and s.stop_phase_state == 2)


def release(client):
    assert client.call(client.estop, EmergencyStop.Request(enable=False)).success
    response = client.recover()
    assert response.accepted, response


class Robot(Checks):
    window = None

    def sample(self, msg):
        super().sample(msg)
        if self.window is not None:
            self.window.append(self.positions)

    def ready(self, mock):
        self.stop = self.node.create_publisher(Bool, '/robot/emergency_stop', 1)
        active = SPLIT if mock else SINGLE
        self.clients = {h: self.host(h, h in active) for h in GROUPS}
        self.client = self.clients[active[0]]
        self.wait(lambda: self.stop.get_subscription_count() >= 6, 'broadcast including standby')
        hw = self.node.create_client(ListHardwareComponents, '/controller_manager/list_hardware_components')
        expected = ('unistackbot_sim_control/SimControlHardware' if mock
                    else 'mujoco_ros2_control/MujocoSystemInterface')
        components = self.client.call(hw, ListHardwareComponents.Request()).component
        assert any(c.class_type == expected and c.state.label == 'active' for c in components)
        print('PASS active', expected)
        self.ownership(active)

    def ownership(self, active):
        response = self.client.call(self.manager, ListControllers.Request())
        controllers = {c.name: c for c in response.controller}
        claims = []
        for h, names in GROUPS.items():
            c = controllers[h]
            assert c.state == ('active' if h in active else 'inactive'), (h, c.state)
            expected = {interface(n) for n in names} if h in active else set()
            assert set(c.claimed_interfaces) == expected, c
            claims.extend(c.claimed_interfaces)
        assert len(claims) == len(set(claims)) == 29
        print('PASS 29 unique claims', active, flush=True)

    def exchange(self, old, new):
        service = self.node.create_client(SwitchController, '/controller_manager/switch_controller')
        request = SwitchController.Request(activate_controllers=new, deactivate_controllers=old,
                                           strictness=SwitchController.Request.STRICT)
        before = self.positions.copy()
        self.max_jump = 0.
        assert self.client.call(service, request).ok
        self.wait(lambda: all(c.state.anchored == (h in new) for h, c in self.clients.items()),
                  'strict handover')
        self.ownership(new)
        if new == SINGLE:
            whole = self.clients[new[0]]
            self.wait(lambda: latched(whole), 'standby inherited emergency stop')
            release(whole)
        self.observe(50)
        assert self.max_jump < .01 and self.matches(ALL, [before[n] for n in ALL], .01)
        print('PASS maximum sample jump', self.max_jump)

    def observe(self, count):
        start = self.samples
        self.wait(lambda: self.samples >= start + count, f'{count} joint samples')

    def track(self, active, value):
        for h in active:
            names = GROUPS[h]
            self.clients[h].stream(names, [value] * len(names))
        targets = [value] * len(ALL)
        self.wait(lambda: self.matches(ALL, targets, .003), f'29 axes reached {value}')
        self.observe(100)
        assert self.matches(ALL, targets, .003)
        print('PASS settled max error', max(abs(self.positions[n] - value) for n in ALL))

    def emergency(self, active, physical=False):
        self.stop.publish(Bool(data=True))
        self.wait(lambda: all(latched(self.clients[h]) for h in active), 'emergency stop latched')
        frozen = self.positions
        self.window = []
        for h in active:
            names = GROUPS[h]
            reply = self.clients[h].submit(0, names, [.01] * len(names))
            assert (reply.admission, reply.reason_code) == (2, 13), reply
        self.observe(180)
        window, self.window = self.window, None
        drift = max(abs(pos[n] - frozen[n]) for pos in window for n in ALL)
        print('stop drift', drift)
        assert drift < (.01 if physical else 1e-5)
        assert all(latched(self.clients[h]) for h in active)
        print('PASS hold and rejection code 13')

    def physical(self):
        self.track(SINGLE, .04)
        whole = self.clients[SINGLE[0]]
        whole.stream(ALL, [-.04] * len(ALL))
        knee = 'left_knee_joint'
        self.wait(lambda: .005 < self.positions[knee] < .025, 'knee in motion')
        self.emergency(SINGLE, physical=True)
        assert self.positions[knee] > -.02
        release(whole)
        self.track(SINGLE, -.04)

    def mock(self, folder):
        self.alert = None

        def receive(msg):
            self.alert = msg

        self.node.create_subscription(SystemAlert, '/supervisor/alerts', receive, 10)
        self.wait(lambda: self.alert and self.alert.state == SystemAlert.STATE_OK
                  and set(self.alert.device_locations) == set(ALL)
                  and not any(self.alert.device_codes) and not any(self.alert.bus_codes),
                  'supervisor healthy, 29 devices')
        self.track(SPLIT, .04)
        self.emergency(SPLIT)

        def stopped():
            system = dict(zip(self.alert.system_locations, self.alert.system_codes))
            return self.alert.state == SystemAlert.STATE_FAULT and all(system.get(h) == 5 for h in SPLIT)

        self.wait(stopped, 'five HOST_ESTOP')
        tool = Path(get_package_prefix('unistackbot_tool')) / 'lib/unistackbot_tool/inspect_flight_mcap.py'
        for h in SPLIT:
            pattern = f'{h}_emergency_stop_*.mcap'
            self.wait(lambda: any(folder.glob(pattern)), h + ' automatic MCAP')
            path, = folder.glob(pattern)
            subprocess.run([sys.executable, tool, path, '--assert-monotonic',
                            '--assert-trigger', 'emergency_stop', '--min-post', '100'], check=True)
            release(self.clients[h])
        self.wait(lambda: self.alert.state == SystemAlert.STATE_OK, 'supervisor recovered')
        self.exchange(SPLIT, SINGLE)
        self.track(SINGLE, -.04)
        self.exchange(SINGLE, SPLIT)
        self.track(SPLIT, .03)


def gazebo(path):
    doc = ET.parse(path)
    assert doc.findtext('ros2_control/hardware/plugin') == 'gz_ros2_control/GazeboSimSystem'
    expected = Path(path).parent / 'generated/controllers.yaml'
    assert expected.is_file()
    assert doc.findtext("gazebo/plugin[@filename='gz_ros2_control-system']/parameters") == str(expected)
    joints = doc.findall('ros2_control/joint')
    assert len(joints) == 29 and {j.get('name') for j in doc.findall('joint')} >= set(ALL)
    assert {j.get('name') + '/' + c.get('name') for j in joints
            for c in j.findall('command_interface')} == {interface(n) for n in ALL}
    assert all({s.get('name') for s in j.findall('state_interface')} ==
               {'position', 'velocity', 'effort'} for j in joints)
    print('PASS gz_ros2_control expansion, 29 axes')


if __name__ == '__main__':
    backend = sys.argv[1]
    if backend == 'gz':
        gazebo(sys.argv[2])
    else:
        rclpy.init()
        robot = Robot(rclpy.create_node('verify_g1'))
        try:
            robot.ready(backend == 'mock')
            if backend == 'mock':
                robot.mock(Path(sys.argv[2]))
            else:
                robot.physical()
        finally:
            robot.node.destroy_node()
            rclpy.shutdown()
