"""A synchronous client for UnifiedController. Only owned nodes spin in a thread."""
from dataclasses import dataclass
import math
import threading
import time
import uuid

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger
from unistackbot_interface.msg import Command, ControlState, InterfaceReference
from unistackbot_interface.srv import EmergencyStop, Recover, SubmitCommand


@dataclass(frozen=True)
class RobotState:
    positions: dict
    velocities: dict
    efforts: dict
    sensors: dict
    anchored: bool
    estopped: bool
    protection_latched: bool
    protection_reason: str
    stop_phase_state: int
    mode_epoch: int
    raw: ControlState

    @classmethod
    def decode(cls, msg, kinds, interfaces=()):
        # Resource names can repeat. Never guess a channel from the row order.
        positions, velocities, efforts, sensors = {}, {}, {}, {}
        channels = {'position': positions, 'velocity': velocities, 'effort': efforts}
        names = msg.observation_names
        if any(len(v) != len(names) for v in
               (kinds, msg.observation_values, msg.observation_valid)):
            raise ValueError('inconsistent observation layout')
        if interfaces and len(interfaces) != len(names):
            raise ValueError('inconsistent interface layout')
        for i, name in enumerate(names):
            value = msg.observation_values[i]
            if not msg.observation_valid[i] or not math.isfinite(value):
                continue
            interface = (interfaces and interfaces[i]) or kinds[i]
            if interface in channels:
                channels[interface][name] = value
            else:
                sensors[f'{name}/{interface}'] = value
        return cls(positions, velocities, efforts, sensors, msg.anchored,
                   msg.protection_reason.startswith('emergency_stop_'),
                   msg.protection_latched, msg.protection_reason, msg.stop_phase_state,
                   msg.mode_epoch, msg)


def _ttl(seconds):
    if not math.isfinite(seconds) or not 1 <= seconds * 1e9 < 2**64:
        raise ValueError('TTL must be positive and fit uint64 nanoseconds')
    return int(seconds * 1e9)


def _values(items):
    for name, value in items.items():
        if not isinstance(name, str) or not name.strip() or not math.isfinite(value):
            raise ValueError('expected nonempty resource and finite value')
        yield name, float(value)


class RobotClient:
    def __init__(self, controller, node=None, *, ttl_s=1.0):
        self.prefix = '/' + controller.strip('/')
        if self.prefix == '/':
            raise ValueError('controller name required')
        self._ttl_ns = _ttl(ttl_s)
        self._context = None
        self._closed = False
        self._lock = threading.Lock()
        self._layout = None
        self._pending = None
        self.state = None
        self.sequence = 0
        self.session = list(uuid.uuid4().bytes)
        if node is None:
            # An isolated context prevents closing one client from stopping another.
            self._context = Context()
            self._context.init(args=[])
            node = rclpy.create_node('robot_client_' + uuid.uuid4().hex[:10], context=self._context)
        self.node = node
        self.publisher = node.create_publisher(Command, self.prefix + '/command', 1)
        self.submitter = node.create_client(SubmitCommand, self.prefix + '/submit_command')
        self._emergency = node.create_client(EmergencyStop, self.prefix + '/emergency_stop')
        self.recovery = node.create_client(Recover, self.prefix + '/recover')
        self._dump = node.create_client(Trigger, self.prefix + '/dump_flight_recorder')
        self._params = node.create_client(GetParameters, self.prefix + '/get_parameters')
        self.subscription = node.create_subscription(ControlState, self.prefix + '/state', self._state, 1)
        if self._context:
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(node)
            self._thread = threading.Thread(target=self._executor.spin, daemon=True)
            self._thread.start()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self._closed:
            return
        self._closed = True
        if self._context:
            self._executor.shutdown()
            self._thread.join()
            self.node.destroy_node()
            self._context.shutdown()
        else:
            self.node.destroy_subscription(self.subscription)
            self.node.destroy_publisher(self.publisher)
            for srv in (self.submitter, self._emergency, self.recovery, self._dump, self._params):
                self.node.destroy_client(srv)

    def _state(self, msg):
        self.state = msg
        if self._closed or self._layout is not None:
            return
        if self._pending is None and self._params.service_is_ready():
            keys = ['observation_bindings.kind', 'observation_bindings.interface',
                    'command_resources', 'command_bindings.resource', 'command_bindings.channel']
            self._pending = self._params.call_async(GetParameters.Request(names=keys))
        if self._pending is not None and self._pending.done():
            result = self._pending.result()
            self._pending = None
            if result and len(result.values) == 5:
                kinds, interfaces, names, resources, channels = (
                    list(p.string_array_value) for p in result.values)
                if resources:
                    names = [n for n, c in zip(resources, channels) if c == 'position']
                if len(kinds) == len(msg.observation_names):
                    self._layout = kinds, interfaces, names

    def get_state(self):
        msg = self.state
        if msg is None or self._layout is None:
            return None
        return RobotState.decode(msg, *self._layout[:2])

    def _wait(self, predicate, seconds, label):
        deadline = time.monotonic() + seconds
        while not predicate():
            left = deadline - time.monotonic()
            if left <= 0 or self._closed:
                raise TimeoutError(label)
            # Humble retains node.executor after spin_once removes the node.
            executor = self.node.executor
            if self._context or (executor is not None and self.node in executor.get_nodes()):
                time.sleep(min(.005, left))
            else:
                rclpy.spin_once(self.node, timeout_sec=min(.05, left))

    def wait_ready(self, timeout_s=10.0):
        self._wait(lambda: self._layout and self.state and self.state.configured_ok
                   and self.state.anchored and self.publisher.get_subscription_count(),
                   timeout_s, self.prefix)
        return self.get_state()

    def message(self, kind, names=(), values=(), *, ttl_s=None, speed_rate=1.):
        command = Command()
        ident = command.identity
        ident.valid_for_ns = self._ttl_ns if ttl_s is None else _ttl(ttl_s)
        ident.session_id = self.session
        ident.request_id = list(uuid.uuid4().bytes)
        with self._lock:
            self.sequence += 1
            ident.source_sequence = self.sequence
        ident.generated_ns = time.monotonic_ns()
        command.cmd_type = kind
        command.joint_targets = list(names)
        command.values = list(values)
        command.speed_rate = float(speed_rate)
        return command

    def _positions(self, targets, speed_rate, ttl_s):
        if not targets or not math.isfinite(speed_rate) or speed_rate <= 0:
            raise ValueError('expected targets and positive finite speed_rate')
        values = dict(_values(targets))
        if self._layout:
            names = self._layout[2]
            if values.keys() - set(names):
                raise ValueError('unknown position resource')
            if len(values) != len(names):
                state = self.get_state()
                if not state or not state.anchored or state.protection_latched:
                    raise RuntimeError('cannot complete targets without anchored feedback')
                for name in names:
                    if name not in values:
                        if name not in state.positions:
                            raise ValueError(f'missing feedback for {name}')
                        values[name] = state.positions[name]
        return self.message(0, values, values.values(), ttl_s=ttl_s, speed_rate=speed_rate)

    def send_positions(self, targets, *, speed_rate=1., ttl_s=None):
        self.publisher.publish(self._positions(targets, speed_rate, ttl_s))

    def submit_positions(self, targets, *, speed_rate=1., ttl_s=None):
        cmd = self._positions(targets, speed_rate, ttl_s)
        return self.call(self.submitter, SubmitCommand.Request(command=cmd))

    def send_refs(self, *, pos=None, vel=None, eff=None, stiffness=None, damping=None,
                  feedforward=False, ttl_s=None):
        refs = [InterfaceReference(resource=n, channel=c, value=x, feedforward=feedforward)
                for c, group in ((0, pos), (1, vel), (2, eff), (4, stiffness), (5, damping)) for n, x in _values(group or {})]
        if not refs:
            raise ValueError('empty reference')
        self.direct(refs, ttl_s=ttl_s)

    def send_stiffness(self, values, **kwargs):
        self.send_refs(stiffness=values, **kwargs)

    def send_damping(self, values, **kwargs):
        self.send_refs(damping=values, **kwargs)

    def send_velocities(self, values, **kwargs):
        self.send_refs(vel=values, **kwargs)

    def send_efforts(self, values, **kwargs):
        self.send_refs(eff=values, **kwargs)

    def direct(self, refs, *, ttl_s=None):
        cmd = self.message(12, ttl_s=ttl_s)
        cmd.direct_refs = list(refs)
        for ref in cmd.direct_refs:
            if ref.channel in (4, 5) and (not math.isfinite(ref.value) or ref.value < 0):
                raise ValueError('stiffness and damping must be finite and nonnegative')
        self.publisher.publish(cmd)

    def stream(self, names, values):
        self.publisher.publish(self.message(0, names, values))

    def call(self, client, request):
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f'service unavailable: {client.srv_name}')
        future = client.call_async(request)
        try:
            self._wait(future.done, 7, client.srv_name)
        except TimeoutError:
            future.cancel()
            raise
        return future.result()

    def submit(self, kind, names=(), values=()):
        return self.call(self.submitter, SubmitCommand.Request(command=self.message(kind, names, values)))

    def stop(self):
        return self.submit(6)

    def estop(self, enable=True):
        return self.call(self._emergency, EmergencyStop.Request(enable=enable))

    def recover(self):
        req = Recover.Request(session_id=self.session, request_id=list(uuid.uuid4().bytes),
                              intent='recover_from_stop')
        return self.call(self.recovery, req)

    def dump_flight_recorder(self, reason='manual'):
        # The existing Trigger service has no request fields.
        if reason != 'manual':
            raise ValueError('the recorder only accepts manual triggers')
        return self.call(self._dump, Trigger.Request())
