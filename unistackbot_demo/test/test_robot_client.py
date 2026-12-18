"""Offline ROS message tests. No graph, executor or DDS participant required."""
import math
from unittest import TestCase
from unittest.mock import Mock, patch
from unistackbot_interface.msg import ControlState
from unistackbot_demo import RobotClient, RobotState


class TestRobotClient(TestCase):
    def setUp(self):
        self.node = Mock()
        self.robot = RobotClient('/arm/', node=self.node)
        self.addCleanup(self.robot.close)

    def test_identity(self):
        first = self.robot.message(0)
        second = self.robot.message(0, ttl_s=.2)
        self.assertEqual(list(first.identity.session_id), list(second.identity.session_id))
        self.assertNotEqual(list(first.identity.request_id), list(second.identity.request_id))
        self.assertEqual(second.identity.source_sequence, 2)
        self.assertGreater(first.identity.generated_ns, 0)
        self.assertEqual(second.identity.valid_for_ns, 200000000)

    def test_invalid(self):
        for x in [0, -1, 1e-12, math.nan, math.inf, 2**64]:
            with self.assertRaises(ValueError):
                self.robot.send_positions({'a': 1}, ttl_s=x)
        for bad in [{}, {'': 1}, {'a': math.inf}]:
            with self.assertRaises(ValueError):
                self.robot.send_refs(vel=bad)
        self.robot.publisher.publish.assert_not_called()

    def test_multi_channel(self):
        self.robot.send_refs(pos={'a': 1}, vel={'b': 2}, eff={'a': 3}, feedforward=True)
        msg = self.robot.publisher.publish.call_args.args[0]
        self.assertEqual(msg.cmd_type, 12)
        self.assertEqual([(x.resource, x.channel, x.value, x.feedforward) for x in msg.direct_refs],
                         [('a', 0, 1., True), ('b', 1, 2., True), ('a', 2, 3., True)])
        self.robot.send_velocities({'a': .2})
        self.robot.send_efforts({'a': .1})
        self.assertEqual(self.robot.sequence, 3)

    def test_dynamic_gains(self):
        self.robot.send_refs(pos={'a': 1}, vel={'a': 2}, eff={'a': 3}, stiffness={'a': 4}, damping={'a': 5})
        def last():
            return [(x.channel, x.value) for x in self.robot.publisher.publish.call_args.args[0].direct_refs]
        self.assertEqual(last(), [(0, 1.), (1, 2.), (2, 3.), (4, 4.), (5, 5.)])
        for send, channel in [(self.robot.send_stiffness, 4), (self.robot.send_damping, 5)]:
            send({'a': 0})
            self.assertEqual(last(), [(channel, 0.)])
            for bad in (-1, float('nan'), float('inf')):
                with self.assertRaises(ValueError):
                    send({'a': bad})
        self.assertEqual(self.robot.publisher.publish.call_count, 3)

    def test_mapping(self):
        msg = ControlState(observation_names=['j', 'imu', 'j', 'j', 'j2'],
                           observation_values=[1., 2., 3., 4., 5.],
                           observation_valid=[True, True, True, True, False],
                           anchored=True, protection_latched=True,
                           protection_reason='emergency_stop_active', mode_epoch=8)
        kinds = ['velocity', 'raw', 'position', 'effort', 'position']
        state = RobotState.decode(msg, kinds, ['', 'yaw', '', '', ''])
        self.assertEqual(state.positions, {'j': 3})
        self.assertEqual(state.velocities, {'j': 1})
        self.assertEqual(state.efforts, {'j': 4})
        self.assertEqual(state.sensors, {'imu/yaw': 2})
        self.assertTrue(state.estopped and state.anchored and state.raw is msg)
        self.assertEqual(state.mode_epoch, 8)
        with self.assertRaises(ValueError):
            RobotState.decode(msg, [])

    def test_partial_positions(self):
        self.robot._layout = ['position', 'position'], [], ['j', 'grip']
        self.robot.state = ControlState(observation_names=['j', 'grip'],
                                        observation_values=[.1, .02],
                                        observation_valid=[True, True], anchored=True)
        self.robot.send_positions({'j': .25})
        msg = self.robot.publisher.publish.call_args.args[0]
        self.assertEqual(dict(zip(msg.joint_targets, msg.values)), {'j': .25, 'grip': .02})
        self.robot.state.observation_valid = [True, False]
        with self.assertRaises(ValueError):
            self.robot.send_positions({'j': .25})

    def test_services(self):
        self.robot.call = Mock()
        self.robot.stop()
        self.assertEqual(self.robot.call.call_args.args[1].command.cmd_type, 6)
        self.robot.estop(False)
        self.assertFalse(self.robot.call.call_args.args[1].enable)
        self.robot.recover()
        self.assertEqual(self.robot.call.call_args.args[1].intent, 'recover_from_stop')
        self.robot.dump_flight_recorder()
        self.assertEqual(self.robot.call.call_count, 4)

    def test_shared_close(self):
        self.robot.close()
        self.robot.close()
        self.node.destroy_node.assert_not_called()
        self.node.destroy_subscription.assert_called_once()

    @patch('unistackbot_demo.robot_client.rclpy.spin_once')
    def test_detached_executor(self, spin):
        self.node.executor.get_nodes.return_value = []
        self.robot._wait(lambda: spin.called, .5, 'detached')
        spin.assert_called_once()
