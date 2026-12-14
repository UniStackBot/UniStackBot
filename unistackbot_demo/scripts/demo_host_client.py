#!/usr/bin/env python3
"""UnifiedController streaming, admission, telemetry and recovery client."""
import argparse
import time
from unistackbot_demo import RobotClient

import rclpy
from unistackbot_interface.msg import InterfaceReference



class HostClient(RobotClient):
    """Compatibility adapter for existing acceptance clients."""
    def __init__(self, node, host):
        super().__init__(host, node=node)
        self.estop = self._emergency


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('controller', help='UnifiedController instance name')
    parser.add_argument('action', choices=['stream', 'submit', 'stop', 'recover', 'state', 'direct', 'estop'])
    parser.add_argument('targets', nargs='*', metavar='joint=value')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('demo_host_client')
    try:
        client = RobotClient(args.controller, node=node)
        pairs = [s.split('=', 1) for s in args.targets]
        names, values = [p[0] for p in pairs], [float(p[1]) for p in pairs]
        if args.action in ('stream', 'state', 'direct'):
            deadline = time.monotonic() + 8
            while client.state is None or not client.publisher.get_subscription_count():
                if time.monotonic() >= deadline:
                    raise TimeoutError(args.controller)
                rclpy.spin_once(node, timeout_sec=.1)
            if args.action == 'state':
                print(client.state)
            else:
                if args.action == 'direct':
                    client.direct([InterfaceReference(resource=n, channel=0, value=v)
                                   for n, v in zip(names, values)])
                else:
                    client.stream(names, values)
                client.publisher.wait_for_all_acked(rclpy.duration.Duration(seconds=1))
        elif args.action == 'estop':
            response = client.estop()
            print(response.message)
            return int(not response.success)
        elif args.action == 'recover':
            response = client.recover()
            print(response)
            return int(not response.accepted)
        else:
            response = client.submit(6 if args.action == 'stop' else 0, names, values)
            print(response)
            return int(response.admission != 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
