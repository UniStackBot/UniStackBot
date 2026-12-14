#!/usr/bin/env python3
"""Close a position loop using one configured position observation."""
import argparse
import math
import time

import rclpy
from unistackbot_demo import RobotClient


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--controller', '--host', default='piper_external_controller')
    parser.add_argument('--resource', default='joint1')
    parser.add_argument('--target', type=float, default=0.15)
    args = parser.parse_args()
    if not math.isfinite(args.target):
        parser.error('target must be finite')
    rclpy.init()
    node = rclpy.create_node('external_position_loop')
    try:
        client = RobotClient(args.controller, node=node)
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            state = client.get_state()
            if not state or not state.anchored:
                continue
            if args.resource not in state.positions or state.protection_latched:
                raise RuntimeError('invalid position feedback')
            value = state.positions[args.resource]
            error = args.target - value
            if abs(error) < .002:
                print('PASS external feedback tracked', args.resource, value)
                return
            client.send_refs(pos={args.resource: value + .5 * error})
        raise TimeoutError('position target')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
