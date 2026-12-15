#!/usr/bin/env python3
"""Audit the same configuration used by robot.launch.py without creating nodes."""
import argparse
import json
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from unistackbot_bringup.robot_config import load_robot


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('robot', 'config', 'backend', 'mode', 'runtime-profile', 'algorithm-profile',
                'hardware-profile', 'overlay', 'real-description', 'execution-mode', 'algorithm',
                'state-publish-rate-hz', 'use-supervisor'):
        parser.add_argument('--' + key, default='')
    parser.add_argument('--algorithm-mode', default='internal')
    parser.add_argument('--output-dir', help='write launch parameters in a new directory')
    parser.add_argument('--format', choices=['yaml', 'json'], default='yaml')
    args = vars(parser.parse_args())
    fmt = args.pop('format')
    config = load_robot(get_package_share_directory, **args)
    if args['output_dir']:
        Path(args['output_dir']).mkdir(parents=True, exist_ok=False)
        config.write_parameters(args['output_dir'])
    report = dict(robot=config.robot, backend=config.backend, loaded_files=config.loaded_files,
                  active=config.active, inactive=config.inactive, controllers=config.controllers,
                  private_configs=config.private_configs, supervisor=config.supervisor_params,
                  use_supervisor=config.use_supervisor, limits=config.limits,
                  validation=dict(limits='passed' if config.private_configs else 'legacy',
                                  inline_budget='passed'))
    print(json.dumps(report, indent=2, allow_nan=False) if fmt == 'json'
          else yaml.safe_dump(report, sort_keys=False))


if __name__ == '__main__':
    main()
