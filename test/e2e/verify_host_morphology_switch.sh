#!/usr/bin/env bash
set -eu
source "$(dirname "$0")/lib/host_test_common.sh"
for backend in mock mujoco; do
  start_controller robot:=xarm7 backend:="$backend"
  /usr/bin/python3 "$lib_dir/host_closed_loop.py" single "$backend"
  stop_controller
  start_controller robot:=xarm7_dual backend:="$backend" mode:=split
  /usr/bin/python3 "$lib_dir/host_closed_loop.py" switch "$backend"
  stop_controller
done
