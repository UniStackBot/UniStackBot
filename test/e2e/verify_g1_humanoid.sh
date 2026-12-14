#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
work=$(mktemp -d /tmp/g1-XXXXXX)
echo "Flight directory $work"
cp "$(ros2 pkg prefix --share unistackbot_bringup)"/config/robots/g1/*.yaml "$work/"
/usr/bin/python3 - "$work/robot.yaml" <<'PY'
from pathlib import Path
import sys
import yaml

path = Path(sys.argv[1])
cfg = yaml.safe_load(path.read_text())
cfg['runtime']['flight_recorder'] = dict(enabled=True, capacity=2048, post_trigger_frames=100,
                                         output_dir=str(path.parent))
path.write_text(yaml.safe_dump(cfg))
PY

start_controller config:="$work/robot.yaml" backend:=mock mode:=split use_supervisor:=true
/usr/bin/python3 "$lib_dir/g1_humanoid_check.py" mock "$work"
stop_controller
start_controller robot:=g1 backend:=mujoco mode:=single
/usr/bin/python3 "$lib_dir/g1_humanoid_check.py" mujoco
stop_controller
xacro "$(ros2 pkg prefix --share unistackbot_description)/humanoids/g1/urdf/g1.urdf.xacro" \
  use_ros2_control:=true use_gazebo:=ign headless:=true > "$work/gz.urdf"
/usr/bin/python3 "$lib_dir/g1_humanoid_check.py" gz "$work/gz.urdf"
