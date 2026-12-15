#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/lib/host_test_common.sh"
work=$(mktemp -d /tmp/r1-pro-XXXXXX)
echo "Flight directory $work"
cat >"$work/overlay.yaml" <<EOF
runtime:
  flight_recorder:
    enabled: true
    capacity: 2048
    post_trigger_frames: 100
    output_dir: "$work"
EOF
start_controller robot:=r1_pro overlay:="$work/overlay.yaml" backend:=mock mode:=split
/usr/bin/python3 "$lib_dir/r1_pro_multimorphology.py" mock "$work"
stop_controller
start_controller robot:=r1_pro backend:=mujoco mode:=single
/usr/bin/python3 "$lib_dir/r1_pro_multimorphology.py" mujoco
stop_controller
ros2 run unistackbot_bringup dump_robot_config.py --robot r1_pro --backend gz --output-dir "$work/generated" > "$work/audit.yaml"
xacro "$(ros2 pkg prefix --share unistackbot_description)/mobile_manipulators/r1_pro/urdf/r1_pro.urdf.xacro" \
  use_ros2_control:=true use_gazebo:=ign headless:=true controllers_file:="$work/generated/controllers.yaml" > "$work/gz.urdf"
/usr/bin/python3 "$lib_dir/r1_pro_multimorphology.py" gz "$work/gz.urdf"
