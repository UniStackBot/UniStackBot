#!/usr/bin/env bash
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
exec "${QUALIFY_ALGORITHM_PLUGIN:-$(ros2 pkg prefix unistackbot_controller)/lib/unistackbot_controller/qualify_algorithm_plugin}" \
  --plugin example/rate_limited_servo --host example_controller \
  --config "$here/controllers.yaml" --check-rt-safe
