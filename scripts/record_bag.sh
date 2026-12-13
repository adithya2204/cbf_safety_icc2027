#!/usr/bin/env bash
# Record what is needed to replay a run (e.g. SLAM on the Pi afterwards).
#   icc2027/scripts/record_bag.sh RUN_DIR [extra topics...]
# Bags are large: icc2027/results/.gitignore keeps them out of git.
set -euo pipefail
RUN=${1:?usage: record_bag.sh RUN_DIR [extra topics]}
shift
mkdir -p "$RUN"
exec ros2 bag record -o "$RUN/bag" /scan /odom /tf /tf_static /cmd_vel \
  /cbf_map_markers /cbf_contour_map "$@"
