#!/usr/bin/env bash
# Save SLAM's full internal state at the end of a run (what SLAM would have to keep or share
# beyond the grid image). Run BEFORE stopping bench_monitor: finishing the trajectory makes
# Cartographer publish its final optimised /map, which the monitor keeps.
#   icc2027/scripts/save_slam_state.sh RUN_DIR [cartographer|slam_toolbox]
set -euo pipefail
RUN=$(realpath "${1:?usage: save_slam_state.sh RUN_DIR [cartographer|slam_toolbox]}")
SLAM=${2:-cartographer}
case "$SLAM" in
  cartographer)
    ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory \
      "{trajectory_id: 0}"
    ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
      "{filename: '$RUN/cartographer.pbstream', include_unfinished_submaps: true}"
    ;;
  slam_toolbox)
    ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
      "{filename: '$RUN/slam_toolbox'}"
    ;;
  *) echo "unknown SLAM $SLAM"; exit 1 ;;
esac
sleep 2
ls -l "$RUN" | grep -E 'pbstream|posegraph|\.data' || echo "no state file found in $RUN"
