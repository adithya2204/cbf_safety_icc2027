#!/usr/bin/env bash
# Create a run folder with a run.yaml to fill in.
#   icc2027/scripts/new_run.sh e1 run01 [V35] [Cartographer]
set -euo pipefail
EXP=${1:?usage: new_run.sh EXPERIMENT RUN_ID [TRACER] [SLAM]}
ID=${2:?usage: new_run.sh EXPERIMENT RUN_ID [TRACER] [SLAM]}
TRACER=${3:-$([[ "$EXP" == e2 ]] && echo V58 || echo V35)}
SLAM=${4:-Cartographer}
HERE=$(cd "$(dirname "$0")/.." && pwd)
RUN="$HERE/results/$EXP/$ID"
if [[ -e "$RUN/run.yaml" ]]; then echo "$RUN/run.yaml exists"; exit 1; fi
mkdir -p "$RUN"
cat > "$RUN/run.yaml" <<YAML
id: ${EXP}_${ID}
experiment: ${EXP}
date: "$(date +%F)"
tracer: ${TRACER}
slam: ${SLAM}
tracer_ran_on: pi          # pi | laptop | sim_pc
room: test_room            # test_room | paper_room | tb3_world
start_pose: $([[ "$EXP" == e2 ]] && echo '[0.0, 0.0, 0.0]   # odometry origin in the world frame (TB3 Gazebo: world origin)' || echo 'null           # [x m, y m, heading deg] of the axle centre at start, in the room frame')
end_reason: null           # e.g. STABLE_COMPLETE, Ctrl+C after full coverage, stuck at ...
videos: []                 # phone and screen-recording file names
clocks_checked: false      # 'date' on Pi and laptop agree within ~0.1 s
notes: |
YAML
echo "$RUN"
