#!/usr/bin/env bash
# Run V35 or V58 with fixed answers to its start-up prompts, log its console, and send zero
# velocity when it exits (the TurtleBot3 base keeps executing the last /cmd_vel otherwise).
#
#   icc2027/scripts/run_tracer.sh ~/icc2027_nodes/v35_smart_tracer.py RUN_DIR
#   icc2027/scripts/run_tracer.sh ~/icc2027_nodes/v58_smart_tracer.py RUN_DIR --sim
# Options (paper values are the defaults; V58 also asks the orbit):
#   --safe 0.20 --gamma 1.0 --front 0.15 --standoff 0.20 --orbit 300 --frontier y
#   --sim        use_sim_time:=true (Gazebo)        --no-stop   skip the zero-velocity stop
#   --rdp 0.07   V59 only: outline RDP tolerance in m (default in the node: 0.10)
set -euo pipefail
FILE=${1:?usage: run_tracer.sh TRACER.py RUN_DIR [options]}
RUN=${2:?usage: run_tracer.sh TRACER.py RUN_DIR [options]}
shift 2
SAFE=0.20; GAMMA=1.0; FRONT=0.15; STANDOFF=0.20; ORBIT=300; FRONTIER=y; SIM=false; STOP=true; RDP=
while [[ $# -gt 0 ]]; do
  case "$1" in
    --safe) SAFE=$2; shift 2 ;;      --gamma) GAMMA=$2; shift 2 ;;
    --front) FRONT=$2; shift 2 ;;    --standoff) STANDOFF=$2; shift 2 ;;
    --orbit) ORBIT=$2; shift 2 ;;    --frontier) FRONTIER=$2; shift 2 ;;
    --sim) SIM=true; shift ;;        --no-stop) STOP=false; shift ;;
    --rdp) RDP=$2; shift 2 ;;
    *) echo "unknown option $1"; exit 1 ;;
  esac
done
mkdir -p "$RUN"
case "$(basename "$FILE")" in
  v35*) ANSWERS=("$SAFE" "$GAMMA" "$FRONT" "$STANDOFF" "$FRONTIER") ;;
  v58*|v59*) ANSWERS=("$SAFE" "$GAMMA" "$FRONT" "$STANDOFF" "$ORBIT" "$FRONTIER") ;;
  *) echo "file name must start with v35, v58 or v59 (use get_tracer.sh)"; exit 1 ;;
esac
{
  echo "tracer_file: $FILE"
  echo "tracer_sha256: $(sha256sum "$FILE" | cut -c1-16)"
  echo "answers: [$(IFS=,; echo "${ANSWERS[*]}")]"
  echo "use_sim_time: $SIM"
  echo "rdp_epsilon: ${RDP:-node default}"
  echo "started: $(date -Iseconds)"
  echo "host: $(hostname)"
} > "$RUN/tracer_answers.yaml"

stop_robot() {
  if [[ "$STOP" == true ]]; then
    echo "[run_tracer] sending zero velocity for 3 s"
    timeout 8 ros2 topic pub -r 10 -t 30 /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1 || true
  fi
}
trap stop_robot EXIT
printf '%s\n' "${ANSWERS[@]}" | \
  python3 -u "$FILE" --ros-args -p use_sim_time:="$SIM" ${RDP:+-p rdp_epsilon:=$RDP} 2>&1 | tee -i "$RUN/tracer_console.log"
