# ICC 2027: experiments behind the talk

Paper: A. Pothula, K. Shenoy and A. D. Mahindrakar, "Storage-efficient safe exploration and
mapping using point cloud control barrier functions", Indian Control Conference (ICC-12),
IIT Kharagpur. Session TuSLB (Safe Learning, Barrier Functions & Stochastic Optimal Control),
paper TuSLB.5, Tuesday 12 January 2027, 12:10-12:30, Maitrayee Auditorium.

This folder re-runs the paper's experiments with better recording, and adds what the paper did
not measure: a SLAM node running on the same data, so storage, bandwidth and compute can be
compared on one run instead of against a computed grid. Nothing here changes the tracer code:
the exact versions used in the paper are taken from git history and run as they are.

## What each experiment supports

| Paper claim | Experiment | What is measured |
|---|---|---|
| Hardware map of raw boundary points, ~1160 points, ~20 KB; ~94 % below a 0.01 m grid (Sec. VIII-C) | **E1**, V35 on the TurtleBot3 | map size and point count K; the same against a real SLAM grid and SLAM's saved state |
| Simulation map of 9 primitives + 19-vertex outline, 8.3 KB; ~97 % below a 0.01 m grid (Sec. VIII-D) | **E2**, V58 in Gazebo (TurtleBot3 world) | the same, plus pillar positions against the world file |
| Map can be shared over a limited link (Sec. I, VII-D) | E1, E2 | bytes on the map topics during the run; SLAM re-sends its whole grid every period |
| No SLAM back end, runs on a Raspberry Pi 4 (Sec. VIII) | E1 (+ Pi replay) | CPU and memory of the tracer and of SLAM, both on the Pi |
| h stays non-negative (Figs. 1 and 4) | E1, E2 (E0 for Fig. 1) | barrier recomputed from /scan; intervention rates in teleop runs |

The paper's numbers depend on the room. The test room (ground truth in cbf_explorer
`docs/test_room.md`) is smaller than the room of Fig. 3, so K and kB will differ from the
paper even if nothing else does. Report the re-run next to the paper's figure; do not tune
anything to reach the paper's figure. If you want numbers comparable to Fig. 3, add one or
two runs in that room (no ground truth there).

## Which code

`config/versions.yaml`, extracted by `scripts/get_tracer.sh`:

* **V35** (`archive/early-cbf-nodes`, commit 460edee, 13 Apr 2026): the reactive-tracing node
  of the hardware result. It draws each trace as a green LINE_STRIP in `odom` (Fig. 3a), joins a
  boundary's first and last points with a straight segment (the closure limitation in Sec.
  VIII-C) and corrects odometry by translation only. **It saves no map file**: its map exists
  only as `/cbf_map_markers`, re-sent whole each time a trace closes. The analysis rebuilds the
  map from the last marker message and encodes points as the V57/V58 JSON does (4 decimals,
  `[x,y]`, about 17 bytes per point; 1160 points x 17 B is about 20 KB, which matches the paper).
* **V58** (`main`, commit f348592): the primitive-fitting node (V57 of the paper + hardware
  fixes). Saves `~/cbf_map_FINAL_<time>.json` when it reaches STABLE_COMPLETE and publishes it
  once on `/cbf_contour_map`.

* **V59** (`main` after Dec 2026): V58 plus two outline fixes, each behind a switch
  (`FIX_GAP_WRAP`, `FIX_SMOOTH_ZEROS`; both False = V58). Found in E2 runs 1-2: V58's outline
  had an inward notch about 1 m deep at 0 deg from the sweep centre in every run. A gap in the
  radial sweep that crossed 0 deg was split in two and never filled, and the smoothing counted
  empty bins as radius 0. V59 also lowers the outline RDP tolerance from 0.15 m to 0.10 m (ROS
  parameter `rdp_epsilon`; `run_tracer.sh ... --rdp 0.07` to try another value). At 0.15 m the
  outline kept only 13-14 vertices and wall points lay up to 15-20 cm off it; at 0.10 m it keeps
  18-19 (worst about 10-11 cm). V56 had raised it from 0.11 m against hardware scan noise, so the
  paper's Fig. 5 (19 vertices) most likely predates V56 (hypothesis; the old files were not found).
  A third switch, `FIX_FRAME_LOCKED`, is display only. The tracer's markers are in `odom`; with
  Fixed Frame `map`, RViz places each marker with Cartographer's `map->odom` at arrival and keeps
  it there. That transform jumps by several degrees for a fraction of a second during fast turns
  (up to 17 deg in v59_run01), and the final outline, sent once at MISSION COMPLETE, froze
  3.7 deg / 5 cm off the grid. With the switch, at MISSION COMPLETE all markers are sent once more
  frame_locked, so they settle on the grid about 0.5 s later. During the run they stay unlocked:
  locked for the whole run (first version of the switch, v59_run02) they shook with every jump.
  The saved map is not affected either way.
  V59 is presented as "after the paper", next to V58, never in its place.

Both read their settings from start-up prompts; `scripts/run_tracer.sh` answers them with the
paper's values (safe distance 0.20 m, gamma 1.0, front look-ahead 0.15 m, standoff 0.20 m,
V58 orbit 300 deg, frontier exploration on) and records the answers in the run folder.
Both treat the scan origin as the robot centre (the LiDAR is really 4.5 cm behind the axle).

## SLAM used for the comparison

Default: **Cartographer** through TurtleBot3's own launch file (`turtlebot3_cartographer`,
LDS configuration, 0.05 m grid). This is the method of the paper's reference [2], already
configured for this robot by its maintainers, so the comparison involves no tuning by us.
`slam:=slam_toolbox` (package defaults, `config/slam_toolbox_params.yaml`) is the alternative.
Neither V35 nor V58 publishes `map -> odom`, so SLAM can use the frame name `map`.

## Folder layout

```
config/    versions.yaml; monitor configs (e1_pi, e1_laptop, e1_pi_slam_replay, e2_gazebo);
           analysis configs (analysis_e1, analysis_e2); ground truth; slam_toolbox params
launch/    slam_compare.launch.py   SLAM + RViz view of both maps
rviz/      icc2027_compare.rviz     /map, /scan, /cbf_map_markers in frame map
scripts/   get_tracer.sh, run_tracer.sh, record_bag.sh, save_slam_state.sh, new_run.sh
tools/     bench_monitor.py (ROS 2), analyze_run.py, summarize_runs.py, gazebo_truth.py,
           monitor_core.py, test_icc_tools.py
results/   e0/, e1/, e2/ run folders (bags and videos are git-ignored)
```

`python3 icc2027/tools/test_icc_tools.py` checks the analysis on a synthetic run (no ROS).
`bench_monitor.py` needs ROS 2 and `python3-psutil` (`sudo apt install python3-psutil`).

## One-time setup

1. On the laptop **and** the Pi: `cd ~/turtlebot3_ws/src/cbf_safety && git pull`, then
   `icc2027/scripts/get_tracer.sh V35` and `icc2027/scripts/get_tracer.sh V58`
   (writes `~/icc2027_nodes/v35_smart_tracer.py`, `v58_smart_tracer.py`).
2. Laptop: `sudo apt install ros-humble-turtlebot3-cartographer ros-humble-slam-toolbox
   python3-psutil`. Pi: `ros-humble-cartographer-ros` (for the replay) and `python3-psutil`.
3. In `config/e1_laptop.yaml`, set `net_interfaces` to your Wi-Fi interface (`ip link`).
4. Ground truth: re-measure box 1 and box 2 if they were moved (`config/truth_test_room.yaml`).
   E2: `config/truth_tb3_world.yaml` was checked against the TurtleBot3 world on 14 Dec 2026.
   **start_pose means the pose of the odometry origin in the truth frame** (the frame the
   tracer writes its map in). On the robot that is where it started. In TurtleBot3's Gazebo
   setup `/odom` is reported in world coordinates, so for E2 it is `[0, 0, 0]`, not the spawn
   pose (found in E2 run 1: pillar centroids at world coordinates, first map -> odom
   transform = the spawn point).
5. Do **E2 first**: it tests every tool without risking the robot.

## E2: Gazebo, V58 (one PC)

All commands run from the top of your cbf_safety clone.

```bash
RUN=$(icc2027/scripts/new_run.sh e2 run01)              # .../icc2027/results/e2/run01
# T1  ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# T2  ros2 launch icc2027/launch/slam_compare.launch.py use_sim_time:=true   [resolution:=0.01]
# T3  python3 icc2027/tools/bench_monitor.py --config icc2027/config/e2_gazebo.yaml --out $RUN \
#         --ros-args -p use_sim_time:=true
# T4  icc2027/scripts/run_tracer.sh ~/icc2027_nodes/v58_smart_tracer.py $RUN --sim
# ... wait for "MISSION COMPLETE" and "Final map -> ..." ...
# T0  icc2027/scripts/save_slam_state.sh $RUN cartographer      (before stopping anything)
# then Ctrl+C in T3 (monitor), T4, T2, T1; copy the newest ~/cbf_map_FINAL_*.json into $RUN
python3 icc2027/tools/analyze_run.py $RUN --config icc2027/config/analysis_e2.yaml
```

CPU numbers from E2 include Gazebo on the same machine: use E1 for compute claims.
Every T terminal needs `RUN` set (`RUN=.../icc2027/results/e2/runNN`). If a monitor was
started and stopped by mistake, move its `monitor_*.jsonl.gz` into `$RUN/aborted/`: the
analysis merges every monitor log in the run folder.

**Grid resolution.** The paper compares with a 0.01 m grid; TurtleBot3's Cartographer
publishes 0.05 m. `resolution:=0.01` makes Cartographer publish /map at 0.01 m, so the 0.01 m
size and traffic are measured instead of computed. Its submaps are still built at 0.05 m:
the 0.01 m grid is the same map on a finer grid, larger but not more detailed. Report it as
"Cartographer's map published at 0.01 m", next to the 0.05 m runs.

**What E2 run 1 showed (14 Dec 2026, one run).** V58 map 5.8 kB (9 pillars, 15-vertex
outline), 2.3 kB gzip; primitives + outline alone 0.9 kB, 0.4 kB gzip. Cartographer's 0.05 m
grid 14.4 kB raw but 0.6 kB gzip: compressed, a real 0.05 m SLAM grid of this world is
smaller than the full tracer file. `/map` traffic 5.2 MB over the run (1 Hz, whole grid each
time) against one 5.8 kB tracer message. Pillar centres: V58 0.2-7.9 cm, the SLAM grid
1.3-4.0 cm from the world file. The outline had a notch into one pillar (radial sweep hit the
pillar before the wall). The paper's Fig. 5 run (19 vertices, 8.3 KB) came from the same code
(V57 and V58 differ only in the file's description).

## E1: hardware, V35 (Pi + laptop)

Before the first E1 run, a **compute check on the Pi** with the wheels off the floor:
`run_tracer.sh ... --frontier n` (V35 then only filters `/cmd_vel_raw`, which nobody sends)
with the Pi monitor running for 60 s. In `summary_pi.json`, `/cmd_vel` should be close to
20 Hz. If it is much lower, the Pi cannot run V35 at the paper's rate: run V35 on the laptop
(as the node ran during development) and say so in `run.yaml` and in the talk.

Every run: check `date` on both machines (the Pi has no real-time clock), mark the start pose
on the floor, measure it in the room frame, start the recordings, then:

```bash
RUN=$(icc2027/scripts/new_run.sh e1 run01)   # on the laptop; fill start_pose in run.yaml
# Pi T1  ros2 launch turtlebot3_bringup robot.launch.py
# Pi T2  python3 icc2027/tools/bench_monitor.py --config icc2027/config/e1_pi.yaml --out ~/icc_runs/run01
# Pi T3  icc2027/scripts/record_bag.sh ~/icc_runs/run01
# Lap T1 ros2 launch icc2027/launch/slam_compare.launch.py
# Lap T2 python3 icc2027/tools/bench_monitor.py --config icc2027/config/e1_laptop.yaml --out $RUN
# (screen recorder on; phone recording; show the phone the laptop screen once, for sync)
# Pi T4  icc2027/scripts/run_tracer.sh ~/icc2027_nodes/v35_smart_tracer.py ~/icc_runs/run01
# ... when exploration has ended (or after full coverage), Ctrl+C in Pi T4 (sends zero velocity)
# Lap    icc2027/scripts/save_slam_state.sh $RUN cartographer
# Ctrl+C: Lap T2, Pi T2, Pi T3, Lap T1, Pi T1
scp -r PI:~/icc_runs/run01/{monitor_*,summary_*,last_*,tracer_*} $RUN/   # PI = your Pi's ssh host
python3 icc2027/tools/analyze_run.py $RUN --config icc2027/config/analysis_e1.yaml
```

**SLAM compute on the Pi (after the run, robot not needed):**

```bash
# Pi T1  ros2 launch icc2027/launch/slam_compare.launch.py use_sim_time:=true rviz:=false
# Pi T2  python3 icc2027/tools/bench_monitor.py --config icc2027/config/e1_pi_slam_replay.yaml \
#            --out ~/icc_runs/run01_replay --ros-args -p use_sim_time:=true
# Pi T3  ros2 bag play ~/icc_runs/run01/bag --clock
```

Copy `summary_pi_slam_replay.json` and the monitor log into `$RUN` as well. The tracer's CPU
(live) and SLAM's CPU (replayed, same scans) are then both from the Pi 4.

**E0 (optional, Fig. 1): teleop through clutter.** Same as E1 with `--frontier n` and
`ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=cmd_vel_raw`; the laptop
monitor logs both commands and the analysis reports how often the filter changed speed and turn.

How many runs: at least three per experiment, all reported (`summarize_runs.py` gives
median and range); a run that fails is reported as a failure with its reason, not removed.

## After each run

The run folder should hold: `run.yaml` (filled in), `tracer_answers.yaml`,
`tracer_console.log`, `monitor_*.jsonl.gz`, `summary_*.json`, `last_map.pgm/.yaml`,
`last_cbf_map_markers.json` (and for V58 `cbf_map_FINAL_*.json`), `cartographer.pbstream`.
`analyze_run.py` writes `analysis/summary.md`, `results.json` and `figures/` (storage, map
bytes over time, CPU over time, barrier, overlay of the tracer map on the SLAM grid with the
ground truth). Then:

```bash
python3 icc2027/tools/summarize_runs.py icc2027/results/e1/run* -o icc2027/results/e1
```

writes `summary_table.md/.csv/.tex` (the `.tex` goes into the slides).

## Filming

* Phone on a tripod, as high and as close to straight down as you can; 1080p, 30 fps; lock
  focus and exposure; room lights on; nothing moving in the frame except the robot.
* Laptop screen: SimpleScreenRecorder or OBS (GNOME's built-in recorder stops after 30 s).
  Layout: RViz (`icc2027_compare.rviz`: SLAM grid, scan, tracer map) large, with the tracer
  console and the monitor small beside it.
* Sync: at the start, film the laptop screen with the phone for two seconds.
* Keep the raw files; the side-by-side and speed-up are done afterwards. Note file names in
  `run.yaml`.

## Caveats to keep in the talk

* Bytes are serialized message sizes (what DDS carries, without packet headers). Wi-Fi
  interface totals are also logged but include everything (RViz, scans, odometry).
* The "grid over the same box" is the paper's method (bounding box / resolution^2, 1 byte per
  cell). A real SLAM grid also covers unknown space around the room, so it is usually larger;
  both are reported.
* The swarm table is arithmetic from one measured robot, not a multi-robot experiment.
* The barrier is recomputed from `/scan` with a fixed d_safe; the node changes its margin by
  state, so this is a check of clearance, not the node's internal value.
* V35's map size is that of its marker contents encoded like the V57/V58 file; V35 itself
  writes no file.
* Map accuracy: ruler ground truth (box sizes about +-0.3 cm, positions 1-2 cm); the start pose
  is measured by hand for each run.
