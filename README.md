# cbf_safety_icc2027

**Experiments, data and analysis for the ICC 2027 paper on point-cloud control barrier functions.**

Paper: A. Pothula, K. Shenoy and A. D. Mahindrakar, "Storage-efficient safe exploration and
mapping using point cloud control barrier functions", 12th Indian Control Conference (ICC-12),
IIT Kharagpur, January 2027. Paper ID 189; session TuSLB, paper TuSLB.5.

This repository re-runs the paper's experiments with better recording, and adds what the paper
did not measure: a SLAM node (Cartographer) running on the same data, so that storage,
bandwidth and compute are compared on one run instead of against a computed grid.

## How this repository relates to `cbf_safety`

| Repository | What it holds | Where it goes |
|---|---|---|
| `cbf_safety` (private, see below) | The ROS 2 package: CBF-QP safety filter, smart tracer, launch files | The robot (Raspberry Pi) and the PC, inside the colcon workspace |
| `cbf_safety_icc2027` (this one) | Experiment scripts, monitor and analysis tools, configs, ground truth, results | The PC (and the Pi only when running E1), **outside** the colcon workspace |
| Google Drive folder `ICC2027_Paper189` | Run videos (phone and screen recordings) and the talk | Drive only ([link](https://drive.google.com/drive/folders/1CF6gflfrHqmOf2QB-BIiIC5OzQ7g24sg); private, ask the owner for access) |

No robot code lives here. The exact tracer versions used for each result are extracted from
the git history of `cbf_safety` by `scripts/get_tracer.sh` and run unchanged
(`config/versions.yaml` lists the commits). Videos are not in git (GitHub refuses files over
100 MB); the Drive folder mirrors `results/` (`results/<experiment>/<run>/`).

### Code and data availability

The results, logs, maps and analysis tools in this repository are public. The ROS 2 package
`cbf_safety` that produced them is kept in a private repository, and the run videos are in a
private Drive folder. To use or review the code, or to see the videos, contact
Adithya Pothula (adithyapothula123@gmail.com). `config/versions.yaml` names the exact commit
behind each result, so the code you receive can be matched to the results here.

---

## Results at a glance

**E2, simulation** (Gazebo TurtleBot3 world, V59 with outline RDP tolerance 0.07 m, Cartographer
publishing a 0.01 m grid; three runs; median [min-max]). Full table:
[`results/e2/summary_table.md`](results/e2/summary_table.md).

| Measure | Tracer map | Cartographer |
|---|---|---|
| Stored map | 6.2 kB [5.9-6.3] JSON (primitives + outline alone 1.0 kB) | 304.7 kB grid; saved state 3.8 MB [3.2-4.9] |
| Against a 0.01 m grid of the same box (276.6 kB) | 97.8 % smaller [97.7-97.9] | - |
| Map traffic per run | 6.2 kB, sent once | 114 MB [104-144] (whole grid at about 1 Hz) |
| CPU (one core = 100 %) | 11 % [11-12] | 18 % [16-22] |
| Pillar-centre error (9 pillars, per-pillar medians) | 0.3-6.2 cm | 1.1-4.1 cm |

**E1, hardware** (V35 on the Pi 4, 2.79 x 1.73 m test room, one box; one run). Full summary:
[`results/e1/run01/analysis/summary.md`](results/e1/run01/analysis/summary.md).
Tracer map 10.8 kB (666 points) against 52.8 kB for a 0.01 m grid of the same box (80 %
smaller); box centre within 0.6 cm of the tape measurement; tracer CPU on the Pi 39 % of one
core (mean), control rate about 19 Hz.

Caveats: E2 uses the current tracer (V59), not the paper's V58; the paper reported about 97 %.
Gzip shrinks a grid a lot (Cartographer's 0.01 m grid: 3.5 kB; tracer file: 2.4 kB), so the
gain is mainly in raw size and in structure. E1 is one run in a room six times smaller than the
paper's (paper: about 94 %); the box size is overestimated by about 14 cm. Cartographer locates
the pillars better because it scan-matches every scan; the tracer corrects odometry only by
translation snaps of about 3 cm. Two more E1 runs are kept as documented failures:
`results/e1/failed_run01_wifi/` and `results/e1/limitation_two_boxes/` (each has a `NOTE.md`).

---

## Repository layout

```
config/    versions.yaml (which commit produced which result); monitor configs (e1_pi,
           e1_laptop, e1_pi_slam_replay, e2_gazebo); analysis configs (analysis_e1,
           analysis_e2); ground truth (truth_test_room, truth_tb3_world); slam_toolbox params
launch/    slam_compare.launch.py    SLAM + RViz view of both maps
rviz/      icc2027_compare.rviz      /map, /scan and /cbf_map_markers in frame map
scripts/   get_tracer.sh, run_tracer.sh, record_bag.sh, save_slam_state.sh, new_run.sh
tools/     bench_monitor.py (ROS 2), analyze_run.py, summarize_runs.py, gazebo_truth.py,
           monitor_core.py, test_icc_tools.py
results/   e1/ (hardware) and e2/ (simulation) run folders; e2/archive_2026-12-15/ holds the
           earlier E2 runs (V58 and V59 trials) that led to the final settings
```

`python3 tools/test_icc_tools.py` checks the analysis on a synthetic run (no ROS needed).
`bench_monitor.py` needs ROS 2 and `python3-psutil`.

---

## Which code

`config/versions.yaml`, extracted by `scripts/get_tracer.sh` from `cbf_safety`:

* **V35** (`archive/early-cbf-nodes`, commit 460edee, 13 Apr 2026): the reactive-tracing node
  of the hardware result. It draws each trace as a green LINE_STRIP in `odom` (Fig. 3a), joins a
  boundary's first and last points with a straight segment (the closure limitation in Sec.
  VIII-C) and corrects odometry by translation only. **It saves no map file**: its map exists
  only as `/cbf_map_markers`, re-sent whole each time a trace closes. The analysis rebuilds the
  map from the last marker message and encodes points as the V57/V58 JSON does (4 decimals,
  `[x,y]`, about 17 bytes per point; 1160 points x 17 B is about 20 KB, which matches the paper).
* **V58** (`main`, commit f348592, 28 Nov 2026): the primitive-fitting node (V57 of the paper +
  hardware fixes). Saves `~/cbf_map_FINAL_<time>.json` when it reaches STABLE_COMPLETE and
  publishes it once on `/cbf_contour_map`.
* **V59** (`main`, commit 140ec06, 15 Dec 2026): V58 plus two outline fixes, each behind a switch
  (`FIX_GAP_WRAP`, `FIX_SMOOTH_ZEROS`; both False = V58). Found in E2 runs 1-2: V58's outline
  had an inward notch about 1 m deep at 0 deg from the sweep centre in every run. A gap in the
  radial sweep that crossed 0 deg was split in two and never filled, and the smoothing counted
  empty bins as radius 0. V59 also makes the outline RDP tolerance a ROS parameter
  (`rdp_epsilon`, default 0.10 m; V58 used 0.15 m; `run_tracer.sh ... --rdp 0.07` sets it). At
  0.15 m the outline kept only 13-14 vertices and wall points lay up to 15-20 cm off it. V56 had
  raised it from 0.11 m against hardware scan noise, so the paper's Fig. 5 (19 vertices) most
  likely predates V56 (hypothesis; the old files were not found).
  A third switch, `FIX_FRAME_LOCKED`, is display only. The tracer's markers are in `odom`; with
  Fixed Frame `map`, RViz places each marker with Cartographer's `map->odom` at arrival and keeps
  it there. That transform jumps by several degrees for a fraction of a second during fast turns
  (up to 17 deg in one run), and the final outline, sent once at MISSION COMPLETE, froze
  3.7 deg / 5 cm off the grid. With the switch, at MISSION COMPLETE all markers are sent once more
  frame_locked, so they settle on the grid about 0.5 s later. During the run they stay unlocked:
  locked for the whole run they shook with every jump. The saved map is not affected either way.
  V59 is presented as "after the paper", next to V58, never in its place.

All three read their settings from start-up prompts; `scripts/run_tracer.sh` answers them with
the paper's values (safe distance 0.20 m, gamma 1.0, front look-ahead 0.15 m, standoff 0.20 m,
V58/V59 orbit 300 deg, frontier exploration on) and records the answers and the file's sha256
in the run folder. All treat the scan origin as the robot centre (the LiDAR is really 4.5 cm
behind the axle).

## SLAM used for the comparison

Default: **Cartographer** through TurtleBot3's own launch file (`turtlebot3_cartographer`,
LDS configuration, 0.05 m grid). This is the method of the paper's reference [2], already
configured for this robot by its maintainers, so the comparison involves no tuning by us.
`slam:=slam_toolbox` (package defaults, `config/slam_toolbox_params.yaml`) is the alternative.
None of the tracers publishes `map -> odom`, so SLAM can use the frame name `map`.

**Grid resolution.** The paper compares with a 0.01 m grid; TurtleBot3's Cartographer
publishes 0.05 m. `resolution:=0.01` makes Cartographer publish /map at 0.01 m, so the 0.01 m
size and traffic are measured instead of computed. Its submaps are still built at 0.05 m:
the 0.01 m grid is the same map on a finer grid, larger but not more detailed. Report it as
"Cartographer's map published at 0.01 m".

---

## Setup

Re-running the experiments needs access to the private `cbf_safety` repository (see
[Code and data availability](#code-and-data-availability)).

**PC (laptop):**

```bash
# the ROS 2 package, inside the workspace
cd ~/turtlebot3_ws/src
git clone git@github.com:adithya2204/cbf_safety.git
cd ~/turtlebot3_ws && colcon build --packages-select cbf_safety && source install/setup.bash

# this repository, outside the workspace
cd ~
git clone git@github.com:adithya2204/cbf_safety_icc2027.git
cd ~/cbf_safety_icc2027
scripts/get_tracer.sh V35 && scripts/get_tracer.sh V58 && scripts/get_tracer.sh V59
#   -> ~/icc2027_nodes/v35_smart_tracer.py, v58_..., v59_...
sudo apt install ros-humble-turtlebot3-cartographer ros-humble-slam-toolbox python3-psutil
```

If `cbf_safety` is not at `~/turtlebot3_ws/src/cbf_safety`, set `CBF_SAFETY_DIR` before
running `get_tracer.sh`.

**Pi (only for E1):** the Pi needs `cbf_safety` (for `get_tracer.sh`) and this repository's
tools and scripts, not the results:

```bash
cd ~
git clone --filter=blob:none --sparse git@github.com:adithya2204/cbf_safety_icc2027.git
cd cbf_safety_icc2027 && git sparse-checkout set config scripts tools launch
scripts/get_tracer.sh V35
sudo apt install ros-humble-cartographer-ros python3-psutil   # cartographer only for the replay
```

**Before the runs:**

1. In `config/e1_laptop.yaml`, set `net_interfaces` to your Wi-Fi interface (`ip link`).
2. Ground truth: re-measure the boxes if they were moved (`config/truth_test_room.yaml`).
   E2: `config/truth_tb3_world.yaml` was checked against the TurtleBot3 world on 14 Dec 2026.
   **start_pose is the pose of the odometry origin in the truth frame** (the frame the tracer
   writes its map in). On the robot that is where it started. In TurtleBot3's Gazebo setup
   `/odom` is reported in world coordinates, so for E2 it is `[0, 0, 0]`, not the spawn pose.
3. Do **E2 first**: it tests every tool without risking the robot.

---

## E2: Gazebo (one PC)

All commands run from the top of this repository (`cd ~/cbf_safety_icc2027`).

```bash
RUN=$(scripts/new_run.sh e2 run01)                     # .../results/e2/run01
# T1  ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# T2  ros2 launch launch/slam_compare.launch.py use_sim_time:=true   [resolution:=0.01]
# T3  python3 tools/bench_monitor.py --config config/e2_gazebo.yaml --out $RUN \
#         --ros-args -p use_sim_time:=true
# T4  scripts/run_tracer.sh ~/icc2027_nodes/v59_smart_tracer.py $RUN --sim --rdp 0.07
# ... wait for "MISSION COMPLETE" and "Final map -> ..." ...
# T0  scripts/save_slam_state.sh $RUN cartographer      (before stopping anything)
# then Ctrl+C in T3 (monitor), T4, T2, T1; copy the newest ~/cbf_map_FINAL_*.json into $RUN
python3 tools/analyze_run.py $RUN --config config/analysis_e2.yaml
```

CPU numbers from E2 include Gazebo on the same machine: use E1 for compute claims.
Every terminal needs `RUN` set (`RUN=~/cbf_safety_icc2027/results/e2/runNN`). If a monitor
was started and stopped by mistake, move its `monitor_*.jsonl.gz` into `$RUN/aborted/`: the
analysis merges every monitor log in the run folder.

## E1: hardware (Pi + laptop)

Before the first E1 run, a **compute check on the Pi** with the wheels off the floor:
`run_tracer.sh ... --frontier n` (V35 then only filters `/cmd_vel_raw`, which nobody sends)
with the Pi monitor running for 60 s. In `summary_pi.json`, `/cmd_vel` should be close to
20 Hz. If it is much lower, run V35 on the laptop and say so in `run.yaml`.

Every run: check `date` on both machines (the Pi has no real-time clock), mark the start pose
on the floor, measure it in the room frame, start the recordings, then:

```bash
RUN=$(scripts/new_run.sh e1 run01)   # on the laptop; fill start_pose in run.yaml
# Pi T1  ros2 launch turtlebot3_bringup robot.launch.py
# Pi T2  python3 tools/bench_monitor.py --config config/e1_pi.yaml --out ~/icc_runs/run01
# Pi T3  scripts/record_bag.sh ~/icc_runs/run01
# Lap T1 ros2 launch launch/slam_compare.launch.py
# Lap T2 python3 tools/bench_monitor.py --config config/e1_laptop.yaml --out $RUN
# (screen recorder on; phone recording)
# Pi T4  scripts/run_tracer.sh ~/icc2027_nodes/v35_smart_tracer.py ~/icc_runs/run01
# ... when exploration has ended, Ctrl+C in Pi T4 (sends zero velocity)
# Lap    scripts/save_slam_state.sh $RUN cartographer
# Ctrl+C: Lap T2, Pi T2, Pi T3, Lap T1, Pi T1
scp -r PI:~/icc_runs/run01/{monitor_*,summary_*,last_*,tracer_*} $RUN/   # PI = the Pi's ssh host
python3 tools/analyze_run.py $RUN --config config/analysis_e1.yaml
```

(Pi terminals run from `~/cbf_safety_icc2027` on the Pi; laptop terminals from the laptop clone.)

**SLAM compute on the Pi (after the run, robot not needed):**

```bash
# Pi T1  ros2 launch launch/slam_compare.launch.py use_sim_time:=true rviz:=false
# Pi T2  python3 tools/bench_monitor.py --config config/e1_pi_slam_replay.yaml \
#            --out ~/icc_runs/run01_replay --ros-args -p use_sim_time:=true
# Pi T3  ros2 bag play ~/icc_runs/run01/bag --clock
```

**E0 (optional, Fig. 1): teleop through clutter.** Same as E1 with `--frontier n` and
`ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=cmd_vel_raw`; the laptop
monitor logs both commands and the analysis reports how often the filter changed speed and turn.

How many runs: at least three per experiment, all reported (`summarize_runs.py` gives
median and range). A run that fails is kept and reported as a failure with its reason in a
`NOTE.md`; it is renamed, never deleted.

## After each run

The run folder should hold: `run.yaml` (filled in), `tracer_answers.yaml`,
`tracer_console.log`, `monitor_*.jsonl.gz`, `summary_*.json`, `last_map.pgm/.yaml`,
`last_cbf_map_markers.json` (and for V58/V59 `cbf_map_FINAL_*.json`), `cartographer.pbstream`.
`analyze_run.py` writes `analysis/summary.md`, `results.json` and `figures/` (storage, map
bytes over time, CPU over time, barrier, overlay of the tracer map on the SLAM grid with the
ground truth). Then:

```bash
python3 tools/summarize_runs.py results/e1/run* -o results/e1
```

writes `summary_table.md/.csv/.tex`. Upload the run's videos to the Drive folder under the same
`results/<experiment>/<run>/` path.

## Filming

* Phone on a tripod, as high and as close to straight down as you can; 1080p, 30 fps; lock
  focus and exposure; room lights on; nothing moving in the frame except the robot.
* Laptop screen: OBS or SimpleScreenRecorder (GNOME's built-in recorder stops after 30 s).
  Layout: RViz (`rviz/icc2027_compare.rviz`: SLAM grid, scan, tracer map) large, with the tracer
  console and the monitor small beside it.
* Sync: the phone video's subtitle file (`.srt`) and the screen recording's file name carry
  their start times; the robot's first motion in the logs gives a common event.

## Caveats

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

## License

Apache-2.0, as `cbf_safety`.
