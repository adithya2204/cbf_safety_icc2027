# cbf_safety_icc2027

**Experiments, results and analysis behind the ICC 2027 paper *Storage-efficient safe exploration and mapping using point cloud control barrier functions*: the paper's hardware and simulation runs repeated with full recording, next to Cartographer SLAM on the same data.**

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)
![Python 3.10](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![ICC-12](https://img.shields.io/badge/ICC--12-Paper%20ID%20189-0E7C86)
![License: Apache-2.0](https://img.shields.io/badge/License-Apache%202.0-blue)

In the paper, a TurtleBot3 explores an unknown room with a safety filter built directly on its LiDAR point cloud, and keeps a map of outlines and fitted shapes instead of an occupancy grid. The paper compared that map with a grid it computed, not with a SLAM system that actually ran. This repository closes that gap. It re-runs the hardware result (TurtleBot3 Burger, Raspberry Pi 4) and the simulation result (Gazebo TurtleBot3 world), runs Cartographer on the same scans, and measures storage, map traffic, compute, clearance and map accuracy for both in the same run.

![Simulation run: Gazebo on the left; the tracer's map over Cartographer's grid on the right](images/simulation_run.gif)

*E2 simulation run, about 15x speed. Left: Gazebo. Right: the tracer's map (outline and fitted pillars; magenta while exploring, cyan when finished) drawn over the grid that Cartographer built from the same scans.*

> **Paper:** A. Pothula, K. Shenoy and A. D. Mahindrakar, "Storage-efficient safe exploration and mapping using point cloud control barrier functions", 12th Indian Control Conference (ICC-12), IIT Kharagpur, January 2027. Paper ID 189; session TuSLB, paper TuSLB.5.

---

## Contents

- [How this repository relates to cbf_safety](#how-this-repository-relates-to-cbf_safety)
- [What each experiment tests](#what-each-experiment-tests)
- [Experiment setup](#experiment-setup)
- [Results](#results)
  - [E1: hardware](#e1-hardware)
  - [E2: simulation](#e2-simulation)
  - [Against Cartographer](#against-cartographer)
  - [Failed runs and limitations](#failed-runs-and-limitations)
- [Which code was run](#which-code-was-run)
- [Repository layout](#repository-layout)
- [Setup](#setup)
- [Running the experiments](#running-the-experiments)
- [After each run](#after-each-run)
- [Filming](#filming)
- [Caveats](#caveats)
- [Acknowledgements](#acknowledgements)
- [License](#license)

---

## How this repository relates to cbf_safety

| Repository | What it holds | Where it goes |
|---|---|---|
| `cbf_safety` (private, see below) | The ROS 2 package: CBF-QP safety filter, smart tracer, launch files | The robot (Raspberry Pi) and the PC, inside the colcon workspace |
| `cbf_safety_icc2027` (this one) | Experiment scripts, monitor and analysis tools, configs, ground truth, results | The PC, and the Pi only when running E1; **outside** the colcon workspace |
| Google Drive folder `ICC2027_Paper189` | Run videos (phone and screen recordings) and the talk | Drive only ([link](https://drive.google.com/drive/folders/1CF6gflfrHqmOf2QB-BIiIC5OzQ7g24sg); private) |

No robot code lives here. `scripts/get_tracer.sh` extracts the exact tracer file used for each result from the git history of `cbf_safety` and runs it unchanged; `config/versions.yaml` names the commits. Videos are not in git (GitHub refuses files over 100 MB); the Drive folder mirrors `results/<experiment>/<run>/`.

### Code and data availability

The results, logs, maps and analysis tools in this repository are public. The ROS 2 package `cbf_safety` that produced them is kept in a private repository, and the run videos are in a private Drive folder. To use or review the code, or to see the videos, contact Adithya Pothula (adithyapothula123@gmail.com). `config/versions.yaml` names the exact commit behind each result, so the code you receive can be matched to the results here.

---

## What each experiment tests

| Paper claim | Experiment | What is measured |
|---|---|---|
| Hardware map of raw boundary points, about 1160 points and 20 KB, about 94 % below a 0.01 m grid (Sec. VIII-C) | **E1**, V35 on the TurtleBot3 | map size and point count K; the same against a real SLAM grid and SLAM's saved state |
| Simulation map of 9 primitives and a 19-vertex outline, 8.3 KB, about 97 % below a 0.01 m grid (Sec. VIII-D) | **E2**, V58/V59 in Gazebo | the same, plus pillar positions against the world file |
| The map can be shared over a limited link (Sec. I, VII-D) | E1, E2 | bytes on the map topics during the run; SLAM re-sends its whole grid every period |
| No SLAM back end; runs on a Raspberry Pi 4 (Sec. VIII) | E1 | CPU and memory of the tracer and of SLAM |
| The barrier h stays non-negative (Figs. 1 and 4) | E1, E2 (E0 for Fig. 1) | h recomputed from `/scan`; intervention rates in teleop runs |

The paper's numbers depend on the room. The hardware test room here (2.79 x 1.73 m) is about six times smaller than the room of the paper's Fig. 3, so K and kB differ from the paper even if nothing else does. The re-runs are reported next to the paper's figures; nothing was tuned to reach them.

---

## Experiment setup

```mermaid
flowchart LR
    subgraph PI["TurtleBot3 Burger (Raspberry Pi 4)"]
        bringup["turtlebot3_bringup<br/>LiDAR + base"]
        tracer["tracer under test<br/>(V35, run unchanged)"]
        monpi["bench_monitor<br/>CPU, topic bytes"]
        bag["record_bag"]
    end
    subgraph LAP["Laptop"]
        slam["Cartographer<br/>slam_compare.launch.py"]
        rviz["RViz<br/>SLAM grid + tracer map"]
        monlap["bench_monitor<br/>CPU, topic bytes, Wi-Fi"]
    end
    bringup -->|"/scan, /odom"| tracer
    tracer -->|"/cmd_vel"| bringup
    bringup -->|"/scan, /odom over Wi-Fi"| slam
    tracer -->|"/cbf_map_markers"| rviz
    slam -->|"/map"| rviz
    monpi --> run[("run folder<br/>logs, maps, SLAM state")]
    monlap --> run
    run --> analyze["analyze_run.py<br/>summary.md + figures"]
    analyze --> table["summarize_runs.py<br/>median and range"]
```

E1 (hardware) runs the tracer on the Pi and Cartographer on the laptop, as drawn above. E2 (simulation) runs everything on one PC, with Gazebo in place of the robot. In both, a monitor on each machine logs the CPU of every process and the serialized size of every message on the map topics, so storage and traffic are measured, not computed. At the end of a run Cartographer's full internal state is saved as well, since that is what SLAM would have to keep or share beyond its grid image. `analyze_run.py` turns one run folder into a summary and figures; `summarize_runs.py` reports the median and range over runs.

---

## Results

### E1: hardware

![Hardware run filmed from above: the TurtleBot3 explores the test room, traces the walls and the box, and stops on its own](images/hardware_run.gif)

*E1 run 1, about 10x speed. V35 runs on the robot's Raspberry Pi 4.*

One run (V35 on the Pi 4, test room with one box, Cartographer at 0.05 m on the laptop). Full numbers: [`results/e1/run01/analysis/summary.md`](results/e1/run01/analysis/summary.md).

| Measure | Value |
|---|---|
| Tracer map | 10.8 kB JSON (3.7 kB gzip), 666 points |
| Grid of the same box at 0.01 m | 52.8 kB, so the tracer map is 80 % smaller |
| Box centre against the tape measurement | 0.6 cm |
| Tracer CPU on the Pi 4 | 39 % of one core (mean), 56 % (95th percentile); control rate about 19 Hz |

<p align="center">
  <img src="results/e1/run01/analysis/figures/storage.png" width="52%" alt="E1 storage: tracer map against Cartographer grid and saved state, log scale">
  <img src="results/e1/run01/analysis/figures/overlay.png" width="40%" alt="E1 overlay: tracer map in blue over Cartographer's grid, ground truth dashed">
</p>

*Left: stored bytes, log scale. Right: the tracer map (blue) moved into the SLAM frame over Cartographer's grid, with the measured room and box dashed. Cartographer's grid in this run is distorted (it ran on the laptop and received the scans over Wi-Fi; the cause was not established), so map accuracy here is judged against the tape measurement, not against the grid.*

The saving (80 %) is smaller than the paper's 94 % because the room is smaller: a grid grows with the area of the room, the tracer map with the length of the boundaries it traces. The box size comes out about 14 cm too large, because this version stores the traced points of an object and the analysis fits a circle to a rectangular box.

### E2: simulation

Three runs in the Gazebo TurtleBot3 world (V59 with outline RDP tolerance 0.07 m; Cartographer publishing its grid at 0.01 m). Values are median [min-max]. Full table: [`results/e2/summary_table.md`](results/e2/summary_table.md).

<p align="center">
  <img src="results/e2/v59_r3/analysis/figures/overlay.png" width="44%" alt="E2 overlay: tracer outline and fitted pillars in blue over Cartographer's grid, ground truth dashed">
  <img src="results/e2/v59_r3/analysis/figures/storage.png" width="54%" alt="E2 storage: tracer map against Cartographer grid and saved state, log scale">
</p>

*Run 3. Left: the tracer's outline and its nine fitted pillars (blue) over Cartographer's grid, with the world file's pillars dashed. Right: stored bytes, log scale.*

| Measure | Tracer map | Cartographer |
|---|---|---|
| Stored map | 6.2 kB [5.9-6.3] JSON; primitives and outline alone 1.0 kB | 304.7 kB grid; saved state 3.8 MB [3.2-4.9] |
| Against a 0.01 m grid of the same box (276.6 kB) | 97.8 % smaller [97.7-97.9] | - |
| Map traffic per run | 6.2 kB, sent once | 114 MB [104-144], whole grid at about 1 Hz |
| CPU (one core = 100 %) | 11 % [11-12] | 18 % [16-22] |
| Pillar-centre error (per-pillar medians) | 0.3-6.2 cm | 1.1-4.1 cm |
| Scans with h < 0 (d_safe 0.10 m) | at most 12 of 1756-2418 per run | - |

<p align="center">
  <img src="results/e2/v59_r3/analysis/figures/map_bytes_over_time.png" width="49%" alt="E2 cumulative map bytes over time: Cartographer's /map against the tracer's topics">
  <img src="results/e2/v59_r3/analysis/figures/cpu_over_time.png" width="49%" alt="E2 CPU over time per process">
</p>

*Run 3. Left: map bytes sent so far, log scale; Cartographer re-sends its whole grid every period, the tracer sends its final map once. Right: CPU per process; Gazebo runs on the same PC, so E1 is the reference for compute.*

### Against Cartographer

The tracer's advantage is the stored map and its traffic: about 6 kB sent once, against a grid re-sent every second (114 MB per run in E2) and a saved SLAM state of several megabytes. It also used less CPU in E2. Cartographer places the pillars better (1.1-4.1 cm against 0.3-6.2 cm): it matches every scan to its submap, while the tracer corrects odometry only by translation snaps of about 3 cm, with no rotation correction and no back end. Compressed, the comparison narrows (Cartographer's 0.01 m grid gzips to 3.5 kB, the tracer file to 2.4 kB), so the gain is mainly in raw size and in structure: a list of shapes rather than an image.

### Failed runs and limitations

Failed runs are kept and documented, never deleted.

<p align="center">
  <img src="results/e1/limitation_two_boxes/overlay.png" width="40%" alt="Two-box run: the first box and the room are traced, the second box is not">
</p>

*E1 with two boxes ([`results/e1/limitation_two_boxes/`](results/e1/limitation_two_boxes/NOTE.md)): the first box and the room were traced, the second box (right) never was. V35 counts a surface as already mapped within 0.45 m of a traced contour and turns away from a mapped surface closer than 0.5 m. With the first box in the middle of a 1.73 m wide room, both lanes beside it were closed to the robot.*

- [`results/e1/failed_run01_wifi/`](results/e1/failed_run01_wifi/NOTE.md): Cartographer lost track during the run, so its comparison is unusable; `run01/` is the repeat.
- `results/e2/archive_2026-12-15/`: the earlier E2 runs (V58, and V59 trials at other RDP tolerances and grid resolutions) that led to the final settings.

---

## Which code was run

`config/versions.yaml`, extracted by `scripts/get_tracer.sh` from `cbf_safety`:

| Version | Commit | Used for | Map it saves |
|---|---|---|---|
| **V35** | `460edee` (branch `archive/early-cbf-nodes`, 13 Apr 2026) | Paper's hardware result (Sec. VIII-C); E1 | None: its map exists only as `/cbf_map_markers`, re-sent whole each time a trace closes |
| **V58** | `f348592` (`main`, 28 Nov 2026) | Paper's simulation result (Sec. VIII-D) | `~/cbf_map_FINAL_<time>.json` at STABLE_COMPLETE, published once on `/cbf_contour_map` |
| **V59** | `140ec06` (`main`, 15 Dec 2026) | E2 (after the paper) | as V58 |

**V35** is the reactive-tracing node of the hardware result. It draws each trace as a line strip in `odom` (Fig. 3a), joins a boundary's first and last points with a straight segment (the closure limitation in Sec. VIII-C) and corrects odometry by translation only. The analysis rebuilds its map from the last marker message and encodes the points as the V58 JSON does (4 decimals, about 17 bytes per point; 1160 points x 17 B is about 20 KB, which matches the paper).

**V58** is the primitive-fitting node (the paper's V57 plus hardware fixes).

**V59** is V58 plus two outline fixes, each behind a switch (`FIX_GAP_WRAP`, `FIX_SMOOTH_ZEROS`; both False gives V58). E2 runs 1-2 showed an inward notch about 1 m deep at 0 deg from the sweep centre in every V58 outline: a gap in the radial sweep that crossed 0 deg was split in two and never filled, and the smoothing counted empty bins as radius 0. V59 also makes the outline RDP tolerance a ROS parameter (`rdp_epsilon`, default 0.10 m; V58 used 0.15 m, which kept only 13-14 vertices and left wall points up to 15-20 cm off the outline). V56 had raised the tolerance from 0.11 m against hardware scan noise, so the paper's Fig. 5 (19 vertices) most likely predates V56 (a hypothesis; the old files were not found). V59 is presented as "after the paper", next to V58, never in its place.

<details>
<summary>V59's display switch, FIX_FRAME_LOCKED</summary>

The tracer's markers are in `odom`. With Fixed Frame `map`, RViz places each marker with Cartographer's `map->odom` at arrival and keeps it there. That transform jumps by several degrees for a fraction of a second during fast turns (up to 17 deg in one run), and the final outline, sent once at MISSION COMPLETE, froze 3.7 deg and 5 cm off the grid. With the switch, at MISSION COMPLETE all markers are sent once more as frame_locked, so they settle on the grid about 0.5 s later. During the run they stay unlocked: locked for the whole run, they shook with every jump. The saved map is the same either way.
</details>

All three read their settings from start-up prompts. `scripts/run_tracer.sh` answers them with the paper's values (safe distance 0.20 m, gamma 1.0, front look-ahead 0.15 m, standoff 0.20 m, V58/V59 orbit 300 deg, frontier exploration on) and records the answers and the file's sha256 in the run folder. All three treat the scan origin as the robot centre (the LiDAR is really 4.5 cm behind the axle).

**SLAM.** Cartographer through TurtleBot3's own launch file (`turtlebot3_cartographer`, LDS configuration), the method of the paper's reference [2], already configured for this robot by its maintainers, so the comparison involves no tuning by us. Its grid is 0.05 m by default; `resolution:=0.01` makes it publish `/map` at 0.01 m, so the paper's 0.01 m comparison is measured, not computed. Its submaps are still built at 0.05 m, so the finer grid is larger but not more detailed. `slam:=slam_toolbox` (package defaults, `config/slam_toolbox_params.yaml`) is the alternative. None of the tracers publishes `map -> odom`, so SLAM can use the frame name `map`.

---

## Repository layout

```
cbf_safety_icc2027/
├── config/
│   ├── versions.yaml                 # which cbf_safety commit produced which result
│   ├── e1_pi.yaml, e1_laptop.yaml,
│   │   e1_pi_slam_replay.yaml, e2_gazebo.yaml   # monitor configs
│   ├── analysis_e1.yaml, analysis_e2.yaml       # analysis configs
│   ├── truth_test_room.yaml, truth_tb3_world.yaml   # ground truth
│   └── slam_toolbox_params.yaml
├── launch/slam_compare.launch.py     # SLAM + RViz view of both maps
├── rviz/icc2027_compare.rviz         # /map, /scan and /cbf_map_markers in frame map
├── scripts/                          # get_tracer, run_tracer, new_run, record_bag, save_slam_state
├── tools/
│   ├── bench_monitor.py              # ROS 2 monitor: CPU per process, bytes per topic
│   ├── analyze_run.py                # one run folder -> analysis/summary.md, results.json, figures/
│   ├── summarize_runs.py             # several runs -> summary_table.md/.csv/.tex
│   ├── gazebo_truth.py, monitor_core.py
│   └── test_icc_tools.py             # offline checks on a synthetic run (no ROS)
├── results/
│   ├── e1/                           # hardware runs
│   └── e2/                           # simulation runs; archive_2026-12-15/ holds the earlier trials
└── images/                           # figures for this README
```

`python3 tools/test_icc_tools.py` checks the analysis on a synthetic run with known answers. `bench_monitor.py` needs ROS 2 and `python3-psutil`.

---

## Setup

Re-running the experiments needs access to the private `cbf_safety` repository (see [Code and data availability](#code-and-data-availability)).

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
#   writes ~/icc2027_nodes/v35_smart_tracer.py, v58_..., v59_...
sudo apt install ros-humble-turtlebot3-cartographer ros-humble-slam-toolbox python3-psutil
```

If `cbf_safety` is not at `~/turtlebot3_ws/src/cbf_safety`, set `CBF_SAFETY_DIR` before running `get_tracer.sh`.

**Pi (only for E1).** The Pi needs `cbf_safety` (for `get_tracer.sh`) and this repository's tools and scripts, not the results:

```bash
cd ~
git clone --filter=blob:none --sparse git@github.com:adithya2204/cbf_safety_icc2027.git
cd cbf_safety_icc2027 && git sparse-checkout set config scripts tools launch
scripts/get_tracer.sh V35
sudo apt install ros-humble-cartographer-ros python3-psutil   # cartographer only for the replay
```

**Before the runs:**

1. In `config/e1_laptop.yaml`, set `net_interfaces` to your Wi-Fi interface (`ip link`).
2. Ground truth: re-measure the boxes if they were moved (`config/truth_test_room.yaml`). `config/truth_tb3_world.yaml` was checked against the TurtleBot3 world on 14 Dec 2026. **`start_pose` is the pose of the odometry origin in the truth frame** (the frame the tracer writes its map in). On the robot that is where it started; in TurtleBot3's Gazebo setup `/odom` is reported in world coordinates, so for E2 it is `[0, 0, 0]`, not the spawn pose.
3. Do **E2 first**: it tests every tool without risking the robot.

---

## Running the experiments

All commands run from the top of this repository (`cd ~/cbf_safety_icc2027`). Every terminal needs `RUN` set to the run folder.

### E2: Gazebo (one PC)

```bash
RUN=$(scripts/new_run.sh e2 run01)                     # .../results/e2/run01
# T1  ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
# T2  ros2 launch launch/slam_compare.launch.py use_sim_time:=true resolution:=0.01
# T3  python3 tools/bench_monitor.py --config config/e2_gazebo.yaml --out $RUN \
#         --ros-args -p use_sim_time:=true
# T4  scripts/run_tracer.sh ~/icc2027_nodes/v59_smart_tracer.py $RUN --sim --rdp 0.07
# ... wait for "MISSION COMPLETE" and "Final map -> ..." ...
# T0  scripts/save_slam_state.sh $RUN cartographer      (before stopping anything)
# then Ctrl+C in T3 (monitor), T4, T2, T1; copy the newest ~/cbf_map_FINAL_*.json into $RUN
python3 tools/analyze_run.py $RUN --config config/analysis_e2.yaml
```

CPU numbers from E2 include Gazebo on the same machine: use E1 for compute claims. If a monitor was started and stopped by mistake, move its `monitor_*.jsonl.gz` into `$RUN/aborted/`, because the analysis merges every monitor log in the run folder.

### E1: hardware (Pi + laptop)

Before the first E1 run, do a **compute check on the Pi** with the wheels off the floor: `run_tracer.sh ... --frontier n` (V35 then only filters `/cmd_vel_raw`, which nobody sends) with the Pi monitor running for 60 s. In `summary_pi.json`, `/cmd_vel` should be close to 20 Hz. If it is much lower, run V35 on the laptop and say so in `run.yaml`.

Every run: check `date` on both machines (the Pi has no real-time clock), mark the start pose on the floor, measure it in the room frame, start the recordings, then:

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

Pi terminals run from `~/cbf_safety_icc2027` on the Pi; laptop terminals from the laptop clone.

**SLAM compute on the Pi** (after the run, robot not needed):

```bash
# Pi T1  ros2 launch launch/slam_compare.launch.py use_sim_time:=true rviz:=false
# Pi T2  python3 tools/bench_monitor.py --config config/e1_pi_slam_replay.yaml \
#            --out ~/icc_runs/run01_replay --ros-args -p use_sim_time:=true
# Pi T3  ros2 bag play ~/icc_runs/run01/bag --clock
```

### E0 (optional, Fig. 1): teleop through clutter

Same as E1 with `--frontier n` and `ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=cmd_vel_raw`. The laptop monitor logs both commands, and the analysis reports how often the filter changed the speed and the turn.

**How many runs:** at least three per experiment, all reported (`summarize_runs.py` gives the median and range). A run that fails is kept and reported as a failure, with its reason in a `NOTE.md`; it is renamed, never deleted.

---

## After each run

The run folder should hold `run.yaml` (filled in), `tracer_answers.yaml`, `tracer_console.log`, `monitor_*.jsonl.gz`, `summary_*.json`, `last_map.pgm/.yaml`, `last_cbf_map_markers.json` (and for V58/V59 `cbf_map_FINAL_*.json`) and `cartographer.pbstream`. `analyze_run.py` writes `analysis/summary.md`, `results.json` and `figures/` (storage, map bytes over time, CPU over time, barrier, and the overlay of the tracer map on the SLAM grid with the ground truth). Then:

```bash
python3 tools/summarize_runs.py results/e1/run* -o results/e1
```

writes `summary_table.md/.csv/.tex`. Upload the run's videos to the Drive folder under the same `results/<experiment>/<run>/` path.

## Filming

- Phone on a tripod, as high and as close to straight down as you can; 1080p, 30 fps; lock focus and exposure; room lights on; nothing moving in the frame except the robot.
- Laptop screen: OBS or SimpleScreenRecorder (GNOME's built-in recorder stops after 30 s). Layout: RViz (`rviz/icc2027_compare.rviz`: SLAM grid, scan, tracer map) large, with the tracer console and the monitor small beside it.
- Sync: the phone video's subtitle file (`.srt`) and the screen recording's file name carry their start times, and the robot's first motion in the logs gives a common event.

## Caveats

- Bytes are serialized message sizes (what DDS carries, without packet headers). Wi-Fi interface totals are logged too but include everything (RViz, scans, odometry).
- The "grid over the same box" is the paper's method (bounding box / resolution², 1 byte per cell). A real SLAM grid also covers unknown space around the room, so it is usually larger; both are reported.
- The swarm table in each summary is arithmetic from one measured robot, not a multi-robot experiment.
- The barrier is recomputed from `/scan` with a fixed d_safe. The node changes its margin by state, so this is a check of clearance, not the node's internal value.
- V35's map size is that of its marker contents encoded like the V58 file; V35 itself writes no file.
- Map accuracy: ruler ground truth (box sizes about ±0.3 cm, positions 1-2 cm); the start pose is measured by hand for each run.
- E1 is one run, and E2 is three runs of one world: enough for the median and range shown, not for wider statistics.

---

## Acknowledgements

Developed in the Systems and Control Lab, Department of Electrical Engineering, IIT Madras, under the supervision of Prof. Arun D. Mahindrakar, as part of the FedEx SMART Center project *Autonomous Inventory Handling: Guaranteed Safety and Optimality*.

**Author:** Adithya Pothula ([adithyapothula123@gmail.com](mailto:adithyapothula123@gmail.com))

## License

Apache License 2.0. See [LICENSE](LICENSE).
