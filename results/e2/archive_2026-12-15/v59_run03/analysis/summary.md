# Run e2_v59_run03

## Storage

Tracer map: saved map file cbf_map_FINAL_1797285768.json.

- tracer map: 5.8 kB JSON, 2.3 kB gzip; 297 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 159 points
  - boundary polygon: 0.3 kB, 20 points
  - boundary raw points: 1.8 kB, 109 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 1.0 kB JSON, 0.5 kB gzip
- grid over the tracer map's bounding box (28.1 m2) at 0.05 m: 11.1 kB; tracer map = 52.0 % of it (48.0 % smaller)
- grid over the tracer map's bounding box (28.1 m2) at 0.01 m: 275.1 kB; tracer map = 2.1 % of it (97.9 % smaller)
- SLAM grid 584 x 540 at 0.010 m: 308.0 kB (1 byte/cell), 3.6 kB gzip
- SLAM saved state: 3463.5 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 407 | 116300.9 kB | 304.7 kB | 1.00 s | 286.42 kB/s |
| /submap_list | slam | 1344 | 783.6 kB | 0.6 kB | 0.30 s | 1.94 kB/s |
| /cbf_contour_map | tracer | 1 | 5.8 kB | 5.8 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 43 | 816.1 kB | 20.4 kB | 3.00 s | 2.79 kB/s |
| /scan | sensor | 2015 | 5793.1 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 40.6 % | 46.6 % | 50.1 % | 319 MB |
| sim_pc:slam | 15.3 % | 23.0 % | 126.6 % | 136 MB |
| sim_pc:rviz | 5.1 % | 7.0 % | 10.0 % | 216 MB |
| sim_pc:tracer_v59 | 11.0 % | 15.0 % | 29.8 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 2016 scans)

- front: D_min 12.4 cm, h_min 0.0055, 0 scans with h < 0
- rear: D_min 19.0 cm, h_min 0.0260, 0 scans with h < 0
- front_true: D_min 9.7 cm, h_min -0.0006, 2 scans with h < 0
- rear_true: D_min 18.3 cm, h_min 0.0236, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 1.9 cm and 0.2 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 3.5 cm | r +1.5 cm | 2.3 cm | r -3.2 cm |
| p2 (-1.1, +0.0) | 0.2 cm | r +1.8 cm | 0.3 cm | r -3.2 cm |
| p3 (-1.1, +1.1) | 0.1 cm | r +2.0 cm | 1.1 cm | r -3.3 cm |
| p4 (+0.0, -1.1) | 3.6 cm | r +1.7 cm | 3.4 cm | r -3.3 cm |
| p5 (+0.0, +0.0) | 0.1 cm | r +1.9 cm | 1.7 cm | r -2.5 cm |
| p6 (+0.0, +1.1) | 0.1 cm | r +1.7 cm | 1.6 cm | r -3.1 cm |
| p7 (+1.1, -1.1) | 5.9 cm | r +1.9 cm | 4.1 cm | r -3.4 cm |
| p8 (+1.1, +0.0) | 5.8 cm | r +2.2 cm | 3.3 cm | r -2.6 cm |
| p9 (+1.1, +1.1) | 2.6 cm | r +1.8 cm | 3.0 cm | r -3.1 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 304.7 kB/s | 5.75 kB/s |
| 2 | 609.4 kB/s | 11.50 kB/s |
| 4 | 1218.8 kB/s | 23.00 kB/s |
| 8 | 2437.6 kB/s | 46.01 kB/s |
| 16 | 4875.1 kB/s | 92.02 kB/s |
