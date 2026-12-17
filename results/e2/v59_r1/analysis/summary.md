# Run e2_v59_r1

## Storage

Tracer map: saved map file cbf_map_FINAL_1797321868.json.

- tracer map: 6.3 kB JSON, 2.5 kB gzip; 331 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 157 points
  - boundary polygon: 0.3 kB, 20 points
  - boundary raw points: 2.4 kB, 145 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 1.0 kB JSON, 0.5 kB gzip
- grid over the tracer map's bounding box (28.3 m2) at 0.05 m: 11.2 kB; tracer map = 56.7 % of it (43.3 % smaller)
- grid over the tracer map's bounding box (28.3 m2) at 0.01 m: 276.6 kB; tracer map = 2.3 % of it (97.7 % smaller)
- SLAM grid 582 x 536 at 0.010 m: 304.6 kB (1 byte/cell), 3.5 kB gzip
- SLAM saved state: 3787.5 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 382 | 114353.2 kB | 304.2 kB | 1.00 s | 300.11 kB/s |
| /submap_list | slam | 1271 | 964.2 kB | 0.8 kB | 0.30 s | 2.53 kB/s |
| /cbf_contour_map | tracer | 1 | 6.3 kB | 6.3 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 60 | 1261.3 kB | 24.8 kB | 3.00 s | 3.71 kB/s |
| /scan | sensor | 1908 | 5485.5 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 39.1 % | 44.0 % | 46.0 % | 318 MB |
| sim_pc:slam | 17.5 % | 38.1 % | 129.5 % | 137 MB |
| sim_pc:rviz | 4.8 % | 6.0 % | 9.0 % | 212 MB |
| sim_pc:tracer_v59 | 11.3 % | 14.8 % | 36.8 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 1909 scans)

- front: D_min 8.2 cm, h_min -0.0033, 2 scans with h < 0
- rear: D_min 5.9 cm, h_min -0.0065, 4 scans with h < 0
- front_true: D_min 6.8 cm, h_min -0.0054, 4 scans with h < 0
- rear_true: D_min 7.9 cm, h_min -0.0037, 3 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 2.0 cm and 0.0 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 5.8 cm | r +1.8 cm | 2.6 cm | r -3.1 cm |
| p2 (-1.1, +0.0) | 0.4 cm | r +2.0 cm | 1.4 cm | r -2.5 cm |
| p3 (-1.1, +1.1) | 3.4 cm | r +2.0 cm | 2.2 cm | r -3.7 cm |
| p4 (+0.0, -1.1) | 3.8 cm | r +1.8 cm | 3.1 cm | r -2.7 cm |
| p5 (+0.0, +0.0) | 3.9 cm | r +1.6 cm | 2.2 cm | r -2.4 cm |
| p6 (+0.0, +1.1) | 3.3 cm | r +2.1 cm | 2.7 cm | r -3.0 cm |
| p7 (+1.1, -1.1) | 3.9 cm | r +1.9 cm | 4.1 cm | r -3.4 cm |
| p8 (+1.1, +0.0) | 4.0 cm | r +1.7 cm | 3.7 cm | r -3.3 cm |
| p9 (+1.1, +1.1) | 6.3 cm | r +1.9 cm | 3.9 cm | r -3.4 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 304.1 kB/s | 6.33 kB/s |
| 2 | 608.3 kB/s | 12.67 kB/s |
| 4 | 1216.6 kB/s | 25.34 kB/s |
| 8 | 2433.1 kB/s | 50.67 kB/s |
| 16 | 4866.3 kB/s | 101.35 kB/s |
