# Run e2_v59_r3

## Storage

Tracer map: saved map file cbf_map_FINAL_1797323652.json.

- tracer map: 6.2 kB JSON, 2.4 kB gzip; 320 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 159 points
  - boundary polygon: 0.4 kB, 23 points
  - boundary raw points: 2.1 kB, 129 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 1.1 kB JSON, 0.5 kB gzip
- grid over the tracer map's bounding box (28.3 m2) at 0.05 m: 11.2 kB; tracer map = 55.2 % of it (44.8 % smaller)
- grid over the tracer map's bounding box (28.3 m2) at 0.01 m: 276.6 kB; tracer map = 2.2 % of it (97.8 % smaller)
- SLAM grid 580 x 538 at 0.010 m: 304.7 kB (1 byte/cell), 3.6 kB gzip
- SLAM saved state: 3222.3 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 351 | 104450.5 kB | 303.2 kB | 1.00 s | 298.40 kB/s |
| /submap_list | slam | 1172 | 793.5 kB | 0.7 kB | 0.30 s | 2.26 kB/s |
| /cbf_contour_map | tracer | 1 | 6.2 kB | 6.2 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 44 | 867.8 kB | 20.7 kB | 3.00 s | 2.95 kB/s |
| /scan | sensor | 1756 | 5048.5 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 39.7 % | 44.8 % | 48.1 % | 319 MB |
| sim_pc:slam | 15.7 % | 34.5 % | 106.5 % | 139 MB |
| sim_pc:rviz | 4.8 % | 7.0 % | 10.0 % | 215 MB |
| sim_pc:tracer_v59 | 10.6 % | 14.1 % | 26.5 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 1756 scans)

- front: D_min 19.4 cm, h_min 0.0276, 0 scans with h < 0
- rear: D_min 11.6 cm, h_min 0.0034, 0 scans with h < 0
- front_true: D_min 20.2 cm, h_min 0.0310, 0 scans with h < 0
- rear_true: D_min 13.6 cm, h_min 0.0086, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 2.4 cm and 0.1 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 5.1 cm | r +2.2 cm | 1.5 cm | r -2.6 cm |
| p2 (-1.1, +0.0) | 0.3 cm | r +1.9 cm | 0.3 cm | r -3.5 cm |
| p3 (-1.1, +1.1) | 3.1 cm | r +1.6 cm | 1.1 cm | r -3.5 cm |
| p4 (+0.0, -1.1) | 3.3 cm | r +1.6 cm | 3.0 cm | r -2.5 cm |
| p5 (+0.0, +0.0) | 6.2 cm | r +1.8 cm | 1.6 cm | r -2.9 cm |
| p6 (+0.0, +1.1) | 4.1 cm | r +2.2 cm | 1.9 cm | r -3.1 cm |
| p7 (+1.1, -1.1) | 3.4 cm | r +1.7 cm | 4.1 cm | r -2.9 cm |
| p8 (+1.1, +0.0) | 6.1 cm | r +1.4 cm | 3.4 cm | r -2.9 cm |
| p9 (+1.1, +1.1) | 5.7 cm | r +1.8 cm | 3.1 cm | r -3.4 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 303.2 kB/s | 6.16 kB/s |
| 2 | 606.3 kB/s | 12.33 kB/s |
| 4 | 1212.7 kB/s | 24.66 kB/s |
| 8 | 2425.4 kB/s | 49.31 kB/s |
| 16 | 4850.8 kB/s | 98.62 kB/s |
