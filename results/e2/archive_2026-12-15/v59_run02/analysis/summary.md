# Run e2_v59_run02

## Storage

Tracer map: saved map file cbf_map_FINAL_1797284476.json.

- tracer map: 5.8 kB JSON, 2.3 kB gzip; 301 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 156 points
  - boundary polygon: 0.3 kB, 17 points
  - boundary raw points: 2.0 kB, 119 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 1.0 kB JSON, 0.5 kB gzip
- grid over the tracer map's bounding box (28.3 m2) at 0.05 m: 11.2 kB; tracer map = 52.3 % of it (47.7 % smaller)
- grid over the tracer map's bounding box (28.3 m2) at 0.01 m: 277.0 kB; tracer map = 2.1 % of it (97.9 % smaller)
- SLAM grid 580 x 537 at 0.010 m: 304.2 kB (1 byte/cell), 3.6 kB gzip
- SLAM saved state: 3758.7 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 563 | 161710.3 kB | 303.1 kB | 1.00 s | 287.73 kB/s |
| /submap_list | slam | 1877 | 1406.3 kB | 0.8 kB | 0.30 s | 2.50 kB/s |
| /cbf_contour_map | tracer | 1 | 5.8 kB | 5.8 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 45 | 837.9 kB | 19.1 kB | 3.00 s | 2.77 kB/s |
| /scan | sensor | 2792 | 8027.0 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 41.2 % | 47.9 % | 52.1 % | 318 MB |
| sim_pc:slam | 13.9 % | 23.0 % | 154.4 % | 147 MB |
| sim_pc:rviz | 7.6 % | 18.1 % | 23.9 % | 215 MB |
| sim_pc:tracer_v59 | 9.9 % | 14.1 % | 32.6 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 2792 scans)

- front: D_min 15.5 cm, h_min 0.0141, 0 scans with h < 0
- rear: D_min 10.4 cm, h_min 0.0007, 0 scans with h < 0
- front_true: D_min 12.4 cm, h_min 0.0054, 0 scans with h < 0
- rear_true: D_min 11.8 cm, h_min 0.0039, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 1.6 cm and 0.2 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 3.7 cm | r +2.3 cm | 1.4 cm | r -3.3 cm |
| p2 (-1.1, +0.0) | 0.0 cm | r +1.9 cm | 0.8 cm | r -3.3 cm |
| p3 (-1.1, +1.1) | 0.3 cm | r +1.7 cm | 1.6 cm | r -3.6 cm |
| p4 (+0.0, -1.1) | 2.6 cm | r +2.0 cm | 2.7 cm | r -3.0 cm |
| p5 (+0.0, +0.0) | 0.3 cm | r +2.0 cm | 1.2 cm | r -2.5 cm |
| p6 (+0.0, +1.1) | 0.1 cm | r +1.7 cm | 1.5 cm | r -3.2 cm |
| p7 (+1.1, -1.1) | 4.7 cm | r +1.7 cm | 3.6 cm | r -3.3 cm |
| p8 (+1.1, +0.0) | 3.6 cm | r +1.6 cm | 3.0 cm | r -2.8 cm |
| p9 (+1.1, +1.1) | 4.5 cm | r +1.6 cm | 3.0 cm | r -3.1 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 303.1 kB/s | 5.84 kB/s |
| 2 | 606.2 kB/s | 11.68 kB/s |
| 4 | 1212.5 kB/s | 23.35 kB/s |
| 8 | 2424.9 kB/s | 46.70 kB/s |
| 16 | 4849.8 kB/s | 93.40 kB/s |
