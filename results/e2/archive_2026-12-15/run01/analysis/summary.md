# Run e2_run01

## Storage

Tracer map: saved map file cbf_map_FINAL_1797254458.json.

- tracer map: 5.8 kB JSON, 2.3 kB gzip; 300 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.5 kB, 151 points
  - boundary polygon: 0.2 kB, 15 points
  - boundary raw points: 2.1 kB, 125 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 0.9 kB JSON, 0.4 kB gzip
- grid over the tracer map's bounding box (28.3 m2) at 0.05 m: 11.2 kB; tracer map = 52.1 % of it (47.9 % smaller)
- grid over the tracer map's bounding box (28.3 m2) at 0.01 m: 276.6 kB; tracer map = 2.1 % of it (97.9 % smaller)
- SLAM grid 126 x 117 at 0.050 m: 14.4 kB (1 byte/cell), 0.6 kB gzip

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 370 | 5234.8 kB | 14.5 kB | 1.00 s | 14.19 kB/s |
| /submap_list | slam | 1234 | 923.9 kB | 0.7 kB | 0.30 s | 2.50 kB/s |
| /cbf_contour_map | tracer | 1 | 5.8 kB | 5.8 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 56 | 1103.5 kB | 22.9 kB | 3.00 s | 3.33 kB/s |
| /scan | sensor | 1839 | 5287.1 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 39.7 % | 44.8 % | 47.3 % | 319 MB |
| sim_pc:slam | 16.1 % | 43.7 % | 154.0 % | 133 MB |
| sim_pc:rviz | 4.9 % | 6.0 % | 7.1 % | 242 MB |
| sim_pc:tracer_v58 | 11.3 % | 15.1 % | 18.0 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 1840 scans)

- front: D_min 15.3 cm, h_min 0.0135, 0 scans with h < 0
- rear: D_min 10.4 cm, h_min 0.0008, 0 scans with h < 0
- front_true: D_min 12.3 cm, h_min 0.0052, 0 scans with h < 0
- rear_true: D_min 12.7 cm, h_min 0.0062, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 1.7 cm and 0.2 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 5.6 cm | r +1.9 cm | 1.5 cm | r -3.1 cm |
| p2 (-1.1, +0.0) | 0.2 cm | r +2.3 cm | 1.3 cm | r -2.7 cm |
| p3 (-1.1, +1.1) | 0.3 cm | r +1.6 cm | 2.7 cm | r -3.6 cm |
| p4 (+0.0, -1.1) | 5.5 cm | r +1.9 cm | 2.0 cm | r -2.4 cm |
| p5 (+0.0, +0.0) | 2.5 cm | r +1.7 cm | 1.5 cm | r -2.5 cm |
| p6 (+0.0, +1.1) | 3.6 cm | r +1.8 cm | 2.6 cm | r -2.9 cm |
| p7 (+1.1, -1.1) | 7.6 cm | r +2.0 cm | 3.2 cm | r -2.7 cm |
| p8 (+1.1, +0.0) | 2.4 cm | r +1.8 cm | 4.0 cm | r -2.8 cm |
| p9 (+1.1, +1.1) | 7.9 cm | r +1.5 cm | 3.4 cm | r -2.8 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 14.5 kB/s | 5.82 kB/s |
| 2 | 29.0 kB/s | 11.64 kB/s |
| 4 | 58.0 kB/s | 23.28 kB/s |
| 8 | 116.0 kB/s | 46.56 kB/s |
| 16 | 232.0 kB/s | 93.12 kB/s |
