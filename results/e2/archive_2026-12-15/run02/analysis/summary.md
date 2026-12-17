# Run e2_run02

## Storage

Tracer map: saved map file cbf_map_FINAL_1797256101.json.

- tracer map: 6.0 kB JSON, 2.4 kB gzip; 314 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 160 points
  - boundary polygon: 0.2 kB, 15 points
  - boundary raw points: 2.1 kB, 130 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 0.9 kB JSON, 0.4 kB gzip
- grid over the tracer map's bounding box (28.2 m2) at 0.05 m: 11.2 kB; tracer map = 54.1 % of it (45.9 % smaller)
- grid over the tracer map's bounding box (28.2 m2) at 0.01 m: 276.0 kB; tracer map = 2.2 % of it (97.8 % smaller)
- SLAM grid 126 x 118 at 0.050 m: 14.5 kB (1 byte/cell), 0.6 kB gzip
- SLAM saved state: 3510.8 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 407 | 5524.3 kB | 14.4 kB | 1.00 s | 13.61 kB/s |
| /submap_list | slam | 1358 | 807.4 kB | 0.6 kB | 0.30 s | 1.98 kB/s |
| /cbf_contour_map | tracer | 1 | 6.1 kB | 6.1 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 44 | 799.2 kB | 20.1 kB | 3.00 s | 2.69 kB/s |
| /scan | sensor | 2024 | 5819.0 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 40.3 % | 45.6 % | 52.1 % | 319 MB |
| sim_pc:slam | 13.0 % | 25.8 % | 121.0 % | 123 MB |
| sim_pc:rviz | 4.5 % | 6.0 % | 8.0 % | 240 MB |
| sim_pc:tracer_v58 | 10.7 % | 14.6 % | 16.6 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 2024 scans)

- front: D_min 14.7 cm, h_min 0.0115, 0 scans with h < 0
- rear: D_min 21.1 cm, h_min 0.0346, 0 scans with h < 0
- front_true: D_min 11.8 cm, h_min 0.0040, 0 scans with h < 0
- rear_true: D_min 20.3 cm, h_min 0.0310, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 2.1 cm and 0.3 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 1.8 cm | r +1.9 cm | 0.3 cm | r -3.0 cm |
| p2 (-1.1, +0.0) | 0.1 cm | r +1.8 cm | 0.8 cm | r -3.1 cm |
| p3 (-1.1, +1.1) | 3.2 cm | r +1.7 cm | 1.2 cm | r -3.3 cm |
| p4 (+0.0, -1.1) | 4.8 cm | r +1.8 cm | 2.7 cm | r -3.0 cm |
| p5 (+0.0, +0.0) | 3.0 cm | r +1.7 cm | 2.3 cm | r -2.2 cm |
| p6 (+0.0, +1.1) | 3.7 cm | r +2.2 cm | 3.1 cm | r -2.8 cm |
| p7 (+1.1, -1.1) | 6.4 cm | r +1.9 cm | 3.7 cm | r -2.7 cm |
| p8 (+1.1, +0.0) | 6.3 cm | r +1.6 cm | 3.9 cm | r -2.4 cm |
| p9 (+1.1, +1.1) | 6.1 cm | r +2.2 cm | 3.7 cm | r -2.2 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 14.4 kB/s | 6.04 kB/s |
| 2 | 28.8 kB/s | 12.08 kB/s |
| 4 | 57.5 kB/s | 24.16 kB/s |
| 8 | 115.0 kB/s | 48.32 kB/s |
| 16 | 230.0 kB/s | 96.64 kB/s |
