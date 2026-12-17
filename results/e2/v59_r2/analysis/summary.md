# Run e2_v59_r2

## Storage

Tracer map: saved map file cbf_map_FINAL_1797322758.json.

- tracer map: 5.9 kB JSON, 2.3 kB gzip; 302 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 157 points
  - boundary polygon: 0.3 kB, 21 points
  - boundary raw points: 1.9 kB, 115 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 1.0 kB JSON, 0.5 kB gzip
- grid over the tracer map's bounding box (28.0 m2) at 0.05 m: 11.1 kB; tracer map = 52.9 % of it (47.1 % smaller)
- grid over the tracer map's bounding box (28.0 m2) at 0.01 m: 274.0 kB; tracer map = 2.1 % of it (97.9 % smaller)
- SLAM grid 582 x 538 at 0.010 m: 305.8 kB (1 byte/cell), 3.5 kB gzip
- SLAM saved state: 4854.2 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 484 | 144191.5 kB | 304.8 kB | 1.00 s | 298.50 kB/s |
| /submap_list | slam | 1613 | 1445.2 kB | 0.9 kB | 0.30 s | 2.99 kB/s |
| /cbf_contour_map | tracer | 1 | 5.9 kB | 5.9 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 90 | 2031.6 kB | 26.0 kB | 3.00 s | 4.72 kB/s |
| /scan | sensor | 2417 | 6948.9 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 39.4 % | 44.5 % | 47.9 % | 318 MB |
| sim_pc:slam | 21.5 % | 60.5 % | 196.4 % | 181 MB |
| sim_pc:rviz | 4.6 % | 6.0 % | 9.0 % | 218 MB |
| sim_pc:tracer_v59 | 11.8 % | 16.0 % | 37.9 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 2418 scans)

- front: D_min 7.4 cm, h_min -0.0046, 2 scans with h < 0
- rear: D_min 7.8 cm, h_min -0.0039, 12 scans with h < 0
- front_true: D_min 6.0 cm, h_min -0.0064, 4 scans with h < 0
- rear_true: D_min 10.3 cm, h_min 0.0006, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 1.8 cm and 0.2 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 6.2 cm | r +1.7 cm | 1.1 cm | r -2.9 cm |
| p2 (-1.1, +0.0) | 0.1 cm | r +1.8 cm | 1.1 cm | r -2.2 cm |
| p3 (-1.1, +1.1) | 3.0 cm | r +2.0 cm | 1.5 cm | r -3.0 cm |
| p4 (+0.0, -1.1) | 5.9 cm | r +1.7 cm | 1.4 cm | r -2.9 cm |
| p5 (+0.0, +0.0) | 6.2 cm | r +2.0 cm | 1.0 cm | r -2.9 cm |
| p6 (+0.0, +1.1) | 3.2 cm | r +2.0 cm | 2.2 cm | r -2.9 cm |
| p7 (+1.1, -1.1) | 6.4 cm | r +1.7 cm | 2.3 cm | r -2.6 cm |
| p8 (+1.1, +0.0) | 6.1 cm | r +1.9 cm | 1.9 cm | r -2.8 cm |
| p9 (+1.1, +1.1) | 6.1 cm | r +1.9 cm | 3.0 cm | r -3.5 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 304.8 kB/s | 5.85 kB/s |
| 2 | 609.5 kB/s | 11.70 kB/s |
| 4 | 1219.0 kB/s | 23.40 kB/s |
| 8 | 2438.0 kB/s | 46.80 kB/s |
| 16 | 4876.1 kB/s | 93.60 kB/s |
