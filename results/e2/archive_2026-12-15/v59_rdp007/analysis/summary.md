# Run e2_v59_rdp007

## Storage

Tracer map: saved map file cbf_map_FINAL_1797286787.json.

- tracer map: 6.8 kB JSON, 2.7 kB gzip; 359 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 156 points
  - boundary polygon: 0.3 kB, 21 points
  - boundary raw points: 2.9 kB, 173 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 1.0 kB JSON, 0.5 kB gzip
- grid over the tracer map's bounding box (28.2 m2) at 0.05 m: 11.1 kB; tracer map = 61.6 % of it (38.4 % smaller)
- grid over the tracer map's bounding box (28.2 m2) at 0.01 m: 276.1 kB; tracer map = 2.5 % of it (97.5 % smaller)
- SLAM grid 581 x 536 at 0.010 m: 304.1 kB (1 byte/cell), 3.5 kB gzip
- SLAM saved state: 3231.3 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 371 | 107443.9 kB | 304.2 kB | 1.00 s | 290.36 kB/s |
| /submap_list | slam | 1234 | 732.2 kB | 0.6 kB | 0.30 s | 1.98 kB/s |
| /cbf_contour_map | tracer | 1 | 6.8 kB | 6.8 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 41 | 718.2 kB | 19.8 kB | 3.00 s | 2.54 kB/s |
| /scan | sensor | 1860 | 5347.5 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 40.3 % | 46.0 % | 51.9 % | 319 MB |
| sim_pc:slam | 15.1 % | 27.2 % | 124.8 % | 135 MB |
| sim_pc:rviz | 4.8 % | 7.0 % | 9.9 % | 216 MB |
| sim_pc:tracer_v59 | 10.8 % | 14.8 % | 17.1 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 1861 scans)

- front: D_min 13.7 cm, h_min 0.0087, 0 scans with h < 0
- rear: D_min 22.2 cm, h_min 0.0391, 0 scans with h < 0
- front_true: D_min 10.9 cm, h_min 0.0019, 0 scans with h < 0
- rear_true: D_min 21.8 cm, h_min 0.0375, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 2.5 cm and 0.3 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 1.4 cm | r +1.7 cm | 1.2 cm | r -2.8 cm |
| p2 (-1.1, +0.0) | 0.2 cm | r +1.9 cm | 0.7 cm | r -3.1 cm |
| p3 (-1.1, +1.1) | 0.2 cm | r +1.9 cm | 2.0 cm | r -3.4 cm |
| p4 (+0.0, -1.1) | 4.7 cm | r +2.0 cm | 2.6 cm | r -2.5 cm |
| p5 (+0.0, +0.0) | 0.2 cm | r +1.9 cm | 2.4 cm | r -3.0 cm |
| p6 (+0.0, +1.1) | 0.2 cm | r +2.0 cm | 2.1 cm | r -3.0 cm |
| p7 (+1.1, -1.1) | 4.6 cm | r +1.6 cm | 3.4 cm | r -2.9 cm |
| p8 (+1.1, +0.0) | 3.8 cm | r +1.8 cm | 3.2 cm | r -2.9 cm |
| p9 (+1.1, +1.1) | 3.6 cm | r +1.6 cm | 3.0 cm | r -3.3 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 304.2 kB/s | 6.82 kB/s |
| 2 | 608.5 kB/s | 13.64 kB/s |
| 4 | 1217.0 kB/s | 27.28 kB/s |
| 8 | 2434.0 kB/s | 54.57 kB/s |
| 16 | 4868.0 kB/s | 109.14 kB/s |
