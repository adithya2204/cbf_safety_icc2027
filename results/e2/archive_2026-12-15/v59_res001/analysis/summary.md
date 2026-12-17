# Run e2_v59_run01

## Storage

Tracer map: saved map file cbf_map_FINAL_1797280751.json.

- tracer map: 7.2 kB JSON, 2.8 kB gzip; 383 points (K), 9 objects
  - primitives (centroid, radius): 0.6 kB, 9 points
  - object contours: 2.6 kB, 155 points
  - boundary polygon: 0.2 kB, 15 points
  - boundary raw points: 3.4 kB, 204 points
- object-level map only (primitives (centroid, radius) + boundary polygon): 0.9 kB JSON, 0.4 kB gzip
- grid over the tracer map's bounding box (28.8 m2) at 0.05 m: 11.4 kB; tracer map = 63.2 % of it (36.8 % smaller)
- grid over the tracer map's bounding box (28.8 m2) at 0.01 m: 281.5 kB; tracer map = 2.6 % of it (97.4 % smaller)
- SLAM grid 584 x 541 at 0.010 m: 308.5 kB (1 byte/cell), 3.5 kB gzip
- SLAM saved state: 3341.7 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 413 | 116117.9 kB | 305.9 kB | 1.00 s | 281.81 kB/s |
| /submap_list | slam | 1373 | 705.1 kB | 0.4 kB | 0.30 s | 1.71 kB/s |
| /cbf_contour_map | tracer | 1 | 7.2 kB | 7.2 kB | 0.00 s | 0.00 kB/s |
| /cbf_map_markers | tracer | 38 | 664.0 kB | 19.0 kB | 3.00 s | 2.39 kB/s |
| /scan | sensor | 2049 | 5890.9 kB | 2.9 kB | 0.20 s | 14.36 kB/s |

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| sim_pc:gazebo | 40.4 % | 47.1 % | 51.9 % | 319 MB |
| sim_pc:slam | 13.9 % | 23.1 % | 117.3 % | 131 MB |
| sim_pc:rviz | 4.7 % | 6.0 % | 9.0 % | 218 MB |
| sim_pc:tracer_v59 | 10.6 % | 14.0 % | 16.0 % | 104 MB |

## Barrier from the scan (d_safe = 0.10 m, 2049 scans)

- front: D_min 21.8 cm, h_min 0.0373, 0 scans with h < 0
- rear: D_min 22.4 cm, h_min 0.0404, 0 scans with h < 0
- front_true: D_min 22.5 cm, h_min 0.0405, 0 scans with h < 0
- rear_true: D_min 21.9 cm, h_min 0.0380, 0 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 2.5 cm and 0.3 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| p1 (-1.1, -1.1) | 5.9 cm | r +1.7 cm | 1.3 cm | r -2.6 cm |
| p2 (-1.1, +0.0) | 0.2 cm | r +1.9 cm | 1.0 cm | r -3.3 cm |
| p3 (-1.1, +1.1) | 0.1 cm | r +1.7 cm | 2.3 cm | r -3.4 cm |
| p4 (+0.0, -1.1) | 9.3 cm | r +1.8 cm | 2.8 cm | r -2.2 cm |
| p5 (+0.0, +0.0) | 3.2 cm | r +1.6 cm | 2.9 cm | r -3.0 cm |
| p6 (+0.0, +1.1) | 3.4 cm | r +1.7 cm | 2.6 cm | r -2.7 cm |
| p7 (+1.1, -1.1) | 9.0 cm | r +1.9 cm | 4.0 cm | r -2.7 cm |
| p8 (+1.1, +0.0) | 5.7 cm | r +1.6 cm | 4.0 cm | r -3.1 cm |
| p9 (+1.1, +1.1) | 6.0 cm | r +1.7 cm | 3.7 cm | r -3.1 cm |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 305.9 kB/s | 7.20 kB/s |
| 2 | 611.8 kB/s | 14.40 kB/s |
| 4 | 1223.6 kB/s | 28.79 kB/s |
| 8 | 2447.1 kB/s | 57.58 kB/s |
| 16 | 4894.2 kB/s | 115.16 kB/s |
