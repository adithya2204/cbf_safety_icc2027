# Run e1_run01

## Storage

Tracer map: rebuilt from the last marker message (last_cbf_map_markers.json), points rounded to 4 decimals as in the V57/V58 JSON.

- tracer map: 10.8 kB JSON, 3.7 kB gzip; 666 points (K), 1 objects
  - object traces: 1.2 kB, 73 points
  - boundary traces: 9.6 kB, 593 points
- grid over the tracer map's bounding box (5.4 m2) at 0.05 m: 2.1 kB; tracer map = 505.0 % of it (-405.0 % smaller)
- grid over the tracer map's bounding box (5.4 m2) at 0.01 m: 52.8 kB; tracer map = 20.5 % of it (79.5 % smaller)
- SLAM grid 132 x 120 at 0.050 m: 15.5 kB (1 byte/cell), 0.7 kB gzip
- SLAM saved state: 961.1 kB (cartographer.pbstream)

## Map traffic (serialized message bytes)

| topic | role | msgs | total | per msg (median) | interval (median) | mean rate |
|---|---|---|---|---|---|---|
| /map | slam | 250 | 2587.9 kB | 13.7 kB | 1.00 s | 10.35 kB/s |
| /submap_list | slam | 799 | 274.0 kB | 0.4 kB | 0.30 s | 1.09 kB/s |
| /cbf_map_markers | tracer | 2 | 18.5 kB | 9.2 kB | 114.92 s | 0.16 kB/s |
| /scan | sensor | 1183 | 3401.1 kB | 2.9 kB | 0.20 s | 13.63 kB/s |

Whole network interface (everything, not only maps):
- pi:wlan0: sent 436.0 kB/s, received 150.6 kB/s over 292 s

## Compute (100 % = one core)

| machine:process | CPU mean | CPU p95 | CPU max | RSS max |
|---|---|---|---|---|
| laptop:slam | 11.4 % | 16.1 % | 29.1 % | 87 MB |
| laptop:rviz | 9.6 % | 13.0 % | 18.0 % | 201 MB |
| pi:tb3_bringup | 31.2 % | 55.4 % | 71.3 % | 52 MB |
| pi:lidar_driver | 3.1 % | 5.0 % | 16.9 % | 21 MB |
| pi:bag_record | 27.1 % | 31.7 % | 91.9 % | 64 MB |
| pi:tracer_v35 | 38.8 % | 55.8 % | 101.2 % | 84 MB |

## Barrier from the scan (d_safe = 0.20 m, 1187 scans)

- front: D_min 8.0 cm, h_min -0.0337, 262 scans with h < 0
- rear: D_min 2.2 cm, h_min -0.0395, 343 scans with h < 0
- front_true: D_min 4.2 cm, h_min -0.0382, 282 scans with h < 0
- rear_true: D_min 6.6 cm, h_min -0.0356, 319 scans with h < 0

Computed offline from /scan with the configured d_safe; the node itself changes d_safe by state, so this is a check, not the node's own value.

SLAM's map->odom correction changed by 225.6 cm and 61.9 deg over the run (odometry drift as SLAM sees it).

## Objects against ground truth (centre error; size error)

Grid sizes are measured between occupied cell centres, so they are quantised by the cell size.

| object | tracer centre | tracer size | SLAM grid centre | SLAM grid size |
|---|---|---|---|---|
| box1 | 0.6 cm | +14.3 / +14.6 cm | not found | - |

## N robots

Arithmetic, not measured: from one measured robot, assuming each of N robots sends its whole map once per SLAM publish period.

| robots | SLAM grids | tracer maps |
|---|---|---|
| 1 | 13.7 kB/s | 10.83 kB/s |
| 2 | 27.4 kB/s | 21.66 kB/s |
| 4 | 54.8 kB/s | 43.32 kB/s |
| 8 | 109.5 kB/s | 86.63 kB/s |
| 16 | 219.1 kB/s | 173.27 kB/s |
