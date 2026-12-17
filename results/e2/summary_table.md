Runs: v59_r1, v59_r2, v59_r3

| metric | unit | median | min - max | n | per run |
|---|---|---|---|---|---|
| tracer map, JSON | kB | 6.2 | 5.9 - 6.3 | 3 | 6.3 5.9 6.2 |
| tracer map, gzip | kB | 2.4 | 2.3 - 2.5 | 3 | 2.5 2.3 2.4 |
| tracer primitives + outline | kB | 1.0 | 1.0 - 1.1 | 3 | 1.0 1.0 1.1 |
| tracer primitives + outline, gzip | kB | 0.5 | 0.5 - 0.5 | 3 | 0.5 0.5 0.5 |
| tracer map points K |  | 320 | 302 - 331 | 3 | 331 302 320 |
| tracer objects |  | 9 | 9 - 9 | 3 | 9 9 9 |
| grid over same box, 0.01 m | kB | 276.6 | 274.0 - 276.6 | 3 | 276.6 274.0 276.6 |
| reduction vs 0.01 m box grid | % | 97.8 | 97.7 - 97.9 | 3 | 97.7 97.9 97.8 |
| reduction vs 0.05 m box grid | % | 44.8 | 43.3 - 47.1 | 3 | 43.3 47.1 44.8 |
| SLAM grid (1 B/cell) | kB | 304.7 | 304.6 - 305.8 | 3 | 304.6 305.8 304.7 |
| SLAM grid, gzip | kB | 3.5 | 3.5 - 3.6 | 3 | 3.5 3.5 3.6 |
| SLAM saved state | kB | 3787.5 | 3222.3 - 4854.2 | 3 | 3787.5 4854.2 3222.3 |
| SLAM map traffic, total | kB | 114353.2 | 104450.5 - 144191.5 | 3 | 114353.2 144191.5 104450.5 |
| SLAM map traffic, rate | kB/s | 298.5 | 298.4 - 300.1 | 3 | 300.1 298.5 298.4 |
| tracer map traffic, total | kB | 6.2 | 5.9 - 6.3 | 3 | 6.3 5.9 6.2 |
| odometry drift seen by SLAM | cm | 2.0 | 1.8 - 2.4 | 3 | 2.0 1.8 2.4 |
| CPU mean, gazebo (Adi) | % core | 39.4 | 39.1 - 39.7 | 3 | 39.1 39.4 39.7 |
| CPU mean, slam (Adi) | % core | 17.5 | 15.7 - 21.5 | 3 | 17.5 21.5 15.7 |
| CPU mean, rviz (Adi) | % core | 4.8 | 4.6 - 4.8 | 3 | 4.8 4.6 4.8 |
| CPU mean, tracer_v59 (Adi) | % core | 11.3 | 10.6 - 11.8 | 3 | 11.3 11.8 10.6 |
| D_min, front point | cm | 8.2 | 7.4 - 19.4 | 3 | 8.2 7.4 19.4 |
| scans with h < 0, front |  | 2 | 0 - 2 | 3 | 2 2 0 |
| D_min, rear point | cm | 7.8 | 5.9 - 11.6 | 3 | 5.9 7.8 11.6 |
| scans with h < 0, rear |  | 4 | 0 - 12 | 3 | 4 12 0 |
| D_min, front_true point | cm | 6.8 | 6.0 - 20.2 | 3 | 6.8 6.0 20.2 |
| scans with h < 0, front_true |  | 4 | 0 - 4 | 3 | 4 4 0 |
| D_min, rear_true point | cm | 10.3 | 7.9 - 13.6 | 3 | 7.9 10.3 13.6 |
| scans with h < 0, rear_true |  | 0 | 0 - 3 | 3 | 3 0 0 |
| p1 (-1.1, -1.1) centre error, tracer | cm | 5.8 | 5.1 - 6.2 | 3 | 5.8 6.2 5.1 |
| p1 (-1.1, -1.1) centre error, slam | cm | 1.5 | 1.1 - 2.6 | 3 | 2.6 1.1 1.5 |
| p2 (-1.1, +0.0) centre error, tracer | cm | 0.3 | 0.1 - 0.4 | 3 | 0.4 0.1 0.3 |
| p2 (-1.1, +0.0) centre error, slam | cm | 1.1 | 0.3 - 1.4 | 3 | 1.4 1.1 0.3 |
| p3 (-1.1, +1.1) centre error, tracer | cm | 3.1 | 3.0 - 3.4 | 3 | 3.4 3.0 3.1 |
| p3 (-1.1, +1.1) centre error, slam | cm | 1.5 | 1.1 - 2.2 | 3 | 2.2 1.5 1.1 |
| p4 (+0.0, -1.1) centre error, tracer | cm | 3.8 | 3.3 - 5.9 | 3 | 3.8 5.9 3.3 |
| p4 (+0.0, -1.1) centre error, slam | cm | 3.0 | 1.4 - 3.1 | 3 | 3.1 1.4 3.0 |
| p5 (+0.0, +0.0) centre error, tracer | cm | 6.2 | 3.9 - 6.2 | 3 | 3.9 6.2 6.2 |
| p5 (+0.0, +0.0) centre error, slam | cm | 1.6 | 1.0 - 2.2 | 3 | 2.2 1.0 1.6 |
| p6 (+0.0, +1.1) centre error, tracer | cm | 3.3 | 3.2 - 4.1 | 3 | 3.3 3.2 4.1 |
| p6 (+0.0, +1.1) centre error, slam | cm | 2.2 | 1.9 - 2.7 | 3 | 2.7 2.2 1.9 |
| p7 (+1.1, -1.1) centre error, tracer | cm | 3.9 | 3.4 - 6.4 | 3 | 3.9 6.4 3.4 |
| p7 (+1.1, -1.1) centre error, slam | cm | 4.1 | 2.3 - 4.1 | 3 | 4.1 2.3 4.1 |
| p8 (+1.1, +0.0) centre error, tracer | cm | 6.1 | 4.0 - 6.1 | 3 | 4.0 6.1 6.1 |
| p8 (+1.1, +0.0) centre error, slam | cm | 3.4 | 1.9 - 3.7 | 3 | 3.7 1.9 3.4 |
| p9 (+1.1, +1.1) centre error, tracer | cm | 6.1 | 5.7 - 6.3 | 3 | 6.3 6.1 5.7 |
| p9 (+1.1, +1.1) centre error, slam | cm | 3.1 | 3.0 - 3.9 | 3 | 3.9 3.0 3.1 |
