# E1 failed run, 15 Dec 2026 (17:44), V35 on the Pi, one box

First attempt at E1 run 1. Cartographer's map lost track during the run (visible in the screen
recording), so the SLAM comparison of this run is not usable. Kept as a failed run and not used
in the reported numbers; `run01/` is the repeat.

Cause not established. Cartographer runs on the laptop and receives the scans over Wi-Fi; the
Pi's Wi-Fi interface sent about 440 kB/s in these runs. The failure also happened with the
default 0.05 m grid, so the 0.01 m grid is not the cause.
