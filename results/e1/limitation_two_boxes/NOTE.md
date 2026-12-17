# E1 limitation run, 15 Dec 2026 (16:58-17:07), V35 on the Pi, two boxes

Run folder was deleted by mistake; these files were recovered from a copy made during the check.
Kept: laptop monitor log, tracer console, tracer answers, overlay and barrier figures (from the first analysis).
Lost: Pi monitor log and summary, Cartographer grid and pbstream, marker map, bag.

Layout: box1 at (-1.2035, -0.866), box2 at (-2.16, -0.641) (room frame); start (-0.566, -0.47), heading 180 deg.
Cartographer at 0.05 m (default), not 0.01 m.

Result: box1 and the boundary were traced; box2 was never traced.
Cause (from the V35 code, commit 460edee, and this log): a surface counts as already mapped if it is within
0.45 m of a traced contour, and the robot turns away from a mapped surface closer than 0.5 m. With box1 in the
middle of the 1.73 m wide room, the lanes beside it are about 0.77 m wide, so after box1 and the boundary were
traced the robot was turned back from both sides and could not reach box2.

Numbers from the first analysis (one run): tracer map 8.9 kB vs 53 kB for a 0.01 m grid of the same box (83 %
smaller); tracer CPU on the Pi 39 % of one core (mean); box1 centre within 1.3 cm of the tape measurement.
Barrier figure uses d_safe 0.20 m for all states; V35 uses 0.14 m while aligning and tracing, so it overstates.
