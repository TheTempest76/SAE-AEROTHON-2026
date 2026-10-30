# aruco_bench: choosing the ArUco dictionary, marker size and detector settings

`bench.py` renders ArUco markers the way the drone's camera sees them from altitude: perspective from
the flying height and tilt, random yaw and position, motion blur at the ground speed, lens blur, noise
and JPEG. It runs them through the same detector as `marker_detector` (`skyscan_mission/aruco.py`) and
counts, for each dictionary × marker size × height:

* **read %**: the right pattern was read;
* **WRONG**: a *different valid* pattern was read. This is the failure that matters, because it is
  what would send the payload to the wrong marker.

```bash
python3 tools/aruco_bench/bench.py                                   # sim camera, -75 deg, 4 m/s
python3 tools/aruco_bench/bench.py --camera gopro --pitch -90        # real drone: fixed camera straight down
python3 tools/aruco_bench/bench.py --dicts 4X4_50 --sizes 0.4 --alts 6 8 10 12 --trials 200
```

`--help` lists every option: camera, tilt, speed, exposure, error-correction values, size filter,
number of ids and trials. A run takes about a minute.

## Results so far (2026-10-30, synthetic, 30 trials per cell, 4 m/s, 4 ms exposure)

**Real-drone camera** (`--camera gopro --pitch -90`, 1920×1080, ~118° wide, error_correction 0):

| dictionary | size | 5 m | 6 m | 8 m | 10 m | 12 m | 15 m | wrong |
|---|---|---|---|---|---|---|---|---|
| 4X4_50 | 0.3 m | 100 | 100 | 100 | 97 | 90 | 23 | 0 |
| 4X4_50 | 0.5 m | 100 | 100 | 100 | 100 | 100 | 100 | 0 |
| 5X5_50 | 0.3 m | 100 | 100 | 90 | 73 | 17 | 7 | 0 |
| 6X6_50 | 0.3 m | 100 | 93 | 67 | 23 | 0 | 0 | 0 |
| 6X6_50 | 0.5 m | 100 | 100 | 100 | 100 | 93 | 57 | 0 |
| APRILTAG_36h11 | 0.3 m | 100 | 87 | 70 | 30 | 3 | 0 | 0 |
| APRILTAG_36h11 | 0.5 m | 100 | 100 | 97 | 100 | 90 | 47 | 0 |

All of them read 100 % at every height with 1.0 m markers.

**Sim camera** (default run, −75° tilt): the same ranking. **ARUCO_ORIGINAL** was the only dictionary
with wrong reads (1 at 0.3 m, 6 at 1.0 m). Its codes are too close to each other, so never use it.
Raising error_correction to the OpenCV default 0.6 read slightly farther but bought nothing at
search height.

## What to pick

1. **Fewest cells.** A 4X4 marker has 6 × 6 cells (border included), so each cell is bigger in the
   image than with 5X5 / 6X6 / AprilTag 36h11 (8 × 8 / 10 × 10). That makes it the one to use from altitude.
2. **Small dictionary.** `4X4_50` rather than `4X4_1000`: fewer codes means the codes differ in more
   bits, so a misread lands on an invalid pattern instead of on another marker.
3. **error_correction 0.0** (marker_detector default): only a perfect bit pattern counts, so a marker
   read badly is dropped rather than corrected into a wrong id. The mission then looks again.
4. **valid_ids**: list the ids actually used on the field (`marker_detector` parameter), so
   nothing else can match.
5. **min_px_per_cell 3** (default): with fewer pixels per cell, reads are not trusted.
6. The **mission** adds the rest: a place counts only after 3 agreeing sightings with 80 %
   agreement (`mission.yaml → markers`), and the pattern is checked again at the 5 m drop height.

If the organisers' markers come from another dictionary, set it in `marker_detector`'s
`dictionaries` parameter (a list is allowed) and re-run this benchmark for their size.

## Limits

The images are synthetic: even light, no glare, no shadows, no rolling shutter, no wind tilt, and an
assumed GoPro FOV. Treat the heights as optimistic. Confirm on the real camera with phase
`p3_marker_read` with `expect_key` set (it gates `wrong_read_rate`), raising `alt` towards the search height.
