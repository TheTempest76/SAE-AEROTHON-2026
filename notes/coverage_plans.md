# Search coverage: planned improvements (not implemented yet)

This is a hand-off spec. It describes two further ways to make the delivery-zone search cover the
whole zone, so a model (or a person) can implement them later without re-deriving the context.
Read it together with `notes/README.md` §3.7 and the code it points to.

> **Update 2026-10-30:** QR codes were replaced by ArUco markers and the forward corridor was
> removed. Read "QR" below as "ArUco marker", `_scan_qr` as `_scan_marker`, and the candidate
> slow-down as `MarkerTracks.undecided_recent` (`marker_slow_speed`). The search now starts from the
> zone corner nearest the drone after Target A.

## 1. Where things stand (2026-10-29)

Implemented in `src/skyscan_mission/skyscan_mission/demo_mission.py` (`_search`, `_circle_red`,
`_readable_halfwidth`) and `search.py` (`DeliveryZone`, `RedMap`):

* **Lawn-mower from the geofence corner nearest the corridor exit**, lanes parallel to that
  corner's longer edge, frame `(c0, u, n)`: point(s, t) = c0 + u·s + n·t.
* **C: lane spacing from the camera.** The readable strip = middle `search.readable_fraction` of the
  image width at the image centre, from `search.alt` and `search.camera_pitch` (needs
  `/skyscan/camera/camera_info`). Lanes are `strip × (1 - lane_overlap)` apart and the edge lanes sit
  `min(margin, strip / 2)` inside the fence. Defaults give 7 lanes, 4.1 m apart.
* **A: circle each red zone once.** Red is detected by `zone_detector` and accumulated in `RedMap`, a
  0.2 m occupancy grid; `RedMap.inflated(extra)` is it dilated by `red_zone.buffer + extra`. The first
  time a lane runs into a red zone (it stops `lookahead` short, or its planned end is next to it), the
  drone flies the outline at `buffer + ring_offset` (`RedMap.ring`) facing the way it goes. That maps
  the whole zone and covers the strip beside it. Where the ring would come within
  `ring_fence_margin` of the geofence it turns back and goes round the other way. The lane pieces
  beyond the red zone are queued (`behind`) and swept after a full lane has passed it.
* Cruise 4 m/s, slowing to `marker_slow_speed` while a marker in view is not decided yet (fewer than
  `markers.confirm` agreeing sightings).

Measured with `tools/coverage` (stand-in autopilot, whole pattern flown; % of the zone outside the
red zone never in the readable part of the image):

| Layout | Readable 0.5 | Readable 0.4 | Time at search alt |
|---|---|---|---|
| default, before A+C | 13.5 % | 26 % | 81 s |
| default, A+C | 0.6 % | 4.9 % | 178 s |
| hard, before A+C | 15.5 % | 30 % | 83 s |
| hard, A+C | 4.5 % | 8.7 % | 171 s |

What is still missed with A+C: thin strips along the geofence edges when the real readable width is
smaller than configured, corners next to a red zone that touches the fence, and anything lost to
wind / stops. A+C also discovers the red zone only when a lane reaches it, which costs a
stop-and-reverse and a full ring per zone.

## 2. Rules for whoever implements this

* `skyscan_mission` runs on the Jetson: no MuJoCo imports, no ground truth from `/skyscan/sim/arena`
  in new code (the corridor obstacle layout is the only existing exception, marked TODO).
* Keep the existing safety behaviour: never plan or fly into `RedMap.inflated()`, keep the
  `_fly` red lookahead and back-off active on every leg (a red zone can still be missed by a survey),
  stay inside `DeliveryZone`.
* Put the geometry in `search.py` (pure numpy/OpenCV, unit-testable), the flying in `demo_mission.py`,
  every number in `config/mission.yaml` with a comment.
* Test in the sim on an isolated ROS domain (`tools/coverage/run_search.sh` does this) and kill every
  process you start; the user often has their own sim running on the default domain.
* Acceptance: run `tools/coverage/make_arenas.py` and `run_search.sh` on `default_t9`, `hard_t9`,
  and the normal `arena.yaml`. Required: 0 red-zone and 0 collision events, delivery within 0.1 m on
  the normal arena, and missed area at readable 0.4 below the A+C numbers above. Report search time.
* Update `notes/README.md` §3.7, `mission.yaml` comments and this file.

## 3. Plan "B + C": map the red zones first, then plan a complete pattern

Idea: before mowing, look at the whole zone from higher up so every red zone is known, then split
the free area into cells and mow each cell with full-length lanes (C spacing). No surprises, no
stop/reverse, no ring, and lanes beside a red zone run its full length, so nothing beside it is
missed.

### 3.1 Survey

1. After reading Target A, climb to `survey.alt` (start with 12 m; check the competition's
   altitude limit) with the camera at `survey.camera_pitch` (-90 is simplest).
2. Fly a few survey points chosen so the image footprints cover the zone. Compute the ground footprint
   at that height from camera_info (width = 2·alt·tan(hfov/2), height likewise). At 12 m a 1280×720,
   54.6° vfov camera sees about 22 × 12 m, so a 40 × 30 m zone needs about 2 × 3 points. Pick them on
   a grid in the lane frame, nearest-first from the current position.
3. At each point hover `survey.dwell` s (about 1 s) so `zone_detector` reports red; `_update_red()`
   fills `RedMap` as now. Red outlines are projected through the camera pose, so the survey works with
   the gimbal or a fixed GoPro.
4. `zone_detector.min_area_m2` (0.4) and the opening kernel are tuned for 6 m. At 12 m one pixel is
   about 2× larger: check that red is still found, and lower `open_px` if needed. The red zone's white
   border must not merge with the red.
5. Optional: 4X4 markers of 0.5 m or more still read from 12 m (`tools/aruco_bench`), so the survey
   itself may find the target. Store every marker seen as a hint for 3.4.

### 3.2 Cells: boustrophedon cell decomposition (BCD)

Input: the geofence polygon inset by the C margin, and the red regions (`RedMap.inflated()`
components, each reduced to a polygon with `cv2.findContours` + `approxPolyDP`, eps ≈ 0.3 m). Work in
the lane frame (s along lanes, t across).

1. Sweep a line of constant s across the zone. The free space is the inset polygon minus the red
   polygons. A *critical point* is an s where the number of free intervals on the sweep line changes,
   which is where a red polygon starts or ends in s.
2. Between consecutive critical s values, each free interval traces out one cell, a trapezoid-like
   region bounded by the fence and/or red edges. A practical implementation: rasterise the free mask
   on the RedMap grid in the lane frame (rotate with `cv2.warpAffine`, or sample points), take
   columns at 0.2 m steps in s, compute the free t-intervals per column, and start a new cell
   whenever the interval count changes or an interval stops overlapping its predecessor.
3. Each cell gets lanes along s at the C spacing in t, starting from the cell edge nearest where the
   drone will enter. Lanes in a cell run its full s-extent at that t, clipped to the cell.
4. Order the cells: build a graph of adjacent cells (they share a sweep-line boundary) and visit them
   depth-first from the cell containing the start corner, or solve a small TSP on cell entry/exit
   points (≤ 10 cells, brute force or nearest-neighbour + 2-opt). Between cells use `_transit`, which
   already routes round red.
5. Fly each lane with the existing `_fly(..., self._scan_marker)` so marker matching, slow-down and the red
   lookahead keep working. If `_fly` returns "red" (a zone the survey missed), add it to the map,
   recompute the cells for the unflown part and continue. That is A's behaviour as a fallback.

Unit-test the decomposition in `search.py` with synthetic red rectangles: a central zone, one
touching the fence, and two zones. Assert the cells cover the free inset area exactly (pixel count)
and do not overlap.

### 3.3 Config to add

```yaml
survey:
  enabled: true
  alt: 12.0
  camera_pitch: -90.0
  dwell: 1.0            # s per survey point
  overlap: 0.15         # between survey footprints
search:
  planner: bcd          # bcd | mower (current A+C behaviour)
```

### 3.4 Expected effect and risks

* The default and hard layouts should drop to the strip-width limit (≈0 % at readable 0.5, edge
  strips only at 0.4). The search gets shorter than A+C: no ring, no backtracking. Survey ≈ 20–30 s.
* Risks: altitude limit at the event; red detection at 12 m in sunlight; a red zone hidden from the
  survey (keep the lookahead); EKF height error at 12 m shifts the projected outlines, so keep
  `red_zone.buffer` ≥ 1.5 m.

## 4. Plan "D": fill the holes from what the camera actually saw

Idea: keep a coverage grid from the real camera footprint while flying. After the planned pattern
(any planner), find the patches never seen and fly short extra passes over them. This catches
everything the plan cannot know about: the real readable width, wind drift, stops, lanes cut short.

### 4.1 Coverage grid (online)

* New class `CoverageMap` in `search.py`: same extent and resolution as `RedMap` (0.2–0.25 m), a
  `uint8` grid of cells seen.
* The mission subscribes to `/skyscan/camera/pose` (already published by the sim; on the drone the
  camera-pose node) and `camera_info`. At about 5 Hz, while at search altitude, mark as seen every
  cell whose centre projects inside the middle `search.readable_fraction` of the image (both axes)
  and is within `coverage.max_range` (14 m). `tools/coverage/analyse.py` has exactly this test in
  numpy: move it into `CoverageMap.mark(cam_pos, cam_R, K, w, h)`. Restrict to a window around the
  drone so it stays cheap; profile on the Jetson (5 Hz must cost under 5 % CPU).
* Cells inside `RedMap.inflated()` or outside `zone.inset(0)` don't need covering.

### 4.2 Hole filling (after the pattern)

1. holes = zone cells, not red-buffered, not seen. Open the mask by about 0.5 m to drop slivers, then
   `cv2.connectedComponentsWithStats`. Ignore holes smaller than `coverage.min_hole_m2` (1 m², about
   a marker's area).
2. For each hole, take its minimum-area rectangle (`cv2.minAreaRect`) and plan passes along the
   rectangle's long axis, spaced at the C spacing, clipped to the hole plus half a strip either side.
   A hole narrower than one strip gets a single pass along its centre line.
3. Order the holes nearest-first, or by a small TSP, from the current position. Fly with
   `_transit` + `_fly(..., self._scan_marker)` so marker matching and red avoidance stay on.
4. After each pass, re-mark coverage and re-check the hole. Give up on a hole after 2 attempts (for
   example, it is unreachable behind red at the fence) and log it with its area and position.
5. Respect the search timeout. If time runs short, fill the largest holes first.

### 4.3 Config to add

```yaml
coverage:
  enabled: true
  max_range: 14.0
  min_hole_m2: 1.0
  max_passes: 20
```

### 4.4 Expected effect

D sits on top of A+C or B+C, and its result depends on `readable_fraction` being set from a real
measurement (hover and pass over a printed marker at 6 m and 4 m/s with the GoPro). With the value
right, the missed area at that fraction should go to about 0. It costs extra transit at the end
(estimate 10–40 s on the test layouts). Also publish the coverage grid (an occupancy image on a
`/skyscan/search/coverage` topic) so the bench console or RViz can show it live.

## 5. Suggested order

1. Measure `readable_fraction` on the real GoPro, which affects every option.
2. D on top of the current A+C: smallest change, and it catches real-world losses.
3. B (survey + BCD) if the altitude rules allow it, with `planner: mower` kept as the fallback.
