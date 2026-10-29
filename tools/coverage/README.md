# Search coverage tools

Measure how much of the delivery zone the camera actually saw during the search, in a form
that can be compared between search algorithms (see `notes/coverage_plans.md`).

```bash
python3 tools/coverage/make_arenas.py /tmp/cov                 # test layouts from the current arena.yaml
tools/coverage/run_search.sh /tmp/cov/default /tmp/cov/default_t9.yaml 0.5
tools/coverage/run_search.sh /tmp/cov/hard    /tmp/cov/hard_t9.yaml    0.5
```

`run_search.sh` flies the demo mission with the stand-in autopilot on ROS domain 73 (override with
`ROS_DOMAIN_ID_TEST`), so it does not disturb a sim running on the default domain. It records the
camera pose, stops everything it started, prints the mission log, the red-zone / collision event
count and the coverage line, and writes `coverage.png`. The `_t9` layouts ask for a code that is not
in the field, so the whole pattern is flown.

The last argument is the readable fraction of the image width (as `search.readable_fraction` in
mission.yaml). Report results at 0.5 and at 0.4: 0.4 is roughly a GoPro with motion blur at 4 m/s.

`record.py` + `analyse.py` also work on the real drone or a bag replay: record while flying, then
`python3 tools/coverage/analyse.py run.jsonl arena.yaml out.png 0.5` with the field and red zone
measured into an arena file.
