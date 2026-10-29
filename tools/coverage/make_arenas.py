"""Write the coverage-test layouts, derived from the current arena.yaml, into a directory.

    python3 tools/coverage/make_arenas.py <out_dir>

default_t9.yaml  the normal arena, Target A asks for T9 (not in the field) so the whole search is flown
hard_t9.yaml     red zone moved across the first lanes (8 x 10 m at (36, 8), sticking out of the
                 north edge) and T4 hidden next to it at (45, 9); also Target A -> T9
hard.yaml        the hard layout with the real target (T4), for a normal end-to-end run
"""
import sys
from pathlib import Path

import yaml

WS = Path(__file__).resolve().parents[2]
out = Path(sys.argv[1])
out.mkdir(parents=True, exist_ok=True)
for name, hard, t9 in (("default_t9", False, True), ("hard_t9", True, True), ("hard", True, False)):
    a = yaml.safe_load(open(WS / "src" / "skyscan_sim" / "config" / "arena.yaml"))
    for o in a["objects"]:
        if t9 and o.get("name") == "target_A":
            o["data"] = "SKYSCAN TARGET:T9"
        if hard and o.get("name") == "red_zone":
            o["center"], o["size"] = [36.0, 8.0], [8.0, 10.0]
        if hard and o.get("name") == "T4":
            o["center"] = [45.0, 9.0]
    yaml.safe_dump(a, open(out / f"{name}.yaml", "w"), sort_keys=False)
    print(out / f"{name}.yaml")
