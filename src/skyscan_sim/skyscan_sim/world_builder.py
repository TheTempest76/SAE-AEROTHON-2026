"""Generate the full MuJoCo world (arena + drone) from the YAML configs.

To add a new kind of arena object, write a `_build_<type>(ctx, obj)` function below and
register it in BUILDERS. Everything in arena.yaml is passed through as a dict.
"""
import math
import os
from pathlib import Path

import cv2
import numpy as np
import yaml

from . import drone_model
from .mjcf import VISUAL, WORLD, MjcfDoc, sub

ZONE_THICKNESS = 0.002


def default_cache_dir():
    base = os.environ.get("XDG_CACHE_HOME", os.path.expanduser("~/.cache"))
    return Path(base) / "skyscan_sim"


def load_yaml(path):
    with open(path) as f:
        return yaml.safe_load(f)


def make_qr_png(data, color, quiet_zone, path, module_px=16):
    """Write a QR code PNG (dark modules in `color`, rgb 0..1). Returns module count."""
    enc = cv2.QRCodeEncoder.create()
    code = enc.encode(data)  # uint8, 0 = dark, 255 = light, includes no quiet zone
    code = np.pad(code, quiet_zone, constant_values=255)
    img = np.full(code.shape + (3,), 255, np.uint8)
    rgb = (np.array(color[:3]) * 255).astype(np.uint8)
    img[code == 0] = rgb
    img = np.kron(img, np.ones((module_px, module_px, 1), np.uint8))
    cv2.imwrite(str(path), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    return code.shape[0]


def make_aruco_png(dictionary, marker_id, quiet_cells, path, px_per_cell=32):
    """Write an ArUco marker PNG (black border included, white quiet zone around it). Returns the cells
    across the marker itself (border included), e.g. 6 for a 4X4 dictionary."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, "DICT_" + dictionary))
    n = d.markerSize + 2
    img = cv2.aruco.generateImageMarker(d, marker_id, n * px_per_cell, borderBits=1) \
        if hasattr(cv2.aruco, "generateImageMarker") else cv2.aruco.drawMarker(d, marker_id, n * px_per_cell, borderBits=1)
    img = np.pad(img, quiet_cells * px_per_cell, constant_values=255)
    cv2.imwrite(str(path), img)
    return n


class _Ctx:
    """Shared state while building: the doc, asset dir and a z-layer counter for flat zones."""

    def __init__(self, doc, asset_dir, defaults):
        self.doc = doc
        self.asset_dir = asset_dir
        self.defaults = defaults or {}
        self.layer = 0
        self.markers = []   # metadata about QR markers and zones, used by the sim / mission

    def next_z(self):
        self.layer += 1
        return ZONE_THICKNESS * (self.layer + 0.5)


def _quat_yaw(yaw_deg):
    a = math.radians(yaw_deg) / 2
    return [math.cos(a), 0, 0, math.sin(a)]


def _flat(ctx, name, center, size, rgba, yaw=0.0):
    z = ctx.next_z()
    sub(ctx.doc.worldbody, "geom", name=name, type="box", pos=[center[0], center[1], z],
        size=[size[0] / 2, size[1] / 2, ZONE_THICKNESS / 2], quat=_quat_yaw(yaw), rgba=rgba, **VISUAL)


def _build_zone(ctx, o):
    c, s, yaw = o["center"], o["size"], o.get("yaw", 0.0)
    b = o.get("border", 0.0)
    if b > 0:
        _flat(ctx, f"{o['name']}_border", c, [s[0] + 2 * b, s[1] + 2 * b], o.get("border_rgba", [1, 1, 1, 1]), yaw)
    _flat(ctx, o["name"], c, s, o["rgba"], yaw)
    if o.get("label") == "H":
        # simple helipad "H" made of three white bars
        h = min(s) * 0.5
        r = np.array([[math.cos(math.radians(yaw)), -math.sin(math.radians(yaw))],
                      [math.sin(math.radians(yaw)), math.cos(math.radians(yaw))]])
        z = ctx.next_z()
        for i, (dx, dy, sx, sy) in enumerate([(-h / 3, 0, h / 8, h), (h / 3, 0, h / 8, h), (0, 0, 2 * h / 3, h / 8)]):
            p = np.array(c[:2]) + r @ [dx, dy]
            sub(ctx.doc.worldbody, "geom", name=f"{o['name']}_H{i}", type="box", pos=[p[0], p[1], z],
                size=[sx / 2, sy / 2, ZONE_THICKNESS / 2], quat=_quat_yaw(yaw), rgba=[1, 1, 1, 1], **VISUAL)
    ctx.markers.append({"type": "zone", "name": o["name"], "center": list(c[:2]), "size": list(s), "yaw": yaw})


def _textured_square(ctx, o, png, size, kind):
    """A flat square of `size` m on the ground (or raised on a post) showing png. Returns its height."""
    a = ctx.doc.asset
    sub(a, "texture", name=f"tex_{kind}_{o['name']}", type="2d", file=str(png))
    sub(a, "material", name=f"mat_{kind}_{o['name']}", texture=f"tex_{kind}_{o['name']}", texrepeat=[1, 1],
        texuniform="false", specular=0.1, shininess=0.0)
    elev = o.get("elevation", 0.0)
    z = elev + ctx.next_z() if elev == 0 else elev
    c = o["center"]
    # A plane with a 2d texture maps the image exactly once across its extent.
    # The image is flipped vertically by MuJoCo's texture loader so we compensate with the
    # plane's orientation (verified by decoding a rendered top view in test/test_sim.py).
    sub(ctx.doc.worldbody, "geom", name=f"{kind}_{o['name']}", type="plane", pos=[c[0], c[1], z],
        size=[size / 2, size / 2, 0.1], quat=_quat_yaw(o.get("yaw", 0.0)), material=f"mat_{kind}_{o['name']}",
        **VISUAL)
    if elev > 0:  # raised marker: add a post
        sub(ctx.doc.worldbody, "geom", type="box", pos=[c[0], c[1], elev / 2 - 0.01],
            size=[0.05, 0.05, elev / 2 - 0.01], rgba=[0.3, 0.3, 0.3, 1], **WORLD)
    return elev


def _build_qr(ctx, o):
    size = o.get("size", ctx.defaults.get("qr_size", 1.5))
    png = ctx.asset_dir / f"qr_{o['name']}.png"
    make_qr_png(o["data"], o.get("color", [0, 0, 0]), ctx.defaults.get("qr_quiet_zone", 2), png)
    elev = _textured_square(ctx, o, png, size, "qr")
    ctx.markers.append({"type": "qr", "name": o["name"], "center": list(o["center"][:2]), "size": size,
                        "data": o["data"], "elevation": elev})


def _build_aruco(ctx, o):
    # size = edge of the black square (what the rules call the marker size); the white quiet zone
    # around it is added on top
    size = o.get("size", ctx.defaults.get("aruco_size", 1.0))
    dic = o.get("dictionary", ctx.defaults.get("aruco_dictionary", "4X4_50"))
    quiet = ctx.defaults.get("aruco_quiet_cells", 1)
    png = ctx.asset_dir / f"aruco_{o['name']}.png"
    n = make_aruco_png(dic, o["id"], quiet, png)
    elev = _textured_square(ctx, o, png, size * (n + 2 * quiet) / n, "aruco")
    ctx.markers.append({"type": "aruco", "name": o["name"], "center": list(o["center"][:2]), "size": size,
                        "dictionary": dic, "id": o["id"], "key": f"{dic}:{o['id']}", "elevation": elev})


def _build_box(ctx, o):
    c = o["center"]
    if len(c) == 2:
        c = [c[0], c[1], o["size"][2] / 2]
    sub(ctx.doc.worldbody, "geom", name=o["name"], type="box", pos=c, size=np.array(o["size"]) / 2,
        quat=_quat_yaw(o.get("yaw", 0.0)), rgba=o.get("rgba", [0.3, 0.3, 0.3, 1]), **WORLD)


def _build_cylinder(ctx, o):
    c = o["center"]
    if len(c) == 2:
        c = [c[0], c[1], o["height"] / 2]
    sub(ctx.doc.worldbody, "geom", name=o["name"], type="cylinder", pos=c, size=[o["radius"], o["height"] / 2],
        rgba=o.get("rgba", [0.3, 0.3, 0.3, 1]), **WORLD)


def corridor_frame(o):
    """Return (origin xy, unit 'along' vector, unit 'left' vector) of a corridor."""
    h = math.radians(o.get("heading", 0.0))
    u = np.array([math.cos(h), math.sin(h)])
    v = np.array([-u[1], u[0]])
    return np.array(o["start"][:2], float), u, v


def corridor_obstacle_boxes(o):
    """Obstacle boxes of a corridor as dicts with center (xy), along, lateral, size (along, across, height)."""
    p0, u, v = corridor_frame(o)
    w, H = o["width"], o["height"]
    out = []
    for i, ob in enumerate(o.get("obstacles", []) or []):
        d = ob["depth"]
        lat = (w / 2 - d / 2) * (1 if ob["side"] == "left" else -1)
        c = p0 + u * ob["along"] + v * lat
        out.append({"name": f"{o['name']}_obs{i + 1}", "center": c, "along": ob["along"], "lateral": lat,
                    "size": [ob.get("thickness", 0.4), d, ob.get("height", H)], "rgba": ob.get("rgba", [0, 0, 0, 1])})
    return out


def _build_corridor(ctx, o):
    p0, u, v = corridor_frame(o)
    L, w, H, t = o["length"], o["width"], o["height"], o.get("wall_thickness", 0.05)
    yaw = o.get("heading", 0.0)
    q = _quat_yaw(yaw)
    mid = p0 + u * L / 2
    if o.get("floor_rgba"):
        _flat(ctx, f"{o['name']}_floor", mid, [L, w], o["floor_rgba"], yaw)
    em = o.get("entrance_marker")
    if em:
        # cloth laid across the corridor at one mouth, `depth` m deep along the corridor
        dep = em.get("depth", 1.0)
        c = p0 + u * (dep / 2 if em.get("end", "start") == "start" else L - dep / 2)
        _flat(ctx, f"{o['name']}_entrance", c, [dep, w], em.get("rgba", [0.08, 0.20, 0.85, 1]), yaw)
        ctx.markers.append({"type": "zone", "name": f"{o['name']}_entrance", "center": c.tolist(),
                            "size": [dep, w], "yaw": yaw})
    wall_rgba = o.get("wall_rgba", [0.3, 0.3, 0.3, 0.3])
    wb = ctx.doc.worldbody
    for side, sgn in (("left", 1), ("right", -1)):
        c = mid + v * sgn * (w / 2 + t / 2)
        sub(wb, "geom", name=f"{o['name']}_wall_{side}", type="box", pos=[c[0], c[1], H / 2],
            size=[L / 2, t / 2, H / 2], quat=q, rgba=wall_rgba, **WORLD)
    if o.get("roof", True):
        sub(wb, "geom", name=f"{o['name']}_roof", type="box", pos=[mid[0], mid[1], H + t / 2],
            size=[L / 2, w / 2 + t, t / 2], quat=q, rgba=wall_rgba, **WORLD)
    arch = o.get("arch")
    if arch:
        # board hung across one mouth between the wall tops: `height` m tall, its top at the wall top
        ah, at = arch.get("height", 0.457), arch.get("thickness", 0.05)
        c = p0 + u * (at / 2 if arch.get("end", "start") == "start" else L - at / 2)
        sub(wb, "geom", name=f"{o['name']}_arch", type="box", pos=[c[0], c[1], H - ah / 2],
            size=[at / 2, w / 2 + t, ah / 2], quat=q, rgba=arch.get("rgba", [0.0, 0.70, 0.25, 1]), **WORLD)
    for ob in corridor_obstacle_boxes(o):
        sz = ob["size"]
        sub(wb, "geom", name=ob["name"], type="box", pos=[ob["center"][0], ob["center"][1], sz[2] / 2],
            size=np.array(sz) / 2, quat=q, rgba=ob["rgba"], **WORLD)
    ctx.markers.append({"type": "corridor", "name": o["name"], "start": list(p0), "heading": yaw,
                        "length": L, "width": w, "height": H})


BUILDERS = {
    "zone": _build_zone,
    "qr": _build_qr,
    "aruco": _build_aruco,
    "box": _build_box,
    "cylinder": _build_cylinder,
    "corridor": _build_corridor,
}


def build_world(drone_cfg, arena_cfg, sim_cfg, out_dir=None):
    """Build the MJCF. Returns (xml_path, info dict)."""
    out_dir = Path(out_dir or default_cache_dir())
    asset_dir = out_dir / "assets"
    asset_dir.mkdir(parents=True, exist_ok=True)

    doc = MjcfDoc("skyscan_arena")
    ph = sim_cfg["physics"]
    doc.option.attrib.update(timestep=str(ph["timestep"]), integrator="implicitfast",
                             gravity=f"0 0 {-ph['gravity']}")
    sub(doc.visual, "global", offwidth=1920, offheight=1080, azimuth=200, elevation=-25)
    sub(doc.visual, "quality", shadowsize=8192)
    sub(doc.visual, "headlight", ambient=[0.25, 0.25, 0.25], diffuse=[0.3, 0.3, 0.3], specular=[0.1, 0.1, 0.1])
    sub(doc.visual, "map", znear=0.005, zfar=500, haze=0.2)
    sub(doc.visual, "rgba", haze=[0.75, 0.82, 0.92, 1])

    g = arena_cfg.get("ground", {})
    a = doc.asset
    sub(a, "texture", name="sky", type="skybox", builtin="gradient", rgb1=[0.55, 0.72, 0.92],
        rgb2=[0.95, 0.97, 1.0], width=512, height=3072)
    sub(a, "texture", name="ground_tex", type="2d", builtin="checker", width=512, height=512,
        rgb1=g.get("rgba1", [0.8, 0.8, 0.8, 1])[:3], rgb2=g.get("rgba2", [0.75, 0.75, 0.75, 1])[:3])
    gs = g.get("size", [140, 100])
    ch = g.get("checker", 2.0)
    sub(a, "material", name="ground_mat", texture="ground_tex", texrepeat=[gs[0] / (2 * ch), gs[1] / (2 * ch)],
        texuniform="false", reflectance=0.0)

    wb = doc.worldbody
    sub(wb, "light", name="sun", directional="true", pos=[30, -20, 60], dir=[-0.3, 0.4, -1],
        diffuse=[0.55, 0.55, 0.52], specular=[0.1, 0.1, 0.1], castshadow="true")
    sub(wb, "geom", name="ground", type="plane", size=[gs[0] / 2, gs[1] / 2, 0.1], pos=[gs[0] * 0.25, 0, 0],
        material="ground_mat", friction=[1.0, 0.01, 0.001], **WORLD)
    sub(wb, "camera", name="overview", pos=[28, -38, 42], xyaxes=[1, 0, 0, 0, 0.74, 0.67], fovy=55)
    sub(wb, "camera", name="top_down", pos=[28, 0, 75], xyaxes=[1, 0, 0, 0, 1, 0], fovy=50)

    ctx = _Ctx(doc, asset_dir, arena_cfg.get("defaults"))
    for obj in arena_cfg.get("objects", []):
        if not obj.get("enabled", True):
            continue
        t = obj["type"]
        if t not in BUILDERS:
            raise ValueError(f"arena object '{obj.get('name')}': unknown type '{t}' (have {list(BUILDERS)})")
        BUILDERS[t](ctx, obj)

    sp = sim_cfg.get("spawn", {})
    names = drone_model.add_drone(doc, drone_cfg, sp.get("pos", [0, 0]), math.radians(sp.get("yaw", 0.0)))

    xml_path = out_dir / "skyscan_world.xml"
    xml_path.write_text(doc.to_string())
    return xml_path, {"markers": ctx.markers, "names": names}


def main():
    """CLI: generate the world XML (and print where it went) for inspection or `python -m mujoco.viewer`."""
    import argparse

    from .config import load_configs

    ap = argparse.ArgumentParser(description=main.__doc__)
    ap.add_argument("--config-dir", default=None, help="directory with drone.yaml / arena.yaml / sim.yaml")
    ap.add_argument("--out", default=None, help="output directory (default ~/.cache/skyscan_sim)")
    args = ap.parse_args()
    drone, arena, sim = load_configs(args.config_dir)
    path, info = build_world(drone, arena, sim, args.out)
    print(path)
    for m in info["markers"]:
        print(" ", m["type"], m["name"], m.get("center", m.get("start")))


if __name__ == "__main__":
    main()
