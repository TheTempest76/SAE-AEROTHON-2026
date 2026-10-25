"""Tiny helpers for writing MJCF with xml.etree."""
import xml.etree.ElementTree as ET

import numpy as np

# Collision bit masks. Two geoms collide if (ct1 & ca2) or (ct2 & ca1).
#   world solids  ct=1 ca=1  -> collide with everything that has ca bit 1
#   drone         ct=2 ca=1  -> hits world, never itself or the payload
#   payload       ct=4 ca=1  -> hits world, never the drone
#   visual only   ct=0 ca=0
WORLD = dict(contype="1", conaffinity="1")
DRONE = dict(contype="2", conaffinity="1")
PAYLOAD = dict(contype="4", conaffinity="1")
VISUAL = dict(contype="0", conaffinity="0")


def fmt(v):
    """Format a scalar or vector for an MJCF attribute."""
    return " ".join(f"{float(x):.6g}" for x in np.atleast_1d(v))


def sub(parent, tag, **attrs):
    """ET.SubElement that formats numbers / vectors and skips None."""
    clean = {}
    for k, v in attrs.items():
        if v is None:
            continue
        if isinstance(v, str):
            clean[k] = v
        else:
            clean[k] = fmt(v)
    return ET.SubElement(parent, tag, clean)


class MjcfDoc:
    """An MJCF document with the standard top-level sections pre-created."""

    def __init__(self, model_name):
        self.root = ET.Element("mujoco", model=model_name)
        self.compiler = sub(self.root, "compiler", angle="radian", autolimits="true")
        self.option = sub(self.root, "option")
        self.visual = sub(self.root, "visual")
        self.default = sub(self.root, "default")
        self.asset = sub(self.root, "asset")
        self.worldbody = sub(self.root, "worldbody")
        self.tendon = sub(self.root, "tendon")
        self.equality = sub(self.root, "equality")
        self.actuator = sub(self.root, "actuator")
        self.sensor = sub(self.root, "sensor")

    def to_string(self):
        # Drop empty sections so the XML stays readable.
        for child in list(self.root):
            if len(child) == 0 and not child.attrib:
                self.root.remove(child)
        ET.indent(self.root, space="  ")
        return ET.tostring(self.root, encoding="unicode")
