"""Small MJCF building blocks shared by the dual-body robot and its forklift."""

import xml.etree.ElementTree as ET

from .scene import values

SOLID = "7"  # collides with bare arm links (bit 1) and both sides' armor (bits 2 and 4)


def _geom(parent, kind, pos, size, **attrs):
    attrs = {
        key: value if isinstance(value, str) else values(value) for key, value in attrs.items()
    }
    attrs = {"conaffinity": SOLID, **attrs}
    return ET.SubElement(parent, "geom", type=kind, pos=values(pos), size=values(size), **attrs)


def _plate(asset, parent, name, sections, **attrs):
    """A convex armor block through (z, half depth, half width, x centre, chamfer) sections."""
    if asset.find(f"mesh[@name='{name}']") is None:
        points = []
        for z, dx, dy, cx, cut in sections:
            for sx in (-1, 1):
                for sy in (-1, 1):
                    points += [cx + sx * dx, sy * (dy - cut), z, cx + sx * (dx - cut), sy * dy, z]
        ET.SubElement(asset, "mesh", name=name, vertex=values(points))
    attrs = {"conaffinity": SOLID, **attrs}
    return ET.SubElement(parent, "geom", type="mesh", mesh=name, **attrs)


def _visual(parent, kind, pos, size, **attrs):
    return _geom(parent, kind, pos, size, contype="0", conaffinity="0", mass="0", **attrs)


def _robot_body(parent, name, pos, **attrs):
    return ET.SubElement(parent, "body", name=name, pos=values(pos), gravcomp="1", **attrs)


def _joint(root, body, name, kind, axis, limits, kp, kv, force, armature):
    """A position-servoed joint."""
    ET.SubElement(
        body, "joint", name=name, type=kind, axis=axis, range=values(limits), armature=str(armature)
    )
    ET.SubElement(
        root.find("actuator"),
        "position",
        name=f"{name}_servo",
        joint=name,
        kp=str(kp),
        kv=str(kv),
        ctrlrange=values(limits),
        forcerange=values((-force, force)),
    )


def _hazard(parent, start, step, count, size) -> None:
    """A row of alternating safety blocks."""
    for i in range(count):
        pos = [p + i * d for p, d in zip(start, step)]
        _visual(parent, "box", pos, size, material="hazard" if i % 2 == 0 else "black_mat")
