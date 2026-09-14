"""Load the vendored Panda for scene composition, optionally under a name prefix.

The vendor files stay byte-immutable (AGENTS.md). Composing a second arm means
including the same robot twice with globally unique names: every defined name
(bodies, joints, actuators, materials, meshes — including meshes that only derive
their name from the file stem — default classes, tendons) is prefixed, and every
attribute that references one of those names is rewritten to match. MuJoCo's
compiler rejects dangling references, so a successful compile is the structural
proof that the renaming is complete.
"""

import xml.etree.ElementTree as ET
from copy import deepcopy
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if not (ROOT / "sim").is_dir():
    ROOT = Path(__file__).resolve().parents[1] / "_assets"

PANDA_DIR = ROOT / "sim" / "robots" / "panda"

# Attributes that *define* or *reference* a name in the vendored file.
_DEFINITION_ATTRS = ("name",)
_REFERENCE_ATTRS = (
    "class",
    "childclass",
    "material",
    "mesh",
    "joint",
    "joint1",
    "joint2",
    "tendon",
    "body1",
    "body2",
    "texture",
)


def _collect_names(root: ET.Element) -> set[str]:
    names: set[str] = set()
    for element in root.iter():
        if element.tag == "default" and element.get("class"):
            names.add(element.get("class"))
        name = element.get("name")
        if name:
            names.add(name)
        if element.tag == "mesh":
            stem = Path(element.get("file", "")).stem
            if stem and not name:
                names.add(stem)
    return names


def _parse_pristine() -> ET.Element:
    return ET.parse(PANDA_DIR / "panda.xml").getroot()


_PRISTINE = _parse_pristine()
_NAMES = _collect_names(_PRISTINE)


def _apply_prefix(root: ET.Element, prefix: str) -> None:
    for element in root.iter():
        for attr in _DEFINITION_ATTRS:
            value = element.get(attr)
            if value in _NAMES:
                element.set(attr, prefix + value)
        for attr in _REFERENCE_ATTRS:
            value = element.get(attr)
            if value in _NAMES:
                element.set(attr, prefix + value)


@dataclass
class PandaPieces:
    """Detached MJCF pieces of one Panda instance, ready for scene assembly."""

    prefix: str
    defaults: list[ET.Element] = field(default_factory=list)
    assets: list[ET.Element] = field(default_factory=list)
    bodies: list[ET.Element] = field(default_factory=list)
    tendons: list[ET.Element] = field(default_factory=list)
    equalities: list[ET.Element] = field(default_factory=list)
    actuators: list[ET.Element] = field(default_factory=list)
    excludes: list[ET.Element] = field(default_factory=list)
    light: ET.Element | None = None


def load_panda(prefix: str = "") -> PandaPieces:
    """Return the vendored Panda as attachable pieces, renamed when prefixed.

    An empty prefix yields the untouched names, which keeps scene 001 exactly on the
    v0.1 composition path. The keyframe is dropped (as v0.1 did) and the vendor light
    is only carried for the unprefixed instance.
    """
    if prefix and not prefix.endswith("_"):
        raise ValueError("Prefix must end with an underscore, e.g. 'a2_'.")
    tree = deepcopy(_PRISTINE)
    if prefix:
        _apply_prefix(tree, prefix)
        for mesh in tree.find("asset").findall("mesh"):
            if not mesh.get("name"):
                mesh.set("name", prefix + Path(mesh.get("file", "")).stem)
    return PandaPieces(
        prefix=prefix,
        defaults=list(tree.find("default")),
        assets=list(tree.find("asset")),
        bodies=list(tree.find("worldbody").findall("body")),
        tendons=list(tree.find("tendon")) if tree.find("tendon") is not None else [],
        equalities=list(tree.find("equality")) if tree.find("equality") is not None else [],
        actuators=list(tree.find("actuator")),
        excludes=list(tree.find("contact")) if tree.find("contact") is not None else [],
        light=tree.find("worldbody/light") if not prefix else None,
    )


def names_with_prefix(prefix: str) -> dict[str, str]:
    """Map role → prefixed MJCF name for one arm instance."""
    return {
        "hand": f"{prefix}hand",
        "left_finger": f"{prefix}left_finger",
        "right_finger": f"{prefix}right_finger",
        "grasp_site": f"{prefix}grasp",
        "gripper_actuator": f"{prefix}actuator8",
        **{f"joint{i}": f"{prefix}joint{i}" for i in range(1, 8)},
        **{f"link{i}": f"{prefix}link{i}" for i in range(8)},
    }
