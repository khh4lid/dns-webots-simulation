"""Write a v3 world as a Webots ``.wbt`` file.

Small node builder with two guarantees:

* a node may only set fields its type declares (``assets.PROTOS``,
  ``assets.LOCAL_PROTOS`` or ``assets.BASE_NODES``), so a misspelt field
  fails here instead of in Webots;
* every PROTO used gets exactly one ``EXTERNPROTO`` line.

Coordinates arrive in the DNS frame and leave in the Webots ENU frame
(y_webots = -y_dns, yaw_webots = -yaw_dns), the same convention as
``dns/worldgen.py``.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np

from dns.worldgen import look_at_rotation

from .assets import BASE_NODES, DEFAULT_URL_FORM, LOCAL_PROTOS, PROTOS, resolve_url
from .model import (CRUISE_ALTITUDE_M, DRONE_RADIUS_M, LIDAR_MOUNT_M, LIDAR_RANGE_M,
                    Agent, Collider, Decor)

PEDESTRIAN_ROOT_Z = 1.27       # Pedestrian.proto default translation z
VAN_BODY_OFFSET = 1.69         # Sprinter body centre ahead of its PROTO origin (boundingObject)
VAN_ORIGIN_Z = 0.4             # vehicle PROTO default translation z
CART_LOAD = (0.84, 0.5, 0.45)  # three cardboard boxes on the platform cart: top 1.455 m


# ---------------------------------------------------------------------------
# node builder
# ---------------------------------------------------------------------------
@dataclass(eq=False)
class Node:
    type: str
    fields: dict = field(default_factory=dict)
    def_name: str | None = None
    shared: bool = False          # written once with DEF, then as USE


@dataclass(frozen=True)
class Use:
    name: str


@dataclass(frozen=True)
class MF:
    """A multiple-value field (MFFloat, MFString, MFNode)."""
    items: tuple


class Writer:
    def __init__(self, url_form: str = DEFAULT_URL_FORM):
        self.url_form = url_form
        self.used: dict[str, str] = {}
        self.defs: set[str] = set()
        self.emitted: set[str] = set()
        self.pool: dict[str, Node] = {}

    def shared(self, def_name: str, make) -> Node:
        """One node reused by DEF/USE, e.g. a material every rack shares."""
        if def_name not in self.pool:
            node = make()
            node.def_name, node.shared = def_name, True
            if def_name in self.defs:
                raise ValueError(f"DEF {def_name} defined twice")
            self.defs.add(def_name)
            self.pool[def_name] = node
        return self.pool[def_name]

    def node(self, type_: str, def_name: str | None = None, **fields) -> Node:
        allowed = (PROTOS.get(type_) or LOCAL_PROTOS.get(type_))
        if allowed is not None:
            declared = allowed.fields
            self.used[type_] = resolve_url(allowed.url, self.url_form)
        elif type_ in BASE_NODES:
            declared = BASE_NODES[type_]
        else:
            raise KeyError(f"{type_}: not a verified PROTO or base node")
        unknown = set(fields) - set(declared)
        if unknown:
            raise KeyError(f"{type_}: fields {sorted(unknown)} are not declared")
        if def_name:
            if def_name in self.defs:
                raise ValueError(f"DEF {def_name} defined twice")
            self.defs.add(def_name)
        return Node(type_, fields, def_name)

    # -- serialisation ------------------------------------------------------
    def text(self, value, indent: int) -> str:
        pad = "  " * indent
        if isinstance(value, Node):
            if value.shared and value.def_name in self.emitted:
                return f"USE {value.def_name}"
            if value.def_name:
                self.emitted.add(value.def_name)
            head = f"DEF {value.def_name} {value.type}" if value.def_name else value.type
            if not value.fields:
                return f"{head} {{\n{pad}}}"
            body = "\n".join(f"{pad}  {k} {self.text(v, indent + 1)}"
                             for k, v in value.fields.items())
            return f"{head} {{\n{body}\n{pad}}}"
        if isinstance(value, Use):
            return f"USE {value.name}"
        if value is None:
            return "NULL"
        if isinstance(value, bool):
            return "TRUE" if value else "FALSE"
        if isinstance(value, str):
            return '"' + value.replace("\\", "\\\\").replace('"', '\\"') + '"'
        if isinstance(value, (int, float, np.floating, np.integer)):
            return num(value)
        if isinstance(value, MF):
            if not value.items:
                return "[]"
            parts = [self.text(v, indent + 1) for v in value.items]
            if all(isinstance(v, (int, float)) for v in value.items):
                return "[ " + " ".join(parts) + " ]"
            return "[\n" + "\n".join(f"{pad}  {p}" for p in parts) + f"\n{pad}]"
        if isinstance(value, (tuple, list)):
            if value and all(isinstance(v, Node) for v in value):
                return self.text(MF(tuple(value)), indent)
            return " ".join(num(v) for v in value)
        raise TypeError(f"cannot write {value!r}")


def num(v) -> str:
    v = float(v)
    if not math.isfinite(v):
        raise ValueError("non-finite number in world file")
    s = f"{round(v, 5):.5f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def to_w(xy) -> tuple[float, float]:
    """DNS -> Webots planar position."""
    return float(xy[0]), -float(xy[1])


def rot(yaw_w: float) -> tuple:
    return (0.0, 0.0, 1.0, yaw_w)


def colour(c) -> tuple:
    return tuple(float(v) for v in c)


# ---------------------------------------------------------------------------
# pieces
# ---------------------------------------------------------------------------
def appearance(w: Writer, name: str, tint=None, scale=None):
    fields = {}
    if tint is not None and "colorOverride" in PROTOS[name].fields:
        fields["colorOverride"] = colour(tint)
    if scale is not None:
        fields["textureTransform"] = w.node("TextureTransform", scale=tuple(scale))
    return w.node(name, **fields)


def pbr(w: Writer, rgb, roughness=0.7, metalness=0.0, emissive=None):
    fields = {"baseColor": colour(rgb), "roughness": roughness, "metalness": metalness}
    if emissive is not None:
        fields["emissiveColor"] = colour(emissive)
    return w.node("PBRAppearance", **fields)


def shape_box(w, size, look, at=(0.0, 0.0, 0.0), shadows=True):
    s = w.node("Shape", appearance=look, geometry=w.node("Box", size=tuple(size)))
    if not shadows:
        s.fields["castShadows"] = False
    return w.node("Pose", translation=tuple(at), children=[s])


def oriented(size_xy, yaw_dns):
    """Wall-type PROTOs run along their local y: return (rotation angle, (thick, long))."""
    yaw_w = -yaw_dns
    sx, sy = size_xy
    if sx >= sy:
        return yaw_w - math.pi / 2, (sy, sx)
    return yaw_w, (sx, sy)


# ---------------------------------------------------------------------------
# colliders
# ---------------------------------------------------------------------------
def draw_size(c: Collider) -> tuple[float, float]:
    """The footprint to **draw** this body at, which is not always the one it
    collides with.

    ``Collider.size_xy`` is the cross-section measured at the 1.14 m scan plane
    (D-9), because that is what the LiDAR and the collision test must agree on.
    But several Webots PROTOs are larger than the size they are given: a Door
    adds its frame, a WoodenPalletStack adds its misalignment. Feeding the
    measured size back into the PROTO would inflate the real asset and the
    measurement would chase itself. So designs record ``draw_size`` whenever the
    nominal dimension differs from the measured one.
    """
    nominal = c.look.get("draw_size")
    return tuple(nominal) if nominal else tuple(c.size_xy)


# ---------------------------------------------------------------------------
# bodies drawn as our own Solids, because a mesh cannot pass W3
# ---------------------------------------------------------------------------
# W3 compares the real 720-beam scan with a ray cast over the box the manifest
# records, so a Webots mesh is only ever an approximation of that box. Using
# the *measured* footprint was not enough: pallet stacks, doors and fridges
# stayed at 0.17, 0.09 and 0.09 m against a 0.05 m limit, while every body this
# writer draws itself -- racks, pillars, panels, walls -- sits between 0.010
# and 0.041 m. These three are therefore drawn here too. The shapes keep the
# look: a pallet stack really is a column of slabs.
#
#: The vertical span the drone can occupy. Nothing may stand proud of a
#: collider's footprint inside it.
BAND = (0.78, 1.30)


def in_band(low: float, high: float) -> bool:
    """Does a vertical span overlap the drone's band?"""
    return high > BAND[0] and low < BAND[1]


def draw_pallet_stack(w: Writer, c: Collider) -> list[Node]:
    """A stacked column of pallet slabs, flush with the collider footprint.

    One slab per pallet, alternating appearance so it reads as a stack of
    boards rather than a monolith. Every slab has exactly the collider's
    footprint, so the LiDAR sees the box the reference casts against.
    """
    x, y = to_w(c.xy)
    yaw_w = -c.yaw
    sx, sy = c.size_xy
    count = max(1, int(c.look.get("pallets", 10)))
    thickness = c.top / count
    nodes = []
    for k in range(count):
        wood = "VarnishedPine" if k % 2 == 0 else "PaintedWood"
        tint = (0.72, 0.56, 0.36) if k % 2 == 0 else (0.6, 0.46, 0.3)
        nodes.append(w.node("SolidBox", translation=(x, y, thickness * (k + 0.5)),
                            rotation=rot(yaw_w), name=f"{c.id} {k + 1}",
                            size=(sx, sy, thickness * 0.94),
                            appearance=appearance(w, wood, tint=tint)))
    # A stretch-wrapped cap, same footprint, so it cannot widen the section.
    nodes.append(w.node("SolidBox", translation=(x, y, c.top + 0.02),
                        rotation=rot(yaw_w), name=f"{c.id} wrap",
                        size=(sx * 0.98, sy * 0.98, 0.04),
                        appearance=appearance(w, "Rubber", tint=(0.55, 0.6, 0.68))))
    return nodes


def draw_closed_door(w: Writer, c: Collider) -> list[Node]:
    """A closed door: leaf flush in its frame, with a flat pull plate.

    The Webots ``Door`` PROTO cannot be used in reach. Its leaf sits recessed
    inside the frame, so the cross-section at 1.14 m is neither the leaf nor
    the frame, and its ``DoorLever`` puts a thin rod into the band --
    something the drone can hit and the scan barely sees. Khaled's ruling: the
    leaf is flush in the frame and the lever becomes a flat pull plate.
    """
    x, y = to_w(c.xy)
    angle, (thick, width) = oriented(c.size_xy, c.yaw)
    material = c.look.get("material", "VarnishedPine")
    nodes = [w.node("SolidBox", translation=(x, y, c.top / 2), rotation=rot(angle),
                    name=c.id, size=(thick, width, c.top),
                    appearance=appearance(w, material, tint=(0.78, 0.62, 0.42),
                                          scale=(width / 1.2, c.top / 2.2)))]
    # Frame reveal: narrow jambs inset from the leaf's own width, so the
    # footprint is unchanged. Visual only.
    for side, tag in ((-1, "l"), (1, "r")):
        nodes.append(w.node("SolidBox", translation=(x, y, c.top / 2),
                            rotation=rot(angle), name=f"{c.id} jamb {tag}",
                            size=(thick, width * (0.06 + 0.0 * side), c.top),
                            appearance=appearance(w, material, tint=(0.5, 0.38, 0.24))))
    # A flat pull plate at hand height: 2 mm proud of a 0.144 m leaf, and a
    # plate rather than a lever, so nothing in the band escapes the scan.
    plate_z = 1.04
    nodes.append(w.node("SolidBox", translation=(x, y, plate_z), rotation=rot(angle),
                        name=f"{c.id} pull plate",
                        size=(thick + 0.004, 0.07, 0.24),
                        appearance=appearance(w, "BrushedAluminium")))
    return nodes


def draw_fridge(w: Writer, c: Collider) -> list[Node]:
    """An upright fridge as a flush cabinet, handles kept out of the band.

    The Webots ``Fridge`` mesh has a recessed front and a proud handle, so its
    section at 1.14 m is not the box the reference uses. Drawn flush here; the
    handle stops below 0.78 m and restarts above 1.30 m.
    """
    x, y = to_w(c.xy)
    yaw_w = -c.yaw
    sx, sy = c.size_xy
    nodes = [w.node("SolidBox", translation=(x, y, c.top / 2), rotation=rot(yaw_w),
                    name=c.id, size=(sx, sy, c.top),
                    appearance=appearance(w, "BrushedAluminium", tint=(0.86, 0.87, 0.89)))]
    # Door split line: flush, so it only shades.
    nodes.append(w.node("SolidBox", translation=(x, y, c.top * 0.62), rotation=rot(yaw_w),
                        name=f"{c.id} split", size=(sx, sy, 0.012),
                        appearance=appearance(w, "OldSteel", tint=(0.4, 0.42, 0.45))))
    for low, high, tag in ((0.30, 0.74, "lower"), (1.34, 1.70, "upper")):
        if in_band(low, high) or high > c.top:
            continue
        nodes.append(w.node("SolidBox",
                            translation=(x, y, (low + high) / 2), rotation=rot(yaw_w),
                            name=f"{c.id} handle {tag}",
                            size=(sx * 0.9, sy + 0.03, high - low),
                            appearance=appearance(w, "BrushedAluminium",
                                                  tint=(0.62, 0.64, 0.67))))
    return nodes


def draw_collider(w: Writer, c: Collider, design) -> list[Node]:
    x, y = to_w(c.xy)
    yaw_w = -c.yaw
    if c.asset == "wall":
        angle, (thick, length) = oriented(c.size_xy, c.yaw)
        material = c.look.get("material", "Roughcast")
        return [w.node("Wall", translation=(x, y, 0.0), rotation=rot(angle), name=c.id,
                       size=(thick, length, c.top),
                       appearance=appearance(w, material, scale=(length / 1.5, c.top / 1.5)))]
    if c.asset == "door":
        return draw_closed_door(w, c)
    if c.asset == "rack":
        return [draw_rack(w, c)]
    if c.asset == "pallet_stack":
        return draw_pallet_stack(w, c)
    if c.asset == "box_stack":
        s = float(c.look["size"])
        return [w.node("CardboardBox", translation=(x, y, s / 2 + k * s), rotation=rot(yaw_w),
                       name=f"{c.id} {k + 1}", size=(s, s, s))
                for k in range(int(c.look["count"]))]
    if c.asset == "drum_stack":
        return [w.node("OilBarrel", translation=(x, y, 0.44 + 0.88 * k), name=f"{c.id} {k + 1}",
                       height=0.88,
                       radius=c.look.get("draw_radius", c.radius))
                for k in range(2)]
    if c.asset == "cabinet":
        material = c.look.get("material", "GalvanizedMetal")
        tint = {"PaintedWood": (0.32, 0.22, 0.16)}.get(material)
        return [w.node("SolidBox", translation=(x, y, c.top / 2), rotation=rot(yaw_w), name=c.id,
                       size=(c.size_xy[0], c.size_xy[1], c.top),
                       appearance=appearance(w, material, tint=tint))]
    if c.asset == "fridge":
        return draw_fridge(w, c)
    if c.asset == "pillar":
        return [w.node("SolidBox", translation=(x, y, c.top / 2), rotation=rot(yaw_w), name=c.id,
                       size=(c.size_xy[0], c.size_xy[1], c.top),
                       appearance=appearance(w, "RoughConcrete", tint=(0.82, 0.82, 0.8),
                                             scale=(1, 2)))]
    if c.asset == "panel":
        return [w.node("SolidBox", translation=(x, y, c.top / 2), rotation=rot(yaw_w), name=c.id,
                       size=(c.size_xy[0], c.size_xy[1], c.top),
                       appearance=appearance(w, "Plaster", tint=(0.95, 0.95, 0.93)))]
    if c.asset == "cylinder":
        look = appearance(w, "PaintedWood", tint=c.look.get("colour", (0.66, 0.22, 0.2)))
        geometry = w.node("Cylinder", height=c.top, radius=c.radius, subdivision=36)
        return [w.node("Solid", translation=(x, y, c.top / 2), name=c.id,
                       children=[w.node("Shape", appearance=look, geometry=geometry)],
                       boundingObject=w.node("Cylinder", height=c.top, radius=c.radius))]
    if c.asset == "van":
        return [van(w, c.xy, c.yaw, c.id, c.look["colour"])]
    raise KeyError(f"no drawing for collider asset {c.asset!r}")


def van(w: Writer, centre_dns, yaw_dns, name, rgb, def_name=None) -> Node:
    cx, cy = to_w(centre_dns)
    yaw_w = -yaw_dns
    ox = cx - VAN_BODY_OFFSET * math.cos(yaw_w)
    oy = cy - VAN_BODY_OFFSET * math.sin(yaw_w)
    return w.node("MercedesBenzSprinterSimple", def_name, translation=(ox, oy, VAN_ORIGIN_Z),
                  rotation=rot(yaw_w), name=name, color=colour(rgb))


def draw_rack(w: Writer, c: Collider) -> Node:
    """A steel pallet rack, fully loaded on the level that crosses the scan plane.

    The middle level (1.0 to 1.6 m) carries a continuous row of wrapped loads
    flush with both faces, so the LiDAR at 1.14 m sees the rack's footprint
    and not the gaps between uprights. Other levels are loaded at random.
    """
    length, depth = c.size_xy
    rng = np.random.default_rng(int(c.look.get("loads", 0)))
    bays = max(1, int(round(length / 1.8)))
    bay = length / bays
    blue = w.shared("RACK_UPRIGHT", lambda: pbr(w, (0.1, 0.22, 0.62), roughness=0.45,
                                                metalness=0.5))
    orange = w.shared("RACK_BEAM", lambda: pbr(w, (0.95, 0.42, 0.06), roughness=0.5,
                                               metalness=0.4))
    steel = w.shared("RACK_DECK", lambda: pbr(w, (0.55, 0.57, 0.6), roughness=0.5,
                                              metalness=0.6))
    goods = w.shared("RACK_GOODS", lambda: appearance(w, "Cardboard"))
    parts = []
    for i in range(bays + 1):
        px = -length / 2 + 0.04 + i * (length - 0.08) / bays
        for py in (-depth / 2 + 0.04, depth / 2 - 0.04):
            parts.append(shape_box(w, (0.08, 0.08, c.top), blue, (px, py, c.top / 2)))
    for level in (0.15, 1.0, 1.9):
        for py in (-depth / 2 + 0.025, depth / 2 - 0.025):
            parts.append(shape_box(w, (length, 0.05, 0.1), orange, (0, py, level - 0.05)))
        parts.append(shape_box(w, (length - 0.1, depth - 0.1, 0.03), steel, (0, 0, level - 0.015)))
    for i in range(bays):
        bx = -length / 2 + bay * (i + 0.5)
        parts.append(shape_box(w, (bay - 0.02, depth, 0.6), goods, (bx, 0, 1.0 + 0.3)))
        for level in (0.15, 1.9):
            if rng.random() < 0.7:
                h = float(rng.uniform(0.35, 0.6))
                parts.append(shape_box(w, (bay - 0.15, depth - 0.12, h), goods,
                                       (bx, 0, level + h / 2)))
    x, y = to_w(c.xy)
    return w.node("Solid", translation=(x, y, 0.0), rotation=rot(-c.yaw), name=c.id,
                  children=parts,
                  boundingObject=w.node("Pose", translation=(0, 0, c.top / 2),
                                        children=[w.node("Box", size=(length, depth, c.top))]))


# ---------------------------------------------------------------------------
# decor
# ---------------------------------------------------------------------------
def draw_decor(w: Writer, d: Decor) -> list[Node]:
    x, y = to_w(d.xy)
    yaw_w = -d.yaw
    if d.asset == "floor_line":
        return [w.node("Pose", translation=(x, y, 0.0015), rotation=rot(yaw_w), children=[
            w.node("Shape", appearance=pbr(w, d.look["colour"], roughness=0.6),
                   geometry=w.node("Box", size=(d.look["length"], d.look["width"], 0.002)),
                   castShadows=False)])]
    if d.asset == "pallet":
        return [w.node("WoodenPallet", translation=(x, y, 0.0), rotation=rot(yaw_w), name=d.id,
                       size=(1.2, 0.8, 0.14))]
    if d.asset == "crate":
        size = d.look.get("size", (0.6, 0.4, 0.3))
        return [w.node("PlasticCrate", translation=(x, y, 0.0), rotation=rot(yaw_w), name=d.id,
                       size=tuple(size), color=colour(d.look["colour"]))]
    if d.asset == "carpet":
        return [w.node("Carpet", translation=(x, y, 0.0), rotation=rot(yaw_w), name=d.id,
                       color=colour(d.look["colour"]))]
    if d.asset == "coffee_table":
        return [w.node("Table", translation=(x, y, 0.0), rotation=rot(yaw_w), name=d.id,
                       size=(0.6, 1.2, 0.45))]
    if d.asset in ("lintel", "sill"):
        angle, (thick, length) = oriented(d.look["size"], d.yaw)
        height = d.top - d.bottom
        return [w.node("Wall", translation=(x, y, d.bottom), rotation=rot(angle), name=d.id,
                       size=(thick, length, height),
                       appearance=appearance(w, d.look.get("material", "VarnishedPine")))]
    if d.asset == "wheel_stop":
        return [w.node("SolidBox", translation=(x, y, 0.06), rotation=rot(yaw_w), name=d.id,
                       size=(1.6, 0.16, 0.12),
                       appearance=appearance(w, "RoughConcrete", tint=(0.95, 0.85, 0.2)))]
    raise KeyError(f"no drawing for decor asset {d.asset!r}")


# ---------------------------------------------------------------------------
# agents
# ---------------------------------------------------------------------------
def draw_loaded_cart(w: Writer, a: Agent, def_name: str, xy_w, yaw_w: float) -> Node:
    """A loaded platform cart, drawn as our own Solids.

    The Webots ``PlatformCart`` plus boxes measured 0.076 m against the scan at
    its best and 0.093 m in the Open Hall, the worst of any body left after the
    static meshes were replaced. Same cause as those: a mesh is not the box the
    reference casts against. Drawn here as a flush load on a deck, so the
    section at 1.14 m is exactly the collider's footprint.

    Everything inside the drone's band is the load, flush to the footprint. The
    wheels sit below it and the push handle above it, so neither can stand
    proud where the drone flies.
    """
    sx, sy = a.size_xy
    deck_z = 0.26
    children = [
        # Deck.
        w.node("Pose", translation=(0.0, 0.0, deck_z), children=[
            w.node("Shape", appearance=pbr(w, (0.26, 0.28, 0.32), roughness=0.5,
                                           metalness=0.6),
                   geometry=w.node("Box", size=(sx, sy, 0.05)))]),
    ]
    # Load: stacked cartons filling deck -> top, flush with the footprint.
    layers = 3
    thickness = (a.top - deck_z - 0.025) / layers
    for j in range(layers):
        tone = (0.74, 0.6, 0.42) if j % 2 == 0 else (0.68, 0.54, 0.38)
        children.append(w.node("Pose",
                               translation=(0.0, 0.0, deck_z + 0.025 + thickness * (j + 0.5)),
                               children=[
            w.node("Shape", appearance=pbr(w, tone, roughness=0.8),
                   geometry=w.node("Box", size=(sx, sy, thickness * 0.97)))]))
    # Wheels, well below the band.
    for dx in (-sx / 2 + 0.11, sx / 2 - 0.11):
        for dy in (-sy / 2 + 0.06, sy / 2 - 0.06):
            children.append(w.node("Pose", translation=(dx, dy, 0.06),
                                   rotation=(1.0, 0.0, 0.0, math.pi / 2), children=[
                w.node("Shape", appearance=pbr(w, (0.1, 0.1, 0.11), roughness=0.9),
                       geometry=w.node("Cylinder", height=0.04, radius=0.06),
                       castShadows=False)]))
    # Push handle, above the band (the band ends at 1.30 m).
    children.append(w.node("Pose", translation=(-sx / 2 + 0.04, 0.0, a.top + 0.06),
                           rotation=(1.0, 0.0, 0.0, math.pi / 2), children=[
        w.node("Shape", appearance=pbr(w, (0.3, 0.32, 0.36), roughness=0.4, metalness=0.7),
               geometry=w.node("Cylinder", height=sy * 0.8, radius=0.016))]))
    return w.node("Solid", def_name, translation=(xy_w[0], xy_w[1], 0.0),
                  rotation=rot(yaw_w), name=a.id, children=children)


def director_motion(a: Agent) -> dict:
    """The agent's motion for the scene director, in **Webots** coordinates.

    The director writes node poses directly, so its copy of the path has to be
    in the simulator's frame, not the DNS frame the manifest uses.
    """
    if a.motion != "shuttle":
        return {"type": "loop"}
    ax, ay = to_w(a.waypoints[0])
    bx, by = to_w(a.waypoints[-1])
    # Nine decimals, not the five the geometry uses: the director has to
    # reproduce the model to 1e-6 m, and five decimals on a coordinate already
    # costs 5e-6 m before the profile is even evaluated.
    return {"type": "shuttle",
            "a_xy": [round(ax, 9), round(ay, 9)],
            "b_xy": [round(bx, 9), round(by, 9)],
            "v_max_mps": round(a.speed, 9), "a_max_mps2": round(a.accel, 9),
            "dwell_s": round(a.dwell, 9), "phase_s": round(a.phase, 9)}


def draw_agent(w: Writer, a: Agent, k: int) -> tuple[Node, dict | None]:
    """The agent's node, and its entry for the scene director (None for pedestrians)."""
    path_w = [tuple(round(v, 5) for v in to_w(p)) for p in a.waypoints]
    if a.kind == "pedestrian":
        (x0, y0), (x1, y1) = path_w[0], path_w[1]
        trajectory = ", ".join(f"{num(px)} {num(py)}" for px, py in path_w)
        look = a.look
        node = w.node("Pedestrian", f"AGENT_{a.id.upper()}",
                      translation=(x0, y0, PEDESTRIAN_ROOT_Z),
                      rotation=rot(math.atan2(y1 - y0, x1 - x0)), name=a.id,
                      controllerArgs=MF((f"--trajectory={trajectory}", f"--speed={num(a.speed)}")),
                      shirtColor=colour(look["shirt"]), pantsColor=colour(look["pants"]),
                      shoesColor=colour(look["shoes"]), skinColor=colour(look["skin"]))
        return node, None
    def_name = f"AGENT_{a.id.upper()}"
    yaw_w = -a.yaw
    if a.kind == "cart":
        x, y = path_w[0]
        node = draw_loaded_cart(w, a, def_name, (x, y), yaw_w)
        entry = {"def": def_name, "waypoints": path_w, "speed": round(a.speed, 5), "z": 0.0,
                 "yaw": round(yaw_w, 6), "offset": 0.0,
                 "motion": director_motion(a)}
        return node, entry
    if a.kind == "van":
        # Place the node where the motion model says the body is at t = 0, not
        # at waypoint A. A shuttle carries a phase offset, so the two differ --
        # measured 5.9 m on Park's van -- and after simulationReset() Webots
        # restores the world file's pose, which W5 then compares with the
        # model. Pedestrians need no equivalent: with_phase bakes their phase
        # into waypoint 0.
        node = van(w, tuple(a.position(0.0)), a.yaw, a.id, a.look["colour"], def_name)
        entry = {"def": def_name, "waypoints": path_w, "speed": round(a.speed, 5),
                 "z": VAN_ORIGIN_Z, "yaw": round(yaw_w, 6), "offset": VAN_BODY_OFFSET,
                 "motion": director_motion(a)}
        return node, entry
    raise KeyError(a.kind)


# ---------------------------------------------------------------------------
# the world
# ---------------------------------------------------------------------------
def world_text(world, tier: str, manifest: dict,
               url_form: str = DEFAULT_URL_FORM,
               detailed_visual: bool = True) -> str:
    """Complete ``.wbt`` text for one world and tier.

    ``detailed_visual`` only switches the drone's looks (D-13). The W8 suite
    generates a matching pair of worlds that differ in nothing else, so a
    difference in a scan or a trajectory can only come from the visual change.
    """
    w = Writer(url_form)
    d = world.design
    (lx, ly), (hx, hy) = d.low, d.high
    sx, sy = hx - lx, hy - ly
    cx, cy = to_w(((lx + hx) / 2, (ly + hy) / 2))
    nodes: list[Node] = []

    info = [f"DNS benchmark world v3 (preview): {d.title}, tier {tier}, seed {world.seed}",
            f"Modelled on: {d.paper_scene}",
            f"Manifest: {manifest['manifest_path']}  sha256 {manifest['sha256']}",
            "Generated by benchworlds; do not hand-edit. Regenerate with python -m benchworlds",
            "Status: generated and statically checked; not yet opened in Webots"]
    nodes.append(w.node("WorldInfo", info=MF(tuple(info)),
                        title=f"DNS v3 {d.title} ({tier})", basicTimeStep=8,
                        coordinateSystem="ENU",
                        defaultDamping=w.node("Damping", linear=0.5, angular=0.5)))
    eye = (cx - 0.15 * sx, cy - 0.95 * max(sx, sy), 0.75 * max(sx, sy) + 2.0)
    nodes.append(w.node("Viewpoint", orientation=look_at_rotation(eye, (cx, cy, 0.0)),
                        position=eye, near=0.2))
    nodes.append(w.node("TexturedBackground", texture=d.background, luminosity=1.0))
    nodes.append(w.node("TexturedBackgroundLight", texture=d.background, luminosity=1.0,
                        castShadows=True))
    nodes.append(w.node("DirectionalLight", ambientIntensity=0.4, direction=(-0.4, 0.6, -1.0),
                        intensity=0.8, castShadows=False))
    floor_look, tile = d.floor
    nodes.append(w.node("Floor", translation=(cx, cy, 0.0), name="floor", size=(sx, sy),
                        tileSize=(tile, tile), appearance=appearance(w, floor_look)))
    # Perimeter: inner faces exactly on the arena bounds.
    material, tint = d.perimeter_look
    t = 0.2
    for name, centre, size in (
            ("wall_west", (lx - t / 2, (ly + hy) / 2), (t, sy + 2 * t)),
            ("wall_east", (hx + t / 2, (ly + hy) / 2), (t, sy + 2 * t)),
            ("wall_low_y", ((lx + hx) / 2, ly - t / 2), (sx, t)),
            ("wall_high_y", ((lx + hx) / 2, hy + t / 2), (sx, t))):
        angle, (thick, length) = oriented(size, 0.0)
        px, py = to_w(centre)
        nodes.append(w.node("Wall", translation=(px, py, 0.0), rotation=rot(angle), name=name,
                            size=(thick, length, d.wall_height),
                            appearance=appearance(w, material, tint=tint,
                                                  scale=(length / 2.0, d.wall_height / 2.0))))
    for c in world.colliders:
        nodes.extend(draw_collider(w, c, d))
    for item in world.decor:
        nodes.extend(draw_decor(w, item))
    # The pads carry DEF names so the runner can move them to each pair's
    # start and goal (§7.6). They stay 4 mm thin: the LiDAR is a rendering
    # sensor and would see a raised pad as an obstacle.
    for def_name, xy, rgb in (("START_PAD", world.start, (0.0, 0.62, 0.45)),
                              ("GOAL_PAD", world.goal, (0.0, 0.45, 0.7))):
        px, py = to_w(xy)
        nodes.append(w.node("Pose", def_name, translation=(px, py, 0.003), children=[
            w.node("Shape", appearance=pbr(w, rgb, roughness=0.5, emissive=tuple(0.35 * v for v in rgb)),
                   geometry=w.node("Cylinder", height=0.004, radius=0.35), castShadows=False)]))
    director = []
    for k, agent in enumerate(world.agents_for(tier)):
        node, entry = draw_agent(w, agent, k)
        nodes.append(node)
        if entry:
            director.append(entry)
    if director:
        payload = json.dumps({"schema": "dns-scene-director-v1", "agents": director},
                             separators=(",", ":"), sort_keys=True)
        nodes.append(w.node("Robot", name="scene director", controller="dns_scene_director",
                            supervisor=True, customData=payload))
    sx_w, sy_w = to_w(world.start)
    nodes.append(w.node("DnsQuadcopter", "DNS_DRONE",
                        translation=(sx_w, sy_w, CRUISE_ALTITUDE_M), rotation=rot(0.0),
                        name="DnsDrone", controller="<extern>", supervisor=True,
                        collisionRadius=DRONE_RADIUS_M, lidarMaxRange=LIDAR_RANGE_M,
                        lidarResolution=720, lidarHeight=LIDAR_MOUNT_M,
                        # Visual only; the W8 suite proves the scans and the
                        # trajectories are identical with it off (D-13).
                        detailedVisual=detailed_visual))

    header = [
        "#VRML_SIM R2025a utf8",
        "",
        *[f'EXTERNPROTO "{url}"' for name, url in sorted(w.used.items(),
                                                          key=lambda kv: kv[1])],
        "",
        "# " + "-" * 75,
        f"# DNS benchmark world v3 -- {d.title}, tier '{tier}', seed {world.seed}",
        f"# Modelled on the benchmark scene: {d.paper_scene}",
        f"# Manifest : {manifest['manifest_path']}",
        f"# sha256   : {manifest['sha256']}",
        "# GENERATED FILE: edit benchworlds/ and run  python -m benchworlds",
        "# STATUS   : preview. Generated and statically checked (tests/test_benchworlds.py);",
        "#            not yet opened in Webots. See docs/benchmark/WORLDS_V3.md.",
        "# Frames   : manifest in DNS (+x forward, +y right); this file in Webots ENU,",
        "#            y_webots = -y_dns.",
        f"# Assets   : Webots R2025a PROTOs, url form '{url_form}'. Referenced, never copied.",
        "#            The first open downloads them; Webots caches them afterwards.",
        "# The drone's controller is <extern>, as in every DNS world.",
        "# " + "-" * 75,
        "",
    ]
    return "\n".join(header) + "\n".join(w.text(n, 0) for n in nodes) + "\n"
