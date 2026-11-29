"""Webots R2025a assets used by the v3 benchmark worlds, with verified interfaces.

Every PROTO named here was checked on 2026-11-28 against the Webots source at
tag ``R2025a`` (commit ``c6793d8f7230a311c4bc2a3101d9f1a8bc0aa01b``): the file
exists at the ``webots://`` path below and declares exactly the interface
fields listed. The world writer refuses to emit a field that is not in this
table, so a typo cannot reach a ``.wbt`` file.

How the URLs resolve
--------------------
A Webots **installation** does not have to contain the PROTO files at all. The
R2025a Windows install ships none: every asset directory holds only a
``webots.yaml``, and ``projects/**/*.proto`` is empty. Webots resolves
``webots://`` against ``WEBOTS_HOME``, finds nothing, and **drops the node
without a warning** -- a world then loads with no walls and no floor while the
log stays clean. Webots' own R2025a worlds avoid this by naming assets with an
absolute raw URL, and so do we (:data:`RAW_BASE`).

The first time a world is opened its assets are downloaded; Webots caches them
and later opens are offline. ``webots://`` stays available as a generator
option for a full Webots *source* checkout.

Re-check the table against a source checkout, or against the release tag::

    python -m benchworlds --verify-assets /path/to/webots
    python -m benchworlds --verify-assets-tag        # uses the D-3 cache

Licence note: the PROTOs are referenced, never copied. Cyberbotics' asset
licence allows their use with Webots.
"""
from __future__ import annotations

import os
import re
from dataclasses import dataclass
from pathlib import Path

WEBOTS_RELEASE = "R2025a"
WEBOTS_COMMIT = "c6793d8f7230a311c4bc2a3101d9f1a8bc0aa01b"

#: Where an absolute asset URL points. Webots' own R2025a worlds use this form.
RAW_BASE = f"https://raw.githubusercontent.com/cyberbotics/webots/{WEBOTS_RELEASE}/"

#: ``raw`` names every PROTO by absolute URL and works on a plain installation.
#: ``webots`` keeps the ``webots://`` form, which needs a source checkout.
URL_FORMS = ("raw", "webots")
DEFAULT_URL_FORM = "raw"

#: Environment override for the checkout that :func:`tag_source_dir` returns.
SRC_ENV_VAR = "DNS_WEBOTS_SRC"


def resolve_url(url: str, form: str = DEFAULT_URL_FORM) -> str:
    """Rewrite one ``webots://`` asset path into the requested URL form."""
    if form not in URL_FORMS:
        raise ValueError(f"url form {form!r} is not one of {URL_FORMS}")
    if form == "raw" and url.startswith("webots://"):
        return RAW_BASE + url.removeprefix("webots://")
    return url


def tag_source_dir() -> Path:
    """The local sparse checkout of the Webots PROTOs at tag ``R2025a``.

    Populated by ``scripts/fetch_webots_protos.py``; outside the repository so
    853 upstream files are never committed.
    """
    override = os.environ.get(SRC_ENV_VAR)
    if override:
        return Path(override).expanduser()
    base = os.environ.get("LOCALAPPDATA") or os.environ.get("XDG_CACHE_HOME") or "~/.cache"
    return Path(base).expanduser() / "dns-webots-src"


@dataclass(frozen=True)
class ProtoInfo:
    url: str
    fields: frozenset


PROTOS: dict[str, ProtoInfo] = {
    "Asphalt": ProtoInfo(
        "webots://projects/appearances/protos/Asphalt.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "BrushedAluminium": ProtoInfo(
        "webots://projects/appearances/protos/BrushedAluminium.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "Cardboard": ProtoInfo(
        "webots://projects/appearances/protos/Cardboard.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform", "type"})),
    "CardboardBox": ProtoInfo(
        "webots://projects/objects/factory/containers/protos/CardboardBox.proto",
        frozenset({"lidAngle", "locked", "mass", "name", "rotation", "size", "translation"})),
    "Carpet": ProtoInfo(
        "webots://projects/objects/living_room_furniture/protos/Carpet.proto",
        frozenset({"color", "name", "rotation", "translation"})),
    "CementTiles": ProtoInfo(
        "webots://projects/appearances/protos/CementTiles.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "CorrugatedMetal": ProtoInfo(
        "webots://projects/appearances/protos/CorrugatedMetal.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "Door": ProtoInfo(
        "webots://projects/objects/apartment_structure/protos/Door.proto",
        frozenset({"canBeOpen", "castShadows", "doorAppearance", "doorHandle", "doorSlot", "doorThickness", "frameAppearance", "frameHeight", "frameSize", "jointAtLeft", "mainMaterialDensity", "name", "position", "rotation", "selfClosing", "size", "translation", "wallAppearance"})),
    "DoorLever": ProtoInfo(
        "webots://projects/objects/apartment_structure/protos/DoorLever.proto",
        frozenset({"appearance", "canTurn", "castShadows", "distanceFromDoor", "doorThickness", "handleLength", "handleThickness", "hasStaticParent", "jointAtLeft", "mass", "name", "rotation", "translation"})),
    "Floor": ProtoInfo(
        "webots://projects/objects/floors/protos/Floor.proto",
        frozenset({"appearance", "contactMaterial", "name", "rotation", "size", "texture", "tileSize", "translation"})),
    "Fridge": ProtoInfo(
        "webots://projects/objects/kitchen/fridge/protos/Fridge.proto",
        frozenset({"mainColor", "name", "rotation", "translation"})),
    "GalvanizedMetal": ProtoInfo(
        "webots://projects/appearances/protos/GalvanizedMetal.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "MattePaint": ProtoInfo(
        "webots://projects/appearances/protos/MattePaint.proto",
        frozenset({"IBLStrength", "baseColor", "textureTransform"})),
    "MercedesBenzSprinterSimple": ProtoInfo(
        "webots://projects/vehicles/protos/mercedes_benz/MercedesBenzSprinterSimple.proto",
        frozenset({"color", "controller", "controllerArgs", "frontLeftWheelAngularVelocity", "frontRightWheelAngularVelocity", "name", "rearLeftWheelAngularVelocity", "rearRightWheelAngularVelocity", "recognitionColors", "rotation", "sensorsSlotCenter", "sensorsSlotFront", "sensorsSlotRear", "sensorsSlotTop", "translation", "wheelBoundingObject", "window"})),
    "OilBarrel": ProtoInfo(
        "webots://projects/objects/obstacles/protos/OilBarrel.proto",
        frozenset({"height", "immersionProperties", "name", "physics", "radius", "rotation", "translation"})),
    "OldSteel": ProtoInfo(
        "webots://projects/appearances/protos/OldSteel.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "PaintedWood": ProtoInfo(
        "webots://projects/appearances/protos/PaintedWood.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "ParkingLines": ProtoInfo(
        "webots://projects/objects/traffic/protos/ParkingLines.proto",
        frozenset({"carParkLength", "carParkWidth", "numberOfCarParks", "rotation", "texture", "translation"})),
    "Parquetry": ProtoInfo(
        "webots://projects/appearances/protos/Parquetry.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform", "type"})),
    "Pedestrian": ProtoInfo(
        "webots://projects/humans/pedestrian/protos/Pedestrian.proto",
        frozenset({"bodySlot", "controller", "controllerArgs", "enableBoundingObject", "headAngle", "leftArmAngle", "leftFootAngle", "leftHandAngle", "leftHandSlot", "leftLegAngle", "leftLowerArmAngle", "leftLowerLegAngle", "name", "pantsColor", "rightArmAngle", "rightFootAngle", "rightHandAngle", "rightHandSlot", "rightLegAngle", "rightLowerArmAngle", "rightLowerLegAngle", "rotation", "shirtColor", "shoesColor", "skinColor", "translation"})),
    "Plaster": ProtoInfo(
        "webots://projects/appearances/protos/Plaster.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "PlasticCrate": ProtoInfo(
        "webots://projects/objects/factory/containers/protos/PlasticCrate.proto",
        frozenset({"color", "mass", "name", "rotation", "size", "translation"})),
    "PlatformCart": ProtoInfo(
        "webots://projects/objects/factory/tools/protos/PlatformCart.proto",
        frozenset({"name", "physics", "rotation", "slot", "translation"})),
    "RedBricks": ProtoInfo(
        "webots://projects/appearances/protos/RedBricks.proto",
        frozenset({"IBLStrength", "textureTransform"})),
    "RoughConcrete": ProtoInfo(
        "webots://projects/appearances/protos/RoughConcrete.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "Roughcast": ProtoInfo(
        "webots://projects/appearances/protos/Roughcast.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "Rubber": ProtoInfo(
        "webots://projects/appearances/protos/Rubber.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform", "type"})),
    "ScratchedPaint": ProtoInfo(
        "webots://projects/appearances/protos/ScratchedPaint.proto",
        frozenset({"IBLStrength", "colorOverride", "metalScratch", "textureTransform"})),
    "SolidBox": ProtoInfo(
        "webots://projects/objects/solids/protos/SolidBox.proto",
        frozenset({"appearance", "castShadows", "contactMaterial", "enableBoundingObject", "name", "physics", "recognitionColors", "rotation", "size", "translation"})),
    "Table": ProtoInfo(
        "webots://projects/objects/tables/protos/Table.proto",
        frozenset({"feetPadding", "feetSize", "frameThickness", "legAppearance", "name", "rotation", "size", "translation", "trayAppearance"})),
    "TexturedBackground": ProtoInfo(
        "webots://projects/objects/backgrounds/protos/TexturedBackground.proto",
        frozenset({"luminosity", "skyColor", "skybox", "texture"})),
    "TexturedBackgroundLight": ProtoInfo(
        "webots://projects/objects/backgrounds/protos/TexturedBackgroundLight.proto",
        frozenset({"castShadows", "luminosity", "texture"})),
    "ThreadMetalPlate": ProtoInfo(
        "webots://projects/appearances/protos/ThreadMetalPlate.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform", "type"})),
    "VarnishedPine": ProtoInfo(
        "webots://projects/appearances/protos/VarnishedPine.proto",
        frozenset({"IBLStrength", "colorOverride", "textureTransform"})),
    "Wall": ProtoInfo(
        "webots://projects/objects/apartment_structure/protos/Wall.proto",
        frozenset({"appearance", "name", "rotation", "size", "translation"})),
    "WoodenBox": ProtoInfo(
        "webots://projects/objects/factory/containers/protos/WoodenBox.proto",
        frozenset({"immersionProperties", "locked", "mass", "name", "rotation", "size", "translation"})),
    "WoodenPallet": ProtoInfo(
        "webots://projects/objects/factory/pallet/protos/WoodenPallet.proto",
        frozenset({"boundingObject", "lathNumber", "lathWidth", "locked", "mass", "name", "rotation", "size", "translation"})),
    "WoodenPalletStack": ProtoInfo(
        "webots://projects/objects/factory/pallet/protos/WoodenPalletStack.proto",
        frozenset({"boundingObject", "lateralMisalignment", "locked", "longitudinalMisalignment", "name", "palletLathNumber", "palletLathWidth", "palletMass", "palletNumber", "palletSize", "rotation", "translation"})),
}


#: Base (built-in) nodes the writer may emit, with the fields it may set.
#: Built-in nodes need no EXTERNPROTO line.
BASE_NODES: dict[str, frozenset] = {
    "WorldInfo": frozenset({"info", "title", "basicTimeStep", "coordinateSystem",
                            "defaultDamping"}),
    "Damping": frozenset({"linear", "angular"}),
    "Viewpoint": frozenset({"orientation", "position", "near", "far", "fieldOfView"}),
    "DirectionalLight": frozenset({"ambientIntensity", "color", "direction",
                                   "intensity", "castShadows", "on"}),
    "Solid": frozenset({"translation", "rotation", "name", "children",
                        "boundingObject", "physics", "locked"}),
    "Pose": frozenset({"translation", "rotation", "children"}),
    "Shape": frozenset({"appearance", "geometry", "castShadows", "isPickable"}),
    "Box": frozenset({"size"}),
    "Cylinder": frozenset({"height", "radius", "subdivision"}),
    "Sphere": frozenset({"radius", "subdivision", "ico"}),
    "PBRAppearance": frozenset({"baseColor", "roughness", "metalness",
                                "emissiveColor", "transparency"}),
    "TextureTransform": frozenset({"scale", "rotation", "translation", "center"}),
    "Robot": frozenset({"translation", "rotation", "name", "children", "controller",
                        "controllerArgs", "supervisor", "customData"}),
}

#: The project's own airframe, referenced by relative path like every DNS world.
LOCAL_PROTOS: dict[str, ProtoInfo] = {
    "DnsQuadcopter": ProtoInfo(
        "../protos/DnsQuadcopter.proto",
        frozenset({"translation", "rotation", "name", "controller", "supervisor",
                   "collisionRadius", "lidarMaxRange", "lidarResolution",
                   "lidarHeight",
                   # Visual only (D-13). Default FALSE keeps every frozen Phase 1
                   # world byte-identical; the v3.1 worlds set it TRUE.
                   "detailedVisual"})),
}


_FIELD = re.compile(
    r"^\s*(?:field|vrmlField|hiddenField|deprecatedField)\s+\w+(?:\{[^}]*\})?\s+(\w+)",
    re.M)


def declared_fields(proto_text: str, name: str) -> set[str] | None:
    """Interface field names declared by ``PROTO name [ ... ]`` in ``proto_text``."""
    match = re.search(r"^PROTO\s+" + re.escape(name) + r"\s*\[", proto_text, re.M)
    if not match:
        return None
    depth, i = 1, match.end()
    while depth and i < len(proto_text):
        depth += {"[": 1, "]": -1}.get(proto_text[i], 0)
        i += 1
    return set(_FIELD.findall(proto_text[match.end():i - 1]))


def verify_against_source(webots_root: str | Path) -> list[str]:
    """Problems found when the table is checked against a Webots checkout."""
    root = Path(webots_root)
    problems = []
    for name, info in PROTOS.items():
        path = root / info.url.removeprefix("webots://")
        if not path.is_file():
            problems.append(f"{name}: {info.url} not found")
            continue
        fields = declared_fields(path.read_text(encoding="utf-8", errors="ignore"), name)
        if fields is None:
            problems.append(f"{name}: no PROTO declaration in {path}")
        elif not info.fields <= fields:
            problems.append(f"{name}: undeclared fields {sorted(info.fields - fields)}")
    return problems
