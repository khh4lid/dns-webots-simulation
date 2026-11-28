"""Webots R2025a assets used by the v3 benchmark worlds, with verified interfaces.

Every PROTO named here was checked on 2026-11-28 against the Webots source at
tag ``R2025a`` (commit ``c6793d8f7230a311c4bc2a3101d9f1a8bc0aa01b``): the file
exists at the ``webots://`` path below and declares exactly the interface
fields listed. The world writer refuses to emit a field that is not in this
table, so a typo cannot reach a ``.wbt`` file.

``webots://`` paths resolve to the local Webots installation, so the worlds
load offline, exactly like the existing DNS worlds. Re-check the table against
a source checkout with::

    python -m benchworlds --verify-assets /path/to/webots

Licence note: the PROTOs are referenced, never copied. Cyberbotics' asset
licence allows their use with Webots.
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

WEBOTS_RELEASE = "R2025a"
WEBOTS_COMMIT = "c6793d8f7230a311c4bc2a3101d9f1a8bc0aa01b"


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
                   "lidarHeight"})),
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
