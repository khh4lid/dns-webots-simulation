"""Build verified ``benchworlds/assets.py`` entries from the R2025a sources.

The world writer refuses any field a PROTO does not declare, so every asset in
the table carries its exact interface. Typing those by hand is slow and
error-prone; this reads them straight out of the Webots sources that
``scripts/fetch_webots_protos.py`` checked out at tag R2025a.

It also reports what the PROTO says about **height**, which is what the band
rule turns on (D-9): a body is only allowed inside the arena as a collider if
its top is above 1.24 m, as floor decor at or below 0.70 m, or as overhead
decor from 2.0 m up. The height here is read from the PROTO's own default
field values and is a **starting point only** -- the authoritative test is
whether the LiDAR sees the asset at 1.14 m, which
``scripts/probe_assets.py`` measures in Webots.

Usage::

    python scripts/make_asset_table.py SmallKiosk BusSimple ScooterSimple
    python scripts/make_asset_table.py --search kiosk
    python scripts/make_asset_table.py --check          # re-read the whole table
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from benchworlds.assets import PROTOS, declared_fields, tag_source_dir  # noqa: E402

#: Field names whose default value hints at the asset's height.
_HEIGHT_HINTS = ("height", "size", "scale", "translation")
_DEFAULT = re.compile(
    r"^\s*(?:field|vrmlField)\s+(?P<type>\w+(?:\{[^}]*\})?)\s+(?P<name>\w+)\s+(?P<value>[^#\n]+)",
    re.M)


def find_proto(root: Path, name: str) -> Path | None:
    for path in root.rglob(f"{name}.proto"):
        return path
    return None


def webots_url(root: Path, path: Path) -> str:
    return "webots://" + path.relative_to(root).as_posix()


def height_hints(text: str, name: str) -> dict[str, str]:
    """Default values of the fields that usually encode an asset's size."""
    match = re.search(r"^PROTO\s+" + re.escape(name) + r"\s*\[", text, re.M)
    if not match:
        return {}
    depth, i = 1, match.end()
    while depth and i < len(text):
        depth += {"[": 1, "]": -1}.get(text[i], 0)
        i += 1
    body = text[match.end():i - 1]
    out = {}
    for found in _DEFAULT.finditer(body):
        field = found.group("name")
        if any(hint in field.lower() for hint in _HEIGHT_HINTS):
            out[field] = found.group("value").strip()
    return out


def entry_for(root: Path, name: str) -> tuple[str, dict] | None:
    path = find_proto(root, name)
    if path is None:
        print(f"# {name}: no {name}.proto under {root}")
        return None
    text = path.read_text(encoding="utf8", errors="ignore")
    fields = declared_fields(text, name)
    if fields is None:
        print(f"# {name}: {path} has no 'PROTO {name} [' declaration")
        return None
    url = webots_url(root, path)
    hints = height_hints(text, name)
    rendered = ", ".join(f'"{f}"' for f in sorted(fields))
    block = (f'    "{name}": ProtoInfo(\n'
             f'        "{url}",\n'
             f'        frozenset({{{rendered}}})),')
    return block, {"name": name, "url": url, "fields": len(fields), "hints": hints}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("names", nargs="*", help="PROTO names to render")
    parser.add_argument("--search", help="list PROTO files whose name contains this")
    parser.add_argument("--check", action="store_true",
                        help="re-read every PROTO already in the table")
    args = parser.parse_args(argv)

    root = tag_source_dir()
    if not root.is_dir():
        print(f"{root} is missing. Run: python scripts/fetch_webots_protos.py")
        return 1

    if args.search:
        needle = args.search.lower()
        hits = sorted(p for p in root.rglob("*.proto") if needle in p.stem.lower())
        for path in hits:
            print(f"{path.stem:<34} {webots_url(root, path)}")
        print(f"\n{len(hits)} match(es)")
        return 0

    names = args.names or (sorted(PROTOS) if args.check else [])
    if not names:
        parser.error("give PROTO names, --search, or --check")

    blocks, rows = [], []
    for name in names:
        made = entry_for(root, name)
        if made:
            blocks.append(made[0])
            rows.append(made[1])

    if args.check:
        print(f"re-read {len(rows)} of {len(names)} PROTOs from {root}\n")
        for row in rows:
            known = PROTOS.get(row["name"])
            same = known is not None and known.url == row["url"]
            print(f"{row['name']:<30} fields {row['fields']:>3}  url {'ok' if same else 'DIFFERS'}")
        return 0

    print("# paste into benchworlds/assets.py PROTOS, keeping it sorted by name")
    print("\n".join(blocks))
    print("\n# height hints from the PROTO defaults -- verify in Webots (D-9):")
    for row in rows:
        hints = ", ".join(f"{k}={v}" for k, v in row["hints"].items()) or "none found"
        print(f"#   {row['name']:<28} {hints}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
