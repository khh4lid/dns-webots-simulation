"""What a ``.wbt`` file declares at top level, read back from the text.

This exists because of a silent failure mode. Webots does not have to own the
PROTO files an ``EXTERNPROTO`` line names; when it cannot resolve one it
**drops the node and logs nothing**. A world then loads with no walls and no
floor while ``results/webots.log`` stays empty, so "0 errors and 0 warnings"
is not evidence that a world is intact.

W1 therefore compares this census of the file against the nodes Webots really
built (D-4). Reading the file rather than the manifest keeps the check honest:
it is independent of the generator's own bookkeeping, so a generator bug that
writes the wrong world cannot hide by also writing a matching manifest.

Only the top level is parsed, which is all W1 needs: every arena body, light,
background and the drone is a root child in a generated world.
"""
from __future__ import annotations

import re
from collections import Counter
from dataclasses import dataclass
from pathlib import Path

#: A root node: column 0, optional DEF, then ``Type {``.
_NODE = re.compile(r"^(?:DEF\s+(?P<def>[A-Za-z0-9_+\-]+)\s+)?(?P<type>[A-Z][A-Za-z0-9_]*)\s*\{",
                   re.M)
#: A direct field of a root node is indented exactly two spaces.
_NAME = re.compile(r'^  name\s+"((?:[^"\\]|\\.)*)"', re.M)
_EXTERNPROTO = re.compile(r'^EXTERNPROTO\s+"([^"]+)"', re.M)


@dataclass(frozen=True)
class Census:
    """Top-level contents of one world file."""
    types: dict[str, int]
    defs: tuple[str, ...]
    names: tuple[str, ...]
    externprotos: tuple[str, ...]

    @property
    def total(self) -> int:
        return sum(self.types.values())

    def summary(self) -> str:
        parts = ", ".join(f"{t}x{n}" for t, n in sorted(self.types.items()))
        return f"{self.total} root nodes ({parts})"


def census(source: str | Path) -> Census:
    """Parse a ``.wbt`` path or its text."""
    text = source if isinstance(source, str) and "\n" in source else None
    if text is None:
        text = Path(source).read_text(encoding="utf8")

    matches = list(_NODE.finditer(text))
    types: Counter[str] = Counter()
    defs: list[str] = []
    names: list[str] = []
    for i, match in enumerate(matches):
        types[match.group("type")] += 1
        if match.group("def"):
            defs.append(match.group("def"))
        # The node's own fields end where the next root node begins.
        end = matches[i + 1].start() if i + 1 < len(matches) else len(text)
        found = _NAME.search(text, match.end(), end)
        if found:
            names.append(found.group(1))
    return Census(dict(types), tuple(defs), tuple(names),
                  tuple(_EXTERNPROTO.findall(text)))
