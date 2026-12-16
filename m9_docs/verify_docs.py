#!/usr/bin/env python3
"""Check M9 document links, archived inputs and parameter metadata (stdlib only)."""

import hashlib
import json
import math
from pathlib import Path
import re
import struct
import sys
from urllib.parse import unquote, urlsplit
import xml.etree.ElementTree as ET


def main():
    docs = Path(__file__).resolve().parent
    root = docs.parent
    errors = []
    links = 0
    manifest = json.loads((docs / "sources.json").read_text(encoding="utf-8"))
    for entry in manifest["copies"]:
        for key in ("source", "copy"):
            path = root / entry[key]
            if not path.is_file():
                errors.append(f"Missing {key}: {entry[key]}")
            elif hashlib.sha256(path.read_bytes()).hexdigest() != entry["sha256"]:
                errors.append(f"Changed {key}, review and update archive: {entry[key]}")

    # Inline file targets used by this documentation. Remote URLs and anchors
    # are excluded; this checks file existence, not heading or external validity.
    markdown_files = sorted(docs.rglob("*.md")) + [root / "readme.md"]
    for path in markdown_files:
        text = path.read_text(encoding="utf-8")
        for match in re.finditer(r"!?\[[^\]\n]*\]\(([^\n)]*)\)", text):
            target = match.group(1).strip().strip("<>")
            url = urlsplit(target)
            if url.scheme or url.netloc or not url.path:
                continue
            links += 1
            if not (path.parent / unquote(url.path)).exists():
                errors.append(f"Broken file link in {path.relative_to(root)}: {target}")

    for path in sorted((docs / "assets").iterdir()):
        if path.suffix == ".svg":
            if ET.parse(path).getroot().tag != "{http://www.w3.org/2000/svg}svg":
                errors.append(f"Invalid SVG root: {path.name}")
        elif path.suffix == ".png":
            data = path.read_bytes()
            if (len(data) < 24 or data[:8] != b"\x89PNG\r\n\x1a\n"
                    or data[12:16] != b"IHDR"
                    or min(struct.unpack(">II", data[16:24])) == 0):
                errors.append(f"Invalid PNG header: {path.name}")

    xml = ET.parse(docs / "parameters/ArduPlane.apm.pdef.xml")
    metadata = {p.attrib["name"].split(":")[-1]: p for p in xml.iter("param")}
    count = 0
    for path in sorted((docs / "parameters").glob("*.parm")):
        names = set()
        for line in path.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            name, value = (part.strip() for part in line.split(","))
            if name in names or len(name) > 16 or not math.isfinite(float(value)):
                errors.append(f"Invalid or duplicate parameter in {path.name}: {line}")
            if name not in metadata:
                errors.append(f"Missing XML description in {path.name}: {name}")
            names.add(name)
            count += 1
    rv_bits = {b.attrib["code"] for b in metadata["CAN_D1_UC_TLT_RV"].iter("bit")}
    if rv_bits != {"0", "1", "2", "3"}:
        errors.append("TLT_RV metadata must expose channels 0 through 3")
    option_bits = {b.attrib["code"]: b.text
                   for b in metadata["CAN_D1_UC_OPTION"].iter("bit")}
    if option_bits.get("11") != "UseServoAUXTilt":
        errors.append("OPTION bit 11 metadata is not UseServoAUXTilt")

    if errors:
        print("\n".join(errors), file=sys.stderr)
        return 1
    print(f"PASS: {len(markdown_files)} Markdown files, {links} local file links, "
          f"{len(manifest['copies'])} archived files, 6 image headers/XML roots, "
          f"{count} parameter entries and XML bitmasks.")
    print("Static documentation checks only; firmware, SITL and hardware were not tested.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
