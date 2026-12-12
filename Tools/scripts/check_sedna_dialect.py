#!/usr/bin/env python3
"""
Check that the Sedna messages in libraries/GCS_MAVLink/sedna/sedna_all.xml
match Sedna-Robotics/mavlink-messages (the source of truth), field for field.

  Tools/scripts/check_sedna_dialect.py path/to/mavlink_sedna_custom.xml
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LOCAL = ROOT / "libraries/GCS_MAVLink/sedna/sedna_all.xml"


def messages(path):
    out = {}
    for m in ET.parse(path).getroot().iter("message"):
        fields = [(f.get("type"), f.get("name")) for f in m.iter("field")]
        out[m.get("name")] = (m.get("id"), fields)
    return out


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 2
    upstream = messages(sys.argv[1])
    ok = True
    for name, definition in messages(LOCAL).items():
        if upstream.get(name) != definition:
            print(f"MISMATCH {name}: local {definition} != upstream {upstream.get(name)}")
            ok = False
        else:
            print(f"ok {name}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
