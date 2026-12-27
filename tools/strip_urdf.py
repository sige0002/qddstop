"""Regenerate the example from the pinned local upstream file. See NOTICE."""

import hashlib
import sys
from pathlib import Path
from xml.etree import ElementTree as ET

SOURCE = "01e06c68f1f843c8b6c7fd6945f870b276a37667"
HEADER = """<?xml version="1.0"?>
<!--
Copyright 2026 Enactic, Inc.
Licensed under the Apache License, Version 2.0. See LICENSE and NOTICE.
Modified for QDDstop. Only link inertias and kinematic joints remain.
This file has no collision geometry and no interfaces to hardware.
-->
"""
root = Path(__file__).resolve().parents[1]
data = Path(sys.argv[1]).read_bytes().rstrip(b"\n") + b"\n"
blob = f"blob {len(data)}\x00".encode("ascii") + data
if hashlib.sha1(blob, usedforsecurity=False).hexdigest() != SOURCE:
    raise SystemExit("input differs from the pinned OpenArm V2 URDF in NOTICE")
robot = ET.fromstring(data)
for el in list(robot):
    if el.tag not in {"link", "joint"}:
        robot.remove(el)
    elif el.tag == "link":
        for child in list(el):
            if child.tag != "inertial":
                el.remove(child)
ET.indent(robot)
(root / "src/qddstop/data/openarm_v2.urdf").write_text(
    HEADER + ET.tostring(robot, encoding="unicode") + "\n", encoding="utf-8"
)
