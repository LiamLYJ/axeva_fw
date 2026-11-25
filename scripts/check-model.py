#!/usr/bin/env python3
"""Compare the firmware joint configuration with the sibling simulation source."""
import argparse
import ast
import json
import re
from pathlib import Path
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument("--reference-root", type=Path, default=root.parent / "axeva")
args = parser.parse_args()
reference = args.reference_root / "src/mjlab_axeva/robot"
xml = ET.parse(reference / "axeva/robot.xml").getroot()
names = [a.attrib["joint"] for a in xml.find("actuator")]
joints = {j.attrib["name"]: j for j in xml.findall(".//worldbody//joint")}
module = ast.parse((reference / "axeva_constants.py").read_text())
home_map = next(ast.literal_eval(n.value) for n in module.body if isinstance(n, ast.Assign)
                and any(isinstance(t, ast.Name) and t.id == "HOME_JOINT_POS" for t in n.targets))
model = json.loads((root / "config/axeva-model.json").read_text())["joints"]
if names != [joint["name"] for joint in model] or len(names) != 14:
    raise SystemExit("joint count/order differs from the Axeva MJCF")
for joint in model:
    name, actual, bounds = joint["name"], joint["home_rad"], joint["limits_rad"]
    values = [v for pattern, v in home_map.items() if re.fullmatch(pattern, name)]
    if len(values) != 1 or abs(values[0] - actual) > 1e-12:
        raise SystemExit(f"home mismatch: {name}")
    expected = list(map(float, joints[name].attrib["range"].split()))
    if any(abs(a-b) > 1e-12 for a,b in zip(expected,bounds,strict=True)):
        raise SystemExit(f"limits mismatch: {name}")
print("PASS: 14 joint names/order, home positions and MJCF limits match axeva.")
