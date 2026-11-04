#!/usr/bin/env python3
"""Compare the small Rust joint contract with the sibling simulation source; no MuJoCo needed."""
import argparse
import ast
import re
from pathlib import Path
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument("--reference-root", type=Path, default=root.parent / "rescuer")
args = parser.parse_args()
reference = args.reference_root / "src/mjlab_rescuer/robot"
xml = ET.parse(reference / "rescuer/robot.xml").getroot()
names = [a.attrib["joint"] for a in xml.find("actuator")]
joints = {j.attrib["name"]: j for j in xml.findall(".//worldbody//joint")}
module = ast.parse((reference / "rescuer_constants.py").read_text())
home_map = next(ast.literal_eval(n.value) for n in module.body if isinstance(n, ast.Assign)
                and any(isinstance(t, ast.Name) and t.id == "HOME_JOINT_POS" for t in n.targets))
source = (root / "rescuer-core/src/model.rs").read_text()

def array(name):
    match = re.search(r"pub const " + name + r"[^=]*=\s*(\[.*?\]);", source, re.S)
    return ast.literal_eval(re.sub(r"//[^\n]*", "", match.group(1)))

if names != array("JOINT_NAMES") or len(names) != 14:
    raise SystemExit("joint count/order differs from the Rescuer MJCF")
for name, actual, bounds in zip(names, array("HOME_POSITION"), array("JOINT_LIMITS"), strict=True):
    values = [v for pattern, v in home_map.items() if re.fullmatch(pattern, name)]
    if len(values) != 1 or abs(values[0] - actual) > 1e-12:
        raise SystemExit(f"home mismatch: {name}")
    expected = list(map(float, joints[name].attrib["range"].split()))
    if any(abs(a-b) > 1e-12 for a,b in zip(expected,bounds,strict=True)):
        raise SystemExit(f"limits mismatch: {name}")
print("PASS: 14 joint names/order, home positions and MJCF limits match rescuer.")
