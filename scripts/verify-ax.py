#!/usr/bin/env python3
"""Inspect the artifact, without executing a Linux program on macOS."""
import argparse
import json
import re
from pathlib import Path
from elftools.elf.elffile import ELFFile


def inspect(path: Path) -> dict:
    with path.open("rb") as stream:
        elf = ELFFile(stream)
        if elf.elfclass != 64 or elf["e_machine"] != "EM_AARCH64":
            raise ValueError("expected a 64-bit AArch64 ELF")
        interp = next((p.get_interp_name() for p in elf.iter_segments() if p["p_type"] == "PT_INTERP"), None)
        if interp != "/lib/ld-linux-aarch64.so.1":
            raise ValueError(f"unexpected Linux loader: {interp}")
        dynamic = elf.get_section_by_name(".dynamic")
        needed = [t.needed for t in dynamic.iter_tags() if t.entry.d_tag == "DT_NEEDED"]
        versions = elf.get_section_by_name(".gnu.version_r")
        glibc = []
        if versions:
            for _, auxiliaries in versions.iter_versions():
                for aux in auxiliaries:
                    match = re.fullmatch(r"GLIBC_(\d+)\.(\d+)(?:\.(\d+))?", aux.name)
                    if match:
                        glibc.append(tuple(int(x or 0) for x in match.groups()))
        if not glibc:
            raise ValueError("no glibc version requirements found")
        maximum = max(glibc)
        if maximum > (2, 35, 0):
            raise ValueError(f"glibc requirement {maximum} exceeds AX board Ubuntu 22.04")
        return {"path": str(path), "architecture": "AArch64 Linux", "interpreter": interp,
                "glibc_max": ".".join(map(str, maximum[:2])), "needed": needed,
                "verification": "static ELF inspection only"}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", type=Path)
    args = parser.parse_args()
    print(json.dumps(inspect(args.binary), indent=2))
