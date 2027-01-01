#!/usr/bin/env python3
"""Solid model of the parts in hardware.toml, with CadQuery: checks volumes and writes a STEP file.

    python3 -m venv /some/folder && /some/folder/bin/pip install cadquery
    /some/folder/bin/python cad.py [--step a8.step]
"""
import argparse

import cadquery as cq

from hardware import load, volume_mm3


def solid(p):
    s, c = p["size"], tuple(p["centre"])
    if p["shape"] == "tube":
        plane = {"x": "YZ", "y": "XZ", "z": "XY"}[p["axis"]]
        w = cq.Workplane(plane).circle(s[1])
        return (w.circle(s[0]) if s[0] else w).extrude(s[2] / 2, both=True).translate(c)
    body = cq.Workplane("XY").box(*s[:3])
    if p["shape"] == "shell":
        body = body.cut(cq.Workplane("XY").box(*(x - 2 * s[3] for x in s[:3])))
    if p["shape"] == "frame":
        body = body.cut(cq.Workplane("XY").box(s[3], s[3], s[2]))
    return body.translate(c)


def main():
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--board", default="siyi_a8")
    a.add_argument("--step")
    a = a.parse_args()
    hw = load(a.board)
    parts = [p for p in hw.parts if p["material"] != "gap"]
    solids = [solid(p).val() for p in parts]
    for p, s in zip(parts, solids):
        if abs(s.Volume() - volume_mm3(p)) > 1e-6 * volume_mm3(p):
            raise SystemExit(f"{p['node']}: solid {s.Volume():.3f} mm3, formula {volume_mm3(p):.3f}")
    # Overlapping parts would count mass twice.
    whole = solids[0].fuse(*solids[1:])
    total = sum(s.Volume() for s in solids)
    if abs(whole.Volume() - total) > 1e-4 * total:
        raise SystemExit(f"parts overlap by {total - whole.Volume():.1f} mm3")
    box = whole.BoundingBox()
    print(f"{len(parts)} parts, {total:.0f} mm3, no overlap, {box.xlen:.1f} x {box.ylen:.1f} x {box.zlen:.1f} mm")
    if a.step:
        cq.exporters.export(cq.Workplane(obj=cq.Compound.makeCompound(solids)), a.step)


if __name__ == "__main__":
    main()
