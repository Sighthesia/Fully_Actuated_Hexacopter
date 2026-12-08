#!/usr/bin/env python3
"""Independent STL check for BatteryTray_PETG (AC-02).

uv run --with trimesh --with scipy --with shapely --with networkx --with rtree \
    python3 model/BatteryTray/check_mesh.py
"""
import json
import sys
from pathlib import Path

import trimesh

ROOT = Path(__file__).resolve().parents[2]
STL = ROOT / "model" / "BatteryTray" / "out" / "BatteryTray_PETG.stl"
REPORT = ROOT / "model" / "BatteryTray" / "report.json"

m = trimesh.load_mesh(STL, process=True)
rep = json.loads(REPORT.read_text())
brep_vol = rep["volume_mm3"]
topo = rep["topology"]
res = {
    "stl": str(STL),
    "faces": int(len(m.faces)),
    "is_watertight": bool(m.is_watertight),
    "is_winding_consistent": bool(m.is_winding_consistent),
    "is_volume": bool(m.is_volume),
    "euler_number": int(m.euler_number),
    "genus": int((2 - m.euler_number) // 2),
    "expected_genus": topo["expected_genus"],
    "expected_euler": topo["expected_euler"],
    "note": "euler_number == 2 means genus 0; a part with 6 screw through-holes has genus >= 6. "
            "Check asserts Euler number == 2 - 2*designed_genus.",
    "bodies": int(len(m.split(only_watertight=False))),
    "volume_mm3": float(m.volume),
    "brep_volume_mm3": brep_vol,
    "volume_rel_err": float(abs(m.volume - brep_vol) / brep_vol),
    "bounds_mm": m.bounds.tolist(),
}
ok = (res["is_watertight"] and res["is_volume"] and res["euler_number"] == topo["expected_euler"]
      and res["bodies"] == 1 and res["volume_rel_err"] < 0.005)
res["MESH_OK"] = ok
print(json.dumps(res, indent=2))
sys.exit(0 if ok else 1)
