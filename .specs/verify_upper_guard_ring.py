"""Verify the saved assembly with freecadcmd .specs/verify_upper_guard_ring.py."""

import math
from pathlib import Path

import FreeCAD as App
import Part


def main():
    assembly = Path(__file__).resolve().parents[1] / 'model/Hexarotor_V30_FullAssembly.FCStd'
    doc = App.openDocument(str(assembly))
    try:
        verify_assembly(doc)
    finally:
        App.closeDocument(doc.Name)
    print('UPPER_GUARD_OK')


def verify_assembly(doc):
    assert doc.getObject('ESC_Shelf_Mesh').Mesh.CountFacets > 0
    rings = [doc.getObject(f'PropGuard_Top_Arm{k}').Shape for k in range(6)]
    frames = [doc.getObject(f'GuardFrame_{k}').Shape for k in range(6)]
    bridges = [doc.getObject(f'GuardLink_B_top{i}').Shape for i in range(3)]

    for k, ring in enumerate(rings):
        assert ring.isValid() and len(ring.Solids) == 1, f'Invalid ring {k}'
        placement = ring.Placement
        local_ring = ring.copy()
        local_ring.Placement = App.Placement()
        assert math.isclose(local_ring.BoundBox.ZMin, 0, abs_tol=1e-5)
        assert math.isclose(local_ring.BoundBox.ZMax, 2, abs_tol=1e-5)

        # Probe a sector that spans both seams and the former bridge slot.
        outer = Part.makeCylinder(72.35, 2, App.Vector(), App.Vector(0, 0, 1), 26)
        band = outer.cut(Part.makeCylinder(70.55, 4, App.Vector(0, 0, -1)))
        band.rotate(App.Vector(), App.Vector(0, 0, 1), (120 if k % 2 else -120) - 13)
        assert band.cut(local_ring).Volume < 1e-5, f'Interrupted outer ring {k}'
        distance = ring.distToShape(rings[(k + 1) % 6])[0]
        assert distance >= 0.5, f'Adjacent rings at {k}: {distance:.4f} mm'
        print(f'Ring {k}: continuous B-side sector, adjacent clearance {distance:.4f} mm')

        # Nominal D131.8 mm propeller disk centered 23 mm above the motor mount.
        disk = Part.makeCylinder(65.9, 1, App.Vector(0, 0, 22.5 - 37))
        disk.Placement = placement.multiply(disk.Placement)
        assert all(bridge.distToShape(disk)[0] > 0.5 for bridge in bridges)

    for gap, bridge in zip((1, 3, 5), bridges):
        neighbor = (gap + 1) % 6
        assert bridge.isValid() and len(bridge.Solids) == 1, f'Invalid bridge at gap {gap}'
        frame_clearance = frames[gap].distToShape(frames[neighbor])[0]
        assert frame_clearance >= 0.5, f'Frames at gap {gap}: {frame_clearance:.4f} mm'
        for k in (gap, neighbor):
            clearance = bridge.distToShape(rings[k])[0]
            assert clearance >= 0.6 - 1e-5, f'Bridge at gap {gap} to ring {k}: {clearance:.4f} mm'
            assert bridge.common(frames[k]).Volume < 1e-6, f'Bridge overlaps frame {k}'
            print(f'Bridge at gap {gap} to ring {k}: {clearance:.4f} mm')


if __name__ == '__main__' or __name__ == 'verify_upper_guard_ring':
    main()
