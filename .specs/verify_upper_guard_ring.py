"""Verify the saved assembly with freecadcmd .specs/verify_upper_guard_ring.py."""

import math
import os
from pathlib import Path

import FreeCAD as App
import Part


def main():
    assembly = Path(__file__).resolve().parents[1] / 'model/Hexarotor_V30_FullAssembly.FCStd'
    doc = App.openDocument(os.environ.get('GUARD_ASSEMBLY_PATH', str(assembly)))
    try:
        verify_assembly(doc)
    finally:
        App.closeDocument(doc.Name)
    print('UPPER_GUARD_OK')


def verify_assembly(doc):
    assert doc.getObject('ESC_Shelf_Mesh').Mesh.CountFacets > 0
    rings = [doc.getObject(f'PropGuard_Top_Arm{k}').Shape for k in range(6)]
    frames = [doc.getObject(f'GuardFrame_{k}').Shape for k in range(6)]
    assert not any(obj.Name.startswith('GuardLink_B_top') for obj in doc.Objects)
    for kind in ('A', 'B'):
        for index in range(3):
            link = doc.getObject(f'GuardLink_{kind}{index}').Shape
            assert link.isValid() and len(link.Solids) == 1

    for k, ring in enumerate(rings):
        assert ring.isValid() and len(ring.Solids) == 1, f'Invalid ring {k}'
        placement = ring.Placement
        local_ring = ring.copy()
        local_ring.Placement = App.Placement()
        assert math.isclose(local_ring.BoundBox.ZMin, 0, abs_tol=1e-5)
        assert math.isclose(local_ring.BoundBox.ZMax, 2, abs_tol=1e-5)

        angle = 120 if k % 2 else -120
        # Probe the full-thickness outer ring across both seams and the restored spoke.
        outer = Part.makeCylinder(72.35, 2, App.Vector(), App.Vector(0, 0, 1), 26)
        band = outer.cut(Part.makeCylinder(70.55, 4, App.Vector(0, 0, -1)))
        band.rotate(App.Vector(), App.Vector(0, 0, 1), angle - 13)
        assert band.cut(local_ring).Volume < 1e-5, f'Interrupted outer ring {k}'
        spoke = Part.makeBox(11, 1.8, 2, App.Vector(60.5, -0.9, 0))
        spoke.rotate(App.Vector(), App.Vector(0, 0, 1), angle)
        assert spoke.cut(local_ring).Volume < 1e-5, f'Interrupted B-side spoke {k}'
        distance = ring.distToShape(rings[(k + 1) % 6])[0]
        assert distance >= 0.5, f'Adjacent rings at {k}: {distance:.4f} mm'
        print(f'Ring {k}: continuous B-side sector, adjacent clearance {distance:.4f} mm')

        frame = frames[k]
        assert frame.isValid() and len(frame.Solids) == 1, f'Invalid frame {k}'
        for degrees in range(0, 360, 30):
            radians = math.radians(degrees)
            center = App.Vector(71.5 * math.cos(radians), 71.5 * math.sin(radians), -29)
            pillar = Part.makeCylinder(2.9, 29, center)
            pillar.Placement = placement.multiply(pillar.Placement)
            volume = frame.common(pillar).Volume
            if (degrees - angle) % 360 == 0:
                assert volume < 1e-6, f'B-side pillar still present on frame {k}'
            else:
                assert volume > 500, f'Expected pillar missing at {degrees}° on frame {k}'
        assert frames[k].distToShape(frames[(k + 1) % 6])[0] >= 0.5


if __name__ == '__main__' or __name__ == 'verify_upper_guard_ring':
    main()
