"""Headless Blender render of BatteryTray_PETG with battery envelope and strap probes.

Usage (one view per process, each wrapped in a timeout):
  timeout 180 blender --background --factory-startup --python model/BatteryTray/render_tray.py -- iso
Views: iso | top | side | front.  Inputs: model/BatteryTray/render/_mesh/*.stl (written by build_tray.py).
"""
import math
import os
import sys

import bpy
from mathutils import Vector

HERE = os.path.dirname(os.path.abspath(__file__))
MESH_DIR = os.path.join(HERE, "render", "_mesh")
OUT_DIR = os.path.join(HERE, "render")

RES = (1800, 1350)
SAMPLES = 40
TARGET = Vector((0.0, 0.0, -26.0))
GROUND_Z = -52.0

# name: (rgba, roughness, metallic, transmission-ish alpha)
MATS = {
    "tray":      ((0.86, 0.47, 0.16, 1.0), 0.45, 0.0, 1.0),    # PETG orange
    "battery":   ((0.10, 0.55, 0.75, 1.0), 0.30, 0.0, 0.22),   # translucent envelope
    "straps":    ((0.05, 0.05, 0.06, 1.0), 0.80, 0.0, 0.70),
    "plate":     ((0.03, 0.03, 0.035, 1.0), 0.35, 0.0, 0.35),  # carbon (cropped), see-through
    "standoffs": ((0.55, 0.58, 0.62, 1.0), 0.30, 1.0, 0.85),
}

# view: (camera direction from target, up hint, ortho scale or None for perspective, hidden objects)
# top: nose (+Y) points right so the 156 mm length fits the landscape frame
VIEWS = {
    "iso":   (Vector((1.0, -1.25, 0.85)), Vector((0, 0, 1)), None, set()),
    "top":   (Vector((0.0, 0.0, 1.0)), Vector((-1, 0, 0)), 185.0, {"plate", "standoffs"}),
    "side":  (Vector((1.0, 0.0, 0.0)), Vector((0, 0, 1)), 185.0, set()),
    "front": (Vector((0.0, 1.0, 0.0)), Vector((0, 0, 1)), 125.0, set()),
}


def material(name, rgba, rough, metal, alpha):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes["Principled BSDF"]
    b.inputs["Base Color"].default_value = rgba
    b.inputs["Roughness"].default_value = rough
    b.inputs["Metallic"].default_value = metal
    b.inputs["Alpha"].default_value = alpha
    return m


def import_stl(name):
    path = os.path.join(MESH_DIR, name + ".stl")
    bpy.ops.wm.stl_import(filepath=path)
    ob = bpy.context.selected_objects[0]
    ob.name = name
    bpy.ops.object.shade_auto_smooth(angle=math.radians(30))
    return ob


def look_at(cam, target, direction, up):
    d = direction.normalized()
    cam.location = target + d * 520.0
    fwd = (target - cam.location).normalized()
    right = fwd.cross(up).normalized()
    if right.length < 1e-6:
        right = Vector((1, 0, 0))
    true_up = right.cross(fwd)
    from mathutils import Matrix
    rot = Matrix((right, true_up, -fwd)).transposed()
    cam.rotation_euler = rot.to_euler()


def main():
    view = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else "iso"
    direction, up, ortho, hidden = VIEWS[view]

    bpy.ops.wm.read_factory_settings(use_empty=True)
    sc = bpy.context.scene
    sc.render.engine = "CYCLES"
    sc.cycles.device = "CPU"
    sc.cycles.samples = SAMPLES
    sc.cycles.use_denoising = True
    sc.cycles.max_bounces = 8
    sc.cycles.transparent_max_bounces = 16
    sc.render.resolution_x, sc.render.resolution_y = RES
    sc.render.film_transparent = False
    sc.view_settings.view_transform = "Standard"
    sc.view_settings.exposure = -0.35

    world = bpy.data.worlds.new("w")
    world.use_nodes = True
    world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.93, 0.94, 0.95, 1.0)
    world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.9
    sc.world = world

    for name, (rgba, rough, metal, alpha) in MATS.items():
        if name in hidden:
            continue
        ob = import_stl(name)
        ob.data.materials.clear()
        ob.data.materials.append(material(name, rgba, rough, metal, alpha))

    # ground (landing plane z = -52): light catcher so the stance reads
    if view != "top":
        bpy.ops.mesh.primitive_plane_add(size=900, location=(0, 0, GROUND_Z - 0.01))
        g = bpy.context.active_object
        g.data.materials.append(material("ground", (0.80, 0.81, 0.83, 1.0), 0.9, 0.0, 1.0))
        if view != "iso":
            g.is_shadow_catcher = True

    sun = bpy.data.lights.new("sun", "SUN")
    sun.energy = 3.2
    sun.angle = math.radians(8)
    so = bpy.data.objects.new("sun", sun)
    so.rotation_euler = (math.radians(38), math.radians(-18), math.radians(35))
    sc.collection.objects.link(so)
    fill = bpy.data.lights.new("fill", "AREA")
    fill.energy = 9.0e5
    fill.size = 400
    fo = bpy.data.objects.new("fill", fill)
    fo.location = (-300, -250, 150)
    look_at(fo, TARGET, Vector((-300, -250, 176)), Vector((0, 0, 1)))
    sc.collection.objects.link(fo)

    cd = bpy.data.cameras.new("cam")
    cam = bpy.data.objects.new("cam", cd)
    sc.collection.objects.link(cam)
    sc.camera = cam
    cd.clip_start, cd.clip_end = 1.0, 5000.0
    if ortho:
        cd.type = "ORTHO"
        cd.ortho_scale = ortho
    else:
        cd.type = "PERSP"
        cd.lens = 85
        cd.sensor_width = 36
    look_at(cam, TARGET, direction, up)

    sc.render.filepath = os.path.join(OUT_DIR, view + ".png")
    bpy.ops.render.render(write_still=True)
    print("RENDER_OK", sc.render.filepath)


main()
