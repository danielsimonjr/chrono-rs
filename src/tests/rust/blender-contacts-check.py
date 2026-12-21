"""Optional CPU render check with Chrono's original 4.4 add-on.
Only use trusted scripts from blender-contacts.sh and blender_contacts.{rs,mjs}.

blender -t 1 -b --factory-startup --python-exit-code 1 -P src/tests/rust/blender-contacts-check.py -- \
    src/importer_blender/for_blender_4.4/chrono_import.py OUT cpp arrows

Run cpp first, then native and wasm in new sessions each for arrows, bars,
spheres. Enable contact display as in the importer's sidebar.
"""
import csv
import pathlib
import sys
import types

import bpy
from mathutils import Euler, Vector

script, directory, backend, mode = sys.argv[sys.argv.index("--") + 1:]
assert backend in ("cpp", "native", "wasm")
root = pathlib.Path(directory).resolve()
addon = types.ModuleType("chrono_import")
sys.modules[addon.__name__] = addon
exec(compile(pathlib.Path(script).read_bytes(), script, "exec"), vars(addon))
addon.register()
with (root / "blender-contacts.csv").open() as f:
    rows = [list(map(float, row)) for row in csv.reader(f)]

index = ("arrows", "bars", "spheres").index(mode)
folder = root / mode
if backend != "cpp":
    folder /= backend
bpy.ops.object.select_all(action="SELECT")
bpy.ops.object.delete()
addon.chrono_view_contacts = True
addon.read_chrono_simulation(bpy.context, str(folder / "exported.assets.py"), True, False)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.device = "CPU"
scene.cycles.samples = 4
scene.cycles.use_denoising = False
scene.render.resolution_percentage = 100
scene.render.film_transparent = True


def compare(actual, expected, tol=2e-5):
    assert (Vector(actual) - Vector(expected)).length < tol, (actual, expected)


for step in (0, 1, 2, 3, 0):
    scene.frame_set(step)
    hits = [row for row in rows if row[0] == index and row[1] == step]
    objects = addon.chrono_frame_objects.objects
    glyph = objects.get("contacts")
    tip = objects.get("contacts_tip")
    if not hits:
        assert glyph is None and tip is None
    else:
        assert glyph is not None and len(glyph.data.vertices) == len(hits)
        attrs = glyph.data.attributes
        compare(glyph.rotation_quaternion, hits[0][36:40])
        for i, row in enumerate(hits):
            start = Vector(row[3:6])
            world_force = Vector(row[9:12])
            compare(glyph.data.vertices[i].co, start)
            compare(attrs["F"].data[i].vector, row[19:22], .0001)
            scale = attrs["ch_scale"].data[i].vector
            if mode == "spheres" and backend != "cpp":
                # SetShowContactsSpheres in ChBlender emits the default
                # VECTOR LOCAL settings. Rust honors the requested POINT size.
                assert tip is None
                compare(scale, [world_force.length * .003] * 3)
                continue
            width = row[25] * (world_force.length if row[24] else 1)
            length = row[23] * (world_force.length if row[22] else 1)
            compare(scale, (width, width, length))
            rotation = Euler(attrs["ch_rot"].data[i].vector)
            compare(rotation.to_matrix().col[2], world_force.normalized())
            assert bool(tip) == bool(row[32])
            if tip:
                compare(tip.data.vertices[i].co, start+world_force.normalized()*length, .0001)
    if mode == "spheres" and backend == "cpp":
        continue
    scene.render.filepath = str(folder / f"render-{step}.png")
    bpy.ops.render.render(write_still=True)
    image = bpy.data.images.load(scene.render.filepath)
    pixels = image.pixels[:]
    assert (sum(pixels[3::4]) > 10) == bool(hits)
    bpy.data.images.remove(image)
    if backend != "cpp" and mode != "spheres":
        reference = bpy.data.images.load(str(root / mode / f"render-{step}.png"))
        assert len(reference.pixels) == len(pixels)
        error = sum(abs(a-b) for a,b in zip(reference.pixels[:],pixels)) / len(pixels)
        assert error < .005, error
        print("Mean absolute render error", step, error)
        bpy.data.images.remove(reference)
print("Chrono Blender contacts passed", backend, mode)
