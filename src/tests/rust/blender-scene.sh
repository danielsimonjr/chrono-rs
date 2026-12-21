#!/usr/bin/env bash
# Usage: bash blender-scene.sh BUILD OUT
# Camera transforms, item axes, wire width and point light on moving textured geometry.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/blender-export.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/blender.cpp" <<'CPP'
#include <sstream>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/assets/ChCamera.h"
#include "chrono_postprocess/ChBlender.h"
using namespace chrono;

int main(int argc, char** argv) {
    const bool custom = argc == 3;
    const ChFramed base = custom ? ChFramed({1,2,3}, {.8,0,.6,0}) : ChFramed(VNULL,Q_ROTATE_Y_TO_Z);
    ChSystemNSC system;
    postprocess::ChBlender exporter(&system);
    exporter.SetBasePath(argv[1]);
    exporter.SetUseSingleAssetFile(false);
    if (custom)
        exporter.SetBlenderFrame(base);
    exporter.SetShowItemsFrames(custom,.25);
    exporter.SetShowAssetsFrames(custom,.03);
    exporter.SetPictureSize(96,64);
    exporter.SetCamera({0,0,4},VNULL,50,custom);
    exporter.SetWireframeThickness(.0625);
    // SetLight only stores fields. Exercise the exporter's script hooks with
    // a named, moving point light instead of relying on the startup scene.
    exporter.SetCustomBlenderCommandsScript(R"(
lamp = bpy.data.lights.new('light_0', 'POINT')
lamp.color = (1,.875,.75)
lamp.energy = 400
lamp.use_shadow = False
chrono_cameras.objects.link(bpy.data.objects.new('light_0',lamp))
)");
    auto material = std::make_shared<ChVisualMaterial>();
    auto shape = std::make_shared<ChVisualShapeTriangleMesh>();
    auto mesh = shape->GetMesh();
    mesh->GetCoordsVertices() = {{-1,-1,0},{1,-1,0},{1,1,0},{-1,1,0}};
    mesh->GetIndicesVertices() = {{0,1,2},{2,3,0}};
    mesh->GetCoordsUV() = {{0,0},{1,0},{1,1},{0,1}};
    shape->SetWireframe(custom);
    shape->AddMaterial(material);
    auto camera = std::make_shared<ChCamera>();
    camera->SetPosition({1,2,3});
    camera->SetAimPoint({.125,.25,-.5});
    camera->SetUpVector({0,1,1});
    camera->SetAngle(37);
    camera->SetOrthographic(!custom);
    auto body = std::make_shared<ChBody>();
    body->SetName("carrier");
    body->AddVisualShape(shape);
    body->AddCamera(camera);
    system.AddBody(body);
    exporter.AddAll();
    exporter.ExportScript();
    for (int i : {0,1}) {
        body->SetPos({i*.25,-i*.125,i*.5});
        body->SetRot(i ? ChQuaterniond(.8,0,.6,0) : QUNIT);
        const auto p = base.TransformPointLocalToParent(body->TransformPointLocalToParent({.5,.25,2}));
        std::ostringstream light;
        light << "chrono_cameras.objects['light_0'].location = (" << p.x() << "," << p.y() << "," << p.z() << ")";
        exporter.SetCustomCommands(body,light.str());
        material->SetKdTexture(std::string(argv[1]) + (i ? "/second.png" : "/first.png"));
        material->SetRoughness(.75);
        exporter.ExportData();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_POSTPROCESS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/blender.cpp" "$root/src/chrono_postprocess/ChBlender.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/blender"
python3 - "$out" <<'PY'
import pathlib
import struct
import sys
import zlib

def chunk(kind, payload):
    return struct.pack(">I",len(payload)) + kind + payload + struct.pack(">I",zlib.crc32(kind + payload))

for key in ("standard", "custom"):
    root = pathlib.Path(sys.argv[1]) / key
    root.mkdir(exist_ok=True)
    for name, color in (("first", b"\xff\x00\x00"), ("second", b"\x00\xff\x00")):
        png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR",struct.pack(">IIBBBBB",1,1,8,2,0,0,0))
        png += chunk(b"IDAT",zlib.compress(b"\x00"+color)) + chunk(b"IEND",b"")
        (root / (name + ".png")).write_bytes(png)
PY
"$tmp/blender" "$out/standard"
"$tmp/blender" "$out/custom" indexed
# Extract the actual C++ script values without executing generated Python.
python3 - "$out" <<'PY'
import ast, csv, pathlib, sys
root = pathlib.Path(sys.argv[1])
with (root / "blender-scene.csv").open("w", newline="") as f:
    writer = csv.writer(f, lineterminator="\n")
    for mode, name in enumerate(("standard", "custom")):
        folder = root / name
        assets = (folder / "exported.assets.py").read_text()
        for step in range(2):
            state = (folder / "output" / f"state{step:05}.py").read_text()
            values, cameras, poses = {}, {}, {}
            for node in ast.parse(assets + state).body:
                if isinstance(node, ast.Assign) and not isinstance(node.value, (ast.Call,ast.Attribute,ast.Name)):
                    key = ast.unparse(node.targets[0])
                    value = ast.literal_eval(node.value)
                    values[key] = value
                    if key in ("new_object.data.angle", "new_object.data.ortho_scale"):
                        cameras[values["new_object.name"]] = [int(values["new_object.data.type"]=="ORTHO"), value]
                if isinstance(node,ast.Expr) and isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Name):
                    if node.value.func.id in ("update_camera_coordinates","make_chrono_object_assetlist"):
                        obj, pos, q = map(ast.literal_eval,node.value.args[:3])
                        poses[obj] = [*pos,*q]
            assert len(cameras) == 2 and poses.keys() == cameras.keys() | {"carrier"}
            assert values["chrono_view_item_csys"] == values["chrono_view_asset_csys"] == bool(mode)
            if mode:
                assert values["chrono_view_item_csys_size"]==.25 and values["chrono_view_asset_csys_size"]==.03
            row = [mode, step, values["bpy.context.scene.render.resolution_x"], values["bpy.context.scene.render.resolution_y"],
                   values.get("modifier.thickness",0), *poses["carrier"]]
            for camera in cameras:
                row += cameras[camera] + poses[camera]
            writer.writerow([*row,*values["chrono_cameras.objects['light_0'].location"],*values["lamp.color"],
                             values["lamp.energy"], int(values["lamp.use_shadow"])])
PY
