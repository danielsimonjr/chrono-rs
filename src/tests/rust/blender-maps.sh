#!/usr/bin/env bash
# Usage: bash blender-maps.sh BUILD OUT
# Two-frame stamped PBR materials and UVs for a linked two-body assembly.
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
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_postprocess/ChBlender.h"
using namespace chrono;

int main(int argc, char** argv) {
    ChSystemNSC system;
    system.SetGravityY();
    postprocess::ChBlender exporter(&system);
    exporter.SetBasePath(argv[1]);
    exporter.SetShowContactsOff();
    exporter.SetUseSingleAssetFile(false);
    auto mat = std::make_shared<ChVisualMaterial>();
    auto shape = std::make_shared<ChVisualShapeTriangleMesh>();
    auto m = shape->GetMesh();
    m->GetCoordsVertices() = {{0,0,0}, {1,0,0}, {1,1,0}, {0,1,0}};
    m->GetIndicesVertices() = {{0,1,2},{2,3,0}};
    m->GetCoordsUV() = {{0,0},{1,0},{1,1},{0,1}};
    if(argc==3){
        m->GetCoordsUV().push_back({.25,.75});
        m->GetIndicesUV()={{0,1,2},{2,3,4}};
    }
    shape->AddMaterial(mat);
    for(int i: {0,1}) {
        auto body=std::make_shared<ChBody>();
        body->SetName(i?"right":"left");
        body->SetPos(ChVector3d(i*2,0,0));
        body->SetPosDt(ChVector3d(1,0,0));
        body->AddVisualShape(shape);
        system.AddBody(body);
    }
    exporter.AddAll();
    exporter.ExportScript();
    for(int i: {0,1}) {
        mat->SetOpacity(i ? .625f : .875f);
        mat->SetRoughness(i ? .5f : .25f);
        mat->SetMetallic(i ? .25f : .75f);
        mat->SetEmissiveColor(ChColor(.125f,0,.25f));
        mat->SetKdTexture(std::string(argv[1])+(i?"/second.png":"/first.png"));
        if (!system.DoStepDynamics(.125)) throw std::runtime_error("step failed");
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

for key in ("vertices", "corners"):
    root = pathlib.Path(sys.argv[1]) / key
    root.mkdir(exist_ok=True)
    for name, color in (("first", b"\xff\x00\x00"), ("second", b"\x00\xff\x00")):
        png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR",struct.pack(">IIBBBBB",1,1,8,2,0,0,0))
        png += chunk(b"IDAT",zlib.compress(b"\x00"+color)) + chunk(b"IEND",b"")
        (root / (name + ".png")).write_bytes(png)
PY
"$tmp/blender" "$out/vertices"
"$tmp/blender" "$out/corners" indexed
# Read the generated literals without executing the exporter scripts.
python3 - "$out" <<'PY'
import ast, csv, pathlib, sys
root=pathlib.Path(sys.argv[1])
with (root/"blender-maps.csv").open("w", newline="") as f:
    writer=csv.writer(f,lineterminator="\n")
    for mode, name in enumerate(("vertices","corners")):
        for i in range(2):
            text=(root/name/"output"/f"state{i:05}.py").read_text()
            assert text.count("chrono_frame_materials.append(")==1
            uv,bsdf,bodies=[],[],{}
            for node in ast.parse(text).body:
                if isinstance(node,ast.Assign):
                    if isinstance(node.targets[0],ast.Name) and node.targets[0].id=="uvs":
                        uv=ast.literal_eval(node.value)
                    if isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Name) and node.value.func.id=="make_bsdf_material":
                        bsdf.append(node.value)
                if isinstance(node,ast.Expr) and isinstance(node.value,ast.Call) and isinstance(node.value.func,ast.Name) and node.value.func.id=="make_chrono_object_assetlist":
                    body,pos,q,objs=map(ast.literal_eval,node.value.args)
                    bodies[body]=pos,q,objs
            assert len(uv)==12 and len(bsdf)==1 and len(bodies)==2
            mat=bsdf[0]
            assert pathlib.Path(ast.literal_eval(mat.args[1])).name==("second.png" if i else "first.png")
            assert all(len(o)==1 and o[0][3]==[ast.literal_eval(mat.args[0])] for _,_,o in bodies.values())
            values={kw.arg:ast.literal_eval(kw.value) for kw in mat.keywords}
            writer.writerow([mode,i,*uv,values["metallic"],values["transmission"],values["roughness"],*values["emissionRGB"][:3],*bodies["left"][0],*bodies["right"][0]])
PY
