#!/usr/bin/env bash
# Usage: bash blender-deform.sh BUILD OUT
# One shared dynamic triangle mesh and a static marker, with and without static assets.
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
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_postprocess/ChBlender.h"
using namespace chrono;

void update(ChTriangleMeshConnected& mesh, int frame) {
    auto& v = mesh.GetCoordsVertices();
    auto& t = mesh.GetIndicesVertices();
    auto& uv = mesh.GetCoordsUV();
    auto& rgb = mesh.GetCoordsColors();
    v = {{-.625,-.625,0},{.625,-.625,0},{.625,.625,0},{-.625,.625,0}};
    t = {{0,1,2},{2,3,0}};
    uv = {{0,0},{1,0},{1,1},{0,1}};
    mesh.GetIndicesUV().clear();
    if (frame == 1) {
        v[1] = {.375,-.5,.75};
        v[3] = {-.75,.75,-.5};
    } else if (frame == 2) {
        v.push_back({.125,-.25,.875});
        uv.push_back({.625,.25});
        uv.push_back({.25,.75});
        t = {{0,1,4},{1,2,4},{2,3,4},{3,0,4}};
        mesh.GetIndicesUV() = {{0,1,4},{1,2,4},{2,3,5},{3,0,5}};
    } else if (frame == 3) {
        v.resize(3);
        v[2] = {0,.875,.25};
        uv.resize(3);
        t.resize(1);
    }
    rgb.clear();
    for (int i=0; i<v.size(); ++i)
        rgb.emplace_back((i+frame)%3==0 ? 1.f : .125f,(i+frame)%3==1 ? 1.f : .125f,(i+frame)%3==2 ? 1.f : .125f);
}

int main(int argc, char** argv) {
    ChSystemNSC system;
    auto moving = std::make_shared<ChVisualShapeTriangleMesh>();
    moving->SetMutable(true);
    update(*moving->GetMesh(),0);
    auto marker = std::make_shared<ChVisualShapeTriangleMesh>();
    marker->SetMutable(false);
    marker->GetMesh()->GetCoordsVertices() = {{-.25,-1.125,0},{.25,-1.125,0},{0,-.875,0}};
    marker->GetMesh()->GetIndicesVertices() = {{0,1,2}};
    auto mat = std::make_shared<ChVisualMaterial>();
    mat->SetDiffuseColor(ChColor(.5f,.25f,.125f));
    marker->AddMaterial(mat);
    for (int i : {-1,1}) {
        auto owner = std::make_shared<ChBody>();
        owner->SetName(i<0 ? "left" : "right");
        owner->SetPos({double(i),0,0});
        owner->AddVisualShape(moving);
        system.AddBody(owner);
    }
    auto hub = std::make_shared<ChBody>();
    hub->SetName("hub");
    hub->AddVisualShape(marker);
    system.AddBody(hub);
    postprocess::ChBlender exporter(&system);
    exporter.SetBlenderUp_is_ChronoZ();
    exporter.SetBasePath(argv[1]);
    exporter.SetCamera({0,0,6},VNULL,40);
    exporter.SetPictureSize(128,96);
    exporter.SetUseSingleAssetFile(argc == 2);
    exporter.AddAll();
    exporter.ExportScript();
    for (int i=0; i<4; ++i) {
        update(*moving->GetMesh(),i);
        exporter.ExportData();
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_POSTPROCESS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/blender.cpp" "$root/src/chrono_postprocess/ChBlender.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/blender"
mkdir -p "$out/mixed" "$out/all"
"$tmp/blender" "$out/mixed"
"$tmp/blender" "$out/all" all
# Extract values from trusted ChBlender scripts as literals, without exec.
python3 - "$out" <<'PY'
import ast, csv, pathlib, sys
root = pathlib.Path(sys.argv[1])

def parse(text):
    meshes, owners = {}, {}
    for stmt in ast.parse(text).body:
        if isinstance(stmt, ast.Assign):
            field = ast.unparse(stmt.targets[0])
            if field == 'verts':
                current = {}
            if field in ('verts','faces','uvs','colors'):
                current[field] = ast.literal_eval(stmt.value)
            if field == 'new_object.name' and ast.literal_eval(stmt.value).startswith("shape_"):
                name = ast.literal_eval(stmt.value)
                assert name not in meshes
                meshes[name] = current
        if isinstance(stmt, ast.Expr) and isinstance(stmt.value,ast.Call):
            if ast.unparse(stmt.value.func)=='make_chrono_object_assetlist':
                body, pos, _, assets = map(ast.literal_eval,stmt.value.args)
                assert len(assets)==1
                owners[body] = (assets[0][0],pos)
    return meshes,owners

def flatten(rows):
    return [x for row in rows for x in row]

with (root/"blender-deform.csv").open("w",newline="") as f:
    writer = csv.writer(f,lineterminator="\n")
    for mode,name in enumerate(("mixed","all")):
        folder = root/name
        assets = (folder/"exported.assets.py").read_text()
        static,_ = parse(assets)
        assert len(static)==1-mode
        for i in range(4):
            state = (folder/"output"/f"state{i:05}.py").read_text()
            moving,bodies = parse(state)
            assert len(moving)==1+mode and state.count("chrono_frame_assets.objects.link(")==len(moving)
            assert bodies["left"][0] == bodies["right"][0] != bodies["hub"][0]
            mesh = moving[bodies["left"][0]]
            marker = (moving if mode else static)[bodies["hub"][0]]
            writer.writerow([mode,i,len(static),len(moving),*flatten(bodies[b][1] for b in ("left","right","hub")),
                             *flatten(marker["verts"]),*flatten(marker["faces"]),
                             len(mesh["verts"]),len(mesh["faces"]),*flatten(mesh["verts"]),
                             *flatten(mesh["faces"]),*mesh["uvs"],*flatten(mesh["colors"])])
PY
