#!/usr/bin/env bash
# Usage: bash blender-export.sh BUILD OUT (shared Chrono_core)
# Export two snapshots through the original ChBlender. OUT/cpp.csv contains
# frame index, seconds, body ID, Chrono world pose, Blender world pose,
# mesh ID, material ID and local instance pose. Poses use xyz and wxyz.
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
    auto material = std::make_shared<ChVisualMaterial>();
    material->SetDiffuseColor(ChColor(.125f, .25f, .5f));
    material->SetOpacity(.625f);
    // Use the quad from demo_POST_blender.cpp as an immutable shared asset.
    auto mesh = std::make_shared<ChVisualShapeTriangleMesh>();
    mesh->GetMesh()->GetCoordsVertices() = {{2,1,0}, {3,1,0}, {3,2,0}, {2,2,0}};
    mesh->GetMesh()->GetIndicesVertices() = {{0,1,2}, {2,3,0}};
    mesh->AddMaterial(material);
    auto moving = std::make_shared<ChBody>();
    moving->SetName("body_0");
    moving->SetPos(ChVector3d(.25, .5, 1));
    moving->SetPosDt(ChVector3d(1., 0., -.5));
    moving->SetAngVelParent(ChVector3d(0, .75, 0));
    moving->AddVisualShape(mesh, ChFramed(ChVector3d(1,1,0), QUNIT));
    moving->AddVisualShape(mesh, ChFramed(ChVector3d(0,-1,0), ChQuaterniond(.8,0,0,.6)));
    auto fixed = std::make_shared<ChBody>();
    fixed->SetName("body_1");
    fixed->SetFixed(true);
    fixed->SetPos(ChVector3d(2,1,-3));
    fixed->SetRot(ChQuaterniond(.5,.5,.5,.5));
    fixed->AddVisualShape(mesh, ChFramed(ChVector3d(.5,0,0), QUNIT));
    system.AddBody(moving);
    system.AddBody(fixed);
    exporter.AddAll();
    exporter.ExportScript();
    std::cout << std::setprecision(17);
    for (int i = 0; i < 2; ++i) {
        if (!system.DoStepDynamics(.01)) throw std::runtime_error("Time step failed");
        exporter.ExportData();
        int id = 0;
        for (auto b : {moving, fixed}) {
            auto p = b->GetPos();
            auto q = b->GetRot();
            std::cout << i << ',' << system.GetChTime() << ',' << id++ << ','
                      << p.x() << ',' << p.y() << ',' << p.z() << ','
                      << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3() << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_POSTPROCESS \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/blender.cpp" "$root/src/chrono_postprocess/ChBlender.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/blender"
"$tmp/blender" "$out" > "$out/poses.csv"
# Inspect literals without executing the Python assets. Pointer-derived names
# are process-local, so reference each shared resource by its ordinal.
python3 - "$out" <<'PY'
import ast
import csv
import pathlib
import sys

out = pathlib.Path(sys.argv[1])
def statements(path):
    return ast.parse((out / path).read_text()).body

assets = statements("exported.assets.py")
values = {ast.unparse(s.targets[0]): s.value for s in assets if isinstance(s, ast.Assign)}
assert ast.literal_eval(values["verts"]) == [(2,1,0), (3,1,0), (3,2,0), (2,2,0)]
assert ast.literal_eval(values["faces"]) == [(0,1,2), (2,3,0)]
mesh = ast.literal_eval(values["new_object.name"])
bsdf = values["new_mat"]
material = ast.literal_eval(bsdf.args[0])
assert ast.unparse(bsdf.func) == "make_bsdf_material"
assert ast.literal_eval(bsdf.args[1]) == (.125, .25, .5, 1)
assert {k.arg: ast.literal_eval(k.value) for k in bsdf.keywords}["transmission"] == .375
with (out / "poses.csv").open() as source, (out / "cpp.csv").open("w") as dest:
    writer = csv.writer(dest, lineterminator="\n")
    for row in csv.reader(source):
        index, _, body = row[:3]
        states = statements(f"output/state{int(index):05d}.py")
        assert len(states) == 2
        poses = {}
        for s in states:
            assert ast.unparse(s.value.func) == "make_chrono_object_assetlist"
            name, p, q, children = map(ast.literal_eval, s.value.args)
            poses[name] = (p, q, children)
        p, q, children = poses["body_" + body]
        assert len(children) == (2 if body == "0" else 1)
        for shape, offset, rotation, materials in children:
            assert shape == mesh and materials == [material]
            writer.writerow([*row, *p, *q, 0, 0, *offset, *rotation])
PY
