#!/usr/bin/env bash
# Usage: bash asset-instances.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv rows: stage, instance, mesh ID, material ID, visible, wireframe,
# diffuse RGB, opacity, world position XYZ, quaternion WXYZ, instance AABB,
# world model AABB, has visible shapes, visible union AABB. Boxes are minXYZ,maxXYZ.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/asset-instances.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/assets.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/assets/ChVisualModel.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChBody.h"

using namespace chrono;

void xyz(const ChVector3d& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void box(const ChAABB& b) {
    xyz(b.min);
    xyz(b.max);
}

int main() {
    std::cout << std::setprecision(17);
    // The three shared orange instances from demo_IRR_assets.cpp.
    ChBody body;
    body.SetFixed(true);
    auto orange = std::make_shared<ChVisualMaterial>();
    orange->SetDiffuseColor(ChColor(.9f, .4f, .2f));
    auto mesh = std::make_shared<ChVisualShapeTriangleMesh>();
    mesh->GetMesh()->GetCoordsVertices() = {VNULL, VECT_Y, VECT_X};
    mesh->GetMesh()->GetIndicesVertices().push_back(ChVector3i(0, 1, 2));
    mesh->AddMaterial(orange);
    for (auto pos : {ChVector3d(2,0,2), ChVector3d(3,0,2), ChVector3d(2,1,2)})
        body.AddVisualShape(mesh, ChFramed(pos, QUNIT));
    auto model = body.GetVisualModel();

    // Same initial color but different material identity and geometry.
    auto separate = std::make_shared<ChVisualMaterial>(*orange);
    auto extra = std::make_shared<ChVisualShapeTriangleMesh>();
    extra->GetMesh()->GetCoordsVertices() = {VNULL, VECT_X, VECT_Z};
    extra->GetMesh()->GetIndicesVertices().push_back(ChVector3i(0, 1, 2));
    extra->AddMaterial(separate);
    for (int stage = 0; stage < 5; ++stage) {
        if (stage == 1) {
            body.SetPos(ChVector3d(.25, -.5, 1));
            body.SetRot(ChQuaterniond(.8, .6, 0, 0));
            model->AddShape(extra, ChFramed(ChVector3d(-2,1,-1), ChQuaterniond(.8,0,.6,0)), true);
        }
        if (stage == 2) {
            orange->SetDiffuseColor(ChColor(.125f, .25f, .5f));
            orange->SetOpacity(.625f);
        }
        if (stage == 3) mesh->SetVisible(false);
        if (stage == 4) extra->SetVisible(false);
        const auto root = body.GetVisualModelFrame();
        const auto model_box = model->GetBoundingBox().Transform(root);
        ChAABB visible;
        for (const auto& s : model->GetShapeInstances())
            if (s.shape->IsVisible()) visible += s.shape->GetBoundingBox().Transform(root * s.frame);
        int index = 0;
        for (const auto& s : model->GetShapeInstances()) {
            auto mat = s.shape->GetMaterial(0);
            if ((s.shape != mesh && s.shape != extra) || (mat != orange && mat != separate))
                throw std::runtime_error("Visual model lost shared identity");
            const auto world = root * s.frame;
            const auto q = world.GetRot();
            const auto rgb = mat->GetDiffuseColor();
            std::cout << stage << ',' << index++ << ',' << (s.shape != mesh) << ',' << (mat != orange)
                      << ',' << s.shape->IsVisible() << ',' << s.wireframe
                      << ',' << rgb.R << ',' << rgb.G << ',' << rgb.B << ',' << mat->GetOpacity();
            xyz(world.GetPos());
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            box(s.shape->GetBoundingBox().Transform(world));
            box(model_box);
            std::cout << ',' << !visible.IsInverted();
            box(visible.IsInverted() ? ChAABB(VNULL, VNULL) : visible);
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/assets.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/assets"
"$tmp/assets" > "$out/cpp.csv"
