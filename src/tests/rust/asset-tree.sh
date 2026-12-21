#!/usr/bin/env bash
# Usage: bash asset-tree.sh BUILD OUT (shared Chrono_core)
# OUT/cpp.csv: stage,instance,corner,texture ID,scale xy,diffuse RGB,
# opacity,world point and normal,scaled UV,world instance AABB min and max.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/asset-tree.XXXXXXXX")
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
    // The three orange mesh instances of demo_IRR_assets.cpp, expanded to
    // a hinged two-face mesh with independent UVs and normals at a seam.
    std::cout << std::setprecision(17);
    auto material = std::make_shared<ChVisualMaterial>();
    material->SetDiffuseColor(ChColor(.9f, .4f, .2f));
    material->SetKdTexture("textures/checker1.png");
    material->SetTextureScale(2.f, .5f);
    auto visual = std::make_shared<ChVisualShapeTriangleMesh>();
    visual->AddMaterial(material);
    auto m = visual->GetMesh();
    m->GetCoordsVertices() = {VNULL, VECT_X, VECT_Y, VECT_Z};
    m->GetIndicesVertices() = {{0,1,2}, {0,2,3}};
    m->GetCoordsNormals() = {VECT_Z, VECT_X};
    m->GetIndicesNormals() = {{0,0,0}, {1,1,1}};
    m->GetCoordsUV() = {{0,0}, {1,0}, {0,1}, {.25,.5}, {1,1}};
    m->GetIndicesUV() = {{0,1,2}, {3,2,4}};
    ChBody root, owners[3];
    owners[0].AddVisualShape(visual);
    owners[1].AddVisualShape(visual);
    owners[2].AddVisualShape(visual, ChFramed(VECT_Y, QUNIT));
    for (int stage=0; stage<5; ++stage) {
        const double t = stage * .375;
        root.SetPos(ChVector3d(.25+t, -.5, 1));
        root.SetRot(QuatFromAngleZ(t/2));
        const auto base = root.GetVisualModelFrame();
        const ChFramed group(ChVector3d(2,0,2), QuatFromAngleY(t));
        const ChFramed joint(VECT_X, QuatFromAngleX(-t));
        const ChFramed wrist(-VECT_X, QuatFromAngleZ(t/2));
        const ChFramed parents[] = {base*group, base*group*joint, base*group*joint*wrist};
        if (stage == 2) {
            material->SetDiffuseColor(ChColor(.125f,.25f,.5f));
            material->SetOpacity(.625f);
            material->SetKdTexture("textures/checker2.png");
            material->SetTextureScale(.75f, 3.f);
        }
        for (int i=0; i<3; ++i) {
            auto& body = owners[i];
            body.SetPos(parents[i].GetPos());
            body.SetRot(parents[i].GetRot());
            const auto& instance = body.GetVisualModel()->GetShapeInstances().at(0);
            if (instance.shape != visual || instance.shape->GetMaterial(0) != material)
                throw std::runtime_error("Lost shared asset");
            const auto world = body.GetVisualModelFrame() * instance.frame;
            const auto rgb = material->GetDiffuseColor();
            const auto scale = material->GetTextureScale();
            const int texture = material->GetKdTexture()=="textures/checker1.png" ? 1 : 2;
            for (int k=0; k<6; ++k) {
                auto index = [k](const auto& indices) { return indices.at(k/3)[k%3]; };
                auto point = m->GetCoordsVertices().at(index(m->GetIndicesVertices()));
                auto normal = m->GetCoordsNormals().at(index(m->GetIndicesNormals()));
                auto uv = m->GetCoordsUV().at(index(m->GetIndicesUV()));
                std::cout << stage << ',' << i << ',' << k << ',' << texture
                          << ',' << scale.x() << ',' << scale.y()
                          << ',' << rgb.R << ',' << rgb.G << ',' << rgb.B << ',' << material->GetOpacity();
                xyz(world.TransformPointLocalToParent(point));
                xyz(world.TransformDirectionLocalToParent(normal));
                std::cout << ',' << uv.x()*scale.x() << ',' << uv.y()*scale.y();
                box(visual->GetBoundingBox().Transform(world));
                std::cout << '\n';
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/assets.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/assets"
(cd "$root/data" && "$tmp/assets") > "$out/cpp.csv"
