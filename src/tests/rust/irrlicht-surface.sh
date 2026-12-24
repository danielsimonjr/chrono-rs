#!/usr/bin/env bash
# bash irrlicht-surface.sh BUILD OUT
# Export open and closed paths and optionally verify portable rewrites.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/irrlicht-surface.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "chrono/geometry/ChSurfaceNurbs.h"
#include "chrono_irrlicht/ChIrrNodeShape.h"

using namespace chrono;
using namespace irr;

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    std::ofstream out(argv[1]);
    out << std::setprecision(17);
    auto device = createDevice(video::EDT_NULL);
    if (!device) return 2;
    auto scene = device->getSceneManager();
    ChMatrixDynamic<ChVector3d> points(3,3);
    ChMatrixDynamic<> weights(3,3);
    for (int i=0; i<3; i++) {
        for (int j=0; j<3; j++) {
            points(i,j) = ChVector3d(i-.75,j-.5,(i*j-1)*.125);
            weights(i,j) = (i==1 && j==1) ? 2.5 : 1.;
        }
    }
    auto patch = std::make_shared<ChSurfaceNurbs>(2,2,points,nullptr,nullptr,&weights);
    auto shape = std::make_shared<ChVisualShapeSurface>(patch);
    shape->SetMutable(true);
    shape->SetColor(ChColor(.25f,.5f,.75f));
    auto node = new chrono::irrlicht::ChIrrNodeShape(shape,scene->getRootSceneNode());
    auto mesh = new scene::SMesh();
    auto buffer = new scene::CDynamicMeshBuffer(video::EVT_STANDARD, video::EIT_32BIT);
    mesh->addMeshBuffer(buffer);
    auto child = scene->addMeshSceneNode(mesh,node);
    if (!child) return 3;
    // Repeat on one live shape to exercise both growth and shrinkage.
    for (int k=0;k<4;k++) {
        if (k==0) {
            shape->SetResolutionU(2);
            shape->SetResolutionV(1);
        } else if (k==1) {
            shape->SetWireframe(true);
        } else if (k==2) {
            patch->Points()(1,1).z() = 2.;
            shape->SetColor(ChColor(.125f,.375f,1.f));
            shape->SetResolution(3);
        } else {
            shape->SetWireframe(false);
        }
        node->Update();
        const auto& m = child->getMaterial(0);
        const auto& bounds = buffer->getBoundingBox();
        out << k << ',' << shape->GetResolutionU() << ',' << shape->GetResolutionV()
            << ',' << m.Wireframe << ',' << m.Lighting << ',' << m.BackfaceCulling
            << ',' << buffer->getVertexCount() << ',' << buffer->getIndexCount();
        for (const auto& p : {bounds.MinEdge,bounds.MaxEdge})
            out << ',' << p.X << ',' << p.Y << ',' << p.Z;
        for (u32 i=0;i<buffer->getVertexCount();i++) {
            const auto& v = buffer->getVertexBuffer()[i];
            out << ',' << v.Pos.X << ',' << v.Pos.Y << ',' << v.Pos.Z
                << ',' << v.Normal.X << ',' << v.Normal.Y << ',' << v.Normal.Z << ',' << v.Color.color;
            if (v.TCoords.X != 0 || v.TCoords.Y != 0) return 4;
        }
        for (u32 i=0;i<buffer->getIndexCount();i++)
            out << ',' << buffer->getIndexBuffer()[i];
        out << '\n';
    }
    buffer->drop();
    mesh->drop();
    node->drop();
    device->drop();
    return out.good() ? 0 : 5;
}
CPP
args=(-std=c++17 -O0 -g0 -DNDEBUG -DCH_API_COMPILE_IRRLICHT -DIGNORE_DEPRECATED_WARNING
    -ffunction-sections -fdata-sections -I"$root/src" -I"$root/src/chrono/collision/bullet"
    -I"$build" -isystem "$eigen" -isystem "${IRRLICHT_INCLUDE_DIR:-/usr/include/irrlicht}")
if [[ -n "${IRRLICHT_LIBRARY_DIR:-}" ]]; then
    args+=(-L"$IRRLICHT_LIBRARY_DIR" -Wl,-rpath,"$IRRLICHT_LIBRARY_DIR")
fi
"${CXX:-$compiler}" "${args[@]}" "$tmp/reference.cpp" \
    "$root/src/chrono_irrlicht/ChIrrNodeShape.cpp" "$root/src/chrono_irrlicht/ChIrrTools.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -lIrrlicht -o "$tmp/reference"
"$tmp/reference" "$out/irrlicht-surface.csv"
