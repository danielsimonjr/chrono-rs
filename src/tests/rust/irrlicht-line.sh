#!/usr/bin/env bash
# bash irrlicht-line.sh BUILD OUT
# Capture both visual wrappers through Chrono’s real Irrlicht null-device line update.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/irrlicht-line.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"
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
    auto path = std::make_shared<ChLinePath>();
    path->AddSubLine(std::make_shared<ChLineSegment>(VNULL,VECT_X),.5);
    path->AddSubLine(std::make_shared<ChLineArc>(ChCoordsysd(VNULL,QUNIT),1,0,CH_PI / 2,true),1.5);
    path->AddSubLine(std::make_shared<ChLineSegment>(VECT_Y,ChVector3d(-.3,2.,.7)),1.);
    auto capture = [&](auto shape, int wrapper) {
        if (shape->GetNumRenderPoints()!=200 || shape->GetThickness()!=10.) throw std::runtime_error("unexpected defaults");
        shape->SetMutable(true);
        shape->SetColor(ChColor(.25f,.5f,.75f));
        auto node = new chrono::irrlicht::ChIrrNodeShape(shape,scene->getRootSceneNode());
        auto mesh = new scene::SMesh();
        auto buffer = new scene::CDynamicMeshBuffer(video::EVT_STANDARD, video::EIT_32BIT);
        mesh->addMeshBuffer(buffer);
        auto child = scene->addMeshSceneNode(mesh,node);
        if (!child) throw std::runtime_error("missing child");
        // Exercise a live buffer at joins, through growth and shrinkage, and with a changed duration.
        path->SetPathDuration(3.);
        for (int k=0;k<4;k++) {
            if (k==0) shape->SetNumRenderPoints(8);
            if (k==1) {
                shape->SetNumRenderPoints(17);
                shape->SetColor(ChColor(.125f,.375f,1.f));
            }
            if (k==2) {
                shape->SetNumRenderPoints(3);
                path->SetPathDuration(1.);
            }
            if (k==3) shape->SetNumRenderPoints(1);
            node->Update();
            const auto& m = child->getMaterial(0);
            const auto& bounds = buffer->getBoundingBox();
            if (child->getAutomaticCulling()!=scene::EAC_OFF) throw std::runtime_error("automatic culling");
            out << wrapper << ',' << k << ',' << path->GetPathDuration()
                << ',' << m.Wireframe << ',' << m.Lighting << ',' << m.BackfaceCulling
                << ',' << buffer->getVertexCount() << ',' << buffer->getIndexCount();
            for (const auto& p : {bounds.MinEdge,bounds.MaxEdge})
                out << ',' << p.X << ',' << p.Y << ',' << p.Z;
            for (u32 i=0;i<buffer->getVertexCount();i++) {
                const auto& v = buffer->getVertexBuffer()[i];
                out << ',' << v.Pos.X << ',' << v.Pos.Y << ',' << v.Pos.Z
                    << ',' << v.Normal.X << ',' << v.Normal.Y << ',' << v.Normal.Z << ',' << v.Color.color;
                if (v.TCoords.X != 0 || v.TCoords.Y != 0) throw std::runtime_error("UV");
            }
            for (u32 i=0;i<buffer->getIndexCount();i++)
                out << ',' << buffer->getIndexBuffer()[i];
            out << '\n';
        }
        buffer->drop();
        mesh->drop();
        node->drop();
    };
    capture(std::make_shared<ChVisualShapeLine>(path),0);
    capture(std::make_shared<ChVisualShapePath>(path),1);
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
"$tmp/reference" "$out/irrlicht-line.csv"
