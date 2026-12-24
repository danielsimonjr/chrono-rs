#!/usr/bin/env bash
# bash irrlicht-glyphs.sh BUILD OUT
# Capture all four glyph modes with Chrono's Irrlicht null device.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/irrlicht-glyphs.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <stdexcept>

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
    auto shape = std::make_shared<ChGlyphs>();
    shape->SetMutable(true);
    auto node = new chrono::irrlicht::ChIrrNodeShape(shape,scene->getRootSceneNode());
    auto mesh = new scene::SMesh();
    auto buffer = new scene::CDynamicMeshBuffer(video::EVT_STANDARD, video::EIT_32BIT);
    mesh->addMeshBuffer(buffer);
    auto child = scene->addMeshSceneNode(mesh,node);
    if (!child) throw std::runtime_error("missing child");
    const ChVector3d p(.1,-.2,.4), q(-.5,.75,.2), v(2,-3,.5);
    const ChColor a(.25f,.5f,.75f), b(.125f,.375f,1.f);
    const ChQuaterniond r(.8,0,0,.6);
    for (int k=0;k<6;++k) {
        if (k==0) {
            shape->SetGlyphPoint(0,p,a);
            shape->SetGlyphPoint(1,q,b);
        } else if (k==1) {
            shape->SetZbufferHide(false);
            shape->SetGlyphVector(0,p,v,a);
            shape->SetGlyphVectorLocal(1,q,v,r,b);
        } else if (k==2) {
            shape->Reserve(1);
            shape->SetGlyphsSize(.75);
            shape->SetGlyphCoordsys(0,ChCoordsysd(q,r));
        } else if (k==3) {
            shape->SetZbufferHide(true);
            shape->SetGlyphTensor(0,p,r,v);
            shape->SetGlyphTensor(1,q,QUNIT,ChVector3d(-1,0,2));
        } else if (k==4) {
            shape->Reserve(1);
            shape->SetGlyphPoint(0,q);
        } else {
            shape->Reserve(0);
        }
        node->Update();
        const auto& m = child->getMaterial(0);
        const auto& bounds = buffer->getBoundingBox();
        out << k << ',' << shape->GetNumberOfGlyphs() << ',' << shape->GetGlyphsSize()
            << ',' << m.Wireframe << ',' << m.Lighting << ',' << m.BackfaceCulling
            << ',' << m.getFlag(video::EMF_ZBUFFER) << ',' << m.getFlag(video::EMF_COLOR_MATERIAL)
            << ',' << buffer->getVertexCount() << ',' << buffer->getIndexCount();
        for (const auto& p : {bounds.MinEdge,bounds.MaxEdge})
            out << ',' << p.X << ',' << p.Y << ',' << p.Z;
        for (u32 i=0;i<buffer->getVertexCount();i++) {
            const auto& v = buffer->getVertexBuffer()[i];
            out << ',' << v.Pos.X << ',' << v.Pos.Y << ',' << v.Pos.Z
                << ',' << v.Normal.X << ',' << v.Normal.Y << ',' << v.Normal.Z
                << ',' << v.TCoords.X << ',' << v.TCoords.Y << ',' << v.Color.color;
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
"$tmp/reference" "$out/irrlicht-glyphs.csv"
