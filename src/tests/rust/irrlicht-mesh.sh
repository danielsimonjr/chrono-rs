#!/usr/bin/env bash
# bash irrlicht-mesh.sh BUILD OUT
# Capture vertex colors, separate materials and fixed connectivity with Chrono's Irrlicht null device.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/irrlicht-mesh.XXXXXXXX")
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
    for (int mode=0; mode<3; ++mode) {
        auto asset = std::make_shared<ChTriangleMeshConnected>();
        asset->GetCoordsVertices() = {{0,0,0},{1,0,0},{0,1,0},{1,1,.75}};
        asset->GetIndicesVertices() = {{0,1,2},{1,3,2}};
        asset->GetCoordsNormals() = {VECT_Z,VECT_Z,VECT_Z,VECT_X};
        asset->GetCoordsColors() = {{1,0,0},{0,1,0},{0,0,1},{.25f,.5f,.75f}};
        asset->GetCoordsUV() = {{0,.125},{1,.125},{0,.75},{1,.75}};
        auto shape = std::make_shared<ChVisualShapeTriangleMesh>(asset,false);
        shape->SetMutable(true);
        if (mode==1) shape->SetFixedConnectivity();
        if (mode==2) {
            for (int m=0;m<2;++m) {
                auto material = std::make_shared<ChVisualMaterial>();
                material->SetDiffuseColor(m==0 ? ChColor(1,.5f,0) : ChColor(.25f,0,1));
                material->SetOpacity(m==0 ? .75f : 1.f);
                shape->AddMaterial(material);
            }
            asset->GetIndicesMaterials()={1,0};
            asset->GetIndicesUV()={{0,1,2},{1,3,-1}};
        }
        auto node = new chrono::irrlicht::ChIrrNodeShape(shape,scene->getRootSceneNode());
        auto mesh = new scene::SMesh();
        for (int b=0;b<(mode==2 ? 2 : 1);++b) {
            auto buffer = new scene::CDynamicMeshBuffer(video::EVT_STANDARD, video::EIT_32BIT);
            mesh->addMeshBuffer(buffer);
            buffer->drop();
        }
        auto child = scene->addMeshSceneNode(mesh,node);
        if (!child) throw std::runtime_error("missing child");
        for (int k=0;k<3;++k) {
            if (k==1) {
                shape->SetWireframe(true);
                shape->SetBackfaceCull(true);
                asset->GetCoordsVertices()[1].x() = 3.;
                asset->GetCoordsVertices()[3].z() = 2.;
                asset->GetCoordsNormals()[1] = VECT_Y;
                asset->GetCoordsColors()[1] = ChColor(.25f,.5f,0);
                asset->GetCoordsUV()[1] = {.25,.25};
                shape->SetModifiedVertices({1});
                if (mode!=1) {
                    asset->GetIndicesNormals() = {{0,0,0},{0,3,0}};
                    asset->GetIndicesColors() = {{2,1,0},{1,0,3}};
                    asset->GetIndicesUV() = {{0,1,2},{1,3,2}};
                }
                if (mode==2) asset->GetIndicesMaterials()={0,0};
            }
            if (k==2) {
                shape->SetModifiedVertices({3});
                if (mode==0) {
                    asset->GetIndicesColors().clear();
                    asset->GetCoordsColors().clear();
                    asset->GetIndicesUV().clear();
                    asset->GetCoordsUV().clear();
                }
                if (mode==2) asset->GetIndicesUV()[1].x()=2;
            }
            node->Update();
            for (u32 b=0;b<mesh->getMeshBufferCount();++b) {
                auto buffer = static_cast<scene::CDynamicMeshBuffer*>(mesh->getMeshBuffer(b));
                const auto& m = child->getMaterial(b);
                const auto& bounds = buffer->getBoundingBox();
                out << mode << ',' << k << ',' << b << ',' << m.Wireframe << ',' << m.Lighting
                    << ',' << m.BackfaceCulling << ',' << buffer->getVertexCount() << ',' << buffer->getIndexCount();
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
        }
        mesh->drop();
        node->drop();
    }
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
"$tmp/reference" "$out/irrlicht-mesh.csv"
