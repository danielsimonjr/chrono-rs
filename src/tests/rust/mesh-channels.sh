#!/usr/bin/env bash
# bash mesh-channels.sh BUILD OUT
# case, counts V F N Ni UV UVi C Ci materials vertexProps faceProps,
# positions, faces, normals, UVs, colors (each followed by indices),
# expanded face colors, material indices, min/max and values per property,
# point-cloud bounds including one additional unreferenced point.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-channels.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <iostream>
#include <iomanip>
#include <stdexcept>
using namespace chrono;
using Mesh=ChTriangleMeshConnected;

Mesh patch(int mode) {
    Mesh m;
    m.GetCoordsVertices()={{0,0,0},{1,0,0},{0,1,0},{1,1,0}};
    m.GetIndicesVertices()={{0,1,2},{1,3,2}};
    m.GetCoordsNormals()={{1,0,2},{0,1,1},{0,0,0}};
    m.GetIndicesNormals()={{0,1,0},{1,2,2}};
    if (mode!=2) {
        m.GetCoordsUV()={{0,0},{1,0},{0,1},{1,1}};
        m.GetCoordsColors()={{1,0,.125f},{0,1,.25f},{1,1,0},{0,0,1}};
        if (mode==0) {
            m.GetCoordsUV().push_back({.25,.5});
            m.GetIndicesUV()={{0,1,2},{4,3,2}};
            m.GetIndicesColors()={{0,1,2},{2,3,1}};
        }
    }
    m.GetIndicesMaterials()={4,7};
    ChPropertyScalar heat;
    heat.name="temperature";
    heat.data={100,90,60,50};
    heat.min=10; heat.max=110;
    m.AddPropertyPerVertex(heat);
    ChPropertyVector flow;
    flow.name="flow";
    flow.data={{1,2,3},{4,5,6}};
    m.AddPropertyPerFace(flow);
    return m;
}

template<class V>
void xyz(const V& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void rgb(const ChColor& c) { std::cout << ',' << c.R << ',' << c.G << ',' << c.B; }

void dump(int id, Mesh& m) {
    auto& vp=m.GetPropertiesPerVertex();
    auto& fp=m.GetPropertiesPerFace();
    std::cout << id << ',' << m.GetNumVertices() << ',' << m.GetNumTriangles()
              << ',' << m.GetNumNormals() << ',' << m.GetIndicesNormals().size()
              << ',' << m.GetCoordsUV().size() << ',' << m.GetIndicesUV().size()
              << ',' << m.GetCoordsColors().size() << ',' << m.GetIndicesColors().size()
              << ',' << m.GetIndicesMaterials().size() << ',' << vp.size() << ',' << fp.size();
    for (auto v:m.GetCoordsVertices()) xyz(v);
    for (auto v:m.GetIndicesVertices()) xyz(v);
    for (auto v:m.GetCoordsNormals()) xyz(v);
    for (auto v:m.GetIndicesNormals()) xyz(v);
    for (auto v:m.GetCoordsUV()) std::cout << ',' << v.x() << ',' << v.y();
    for (auto v:m.GetIndicesUV()) xyz(v);
    for (auto c:m.GetCoordsColors()) rgb(c);
    for (auto v:m.GetIndicesColors()) xyz(v);
    for (auto c:m.GetFaceColors()) rgb(c);
    for (auto i:m.GetIndicesMaterials()) std::cout << ',' << i;
    for (auto* p:vp) {
        auto& h=dynamic_cast<ChPropertyT<double>&>(*p);
        if(h.name!="temperature") throw std::runtime_error("wrong vertex property");
        std::cout << ',' << h.min << ',' << h.max;
        for (auto x:h.data) std::cout << ',' << x;
    }
    for (auto* p:fp) {
        auto& f=dynamic_cast<ChPropertyT<ChVector3d>&>(*p);
        if(f.name!="flow") throw std::runtime_error("wrong face property");
        std::cout << ',' << f.min << ',' << f.max;
        for (auto v:f.data) xyz(v);
    }
    auto points=m.GetCoordsVertices();
    points.emplace_back(9,-3,0);
    auto bounds=Mesh::CalcBoundingBox(points);
    xyz(bounds.min);
    xyz(bounds.max);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    ChMatrix33d a;
    a << -1,.25,0, 0,2,.5, 1,0,1;
    for (int mode=0;mode<3;++mode) {
        auto m=patch(mode);
        Mesh copy(m);
        if (!mode) {
            dynamic_cast<ChPropertyT<double>&>(*m.GetPropertiesPerVertex()[0]).data[0]=-1;
            dump(0,copy);
        }
        copy.Transform({2,-1,.5},a);
        dump(1+mode,copy);
        // Merge in Chrono omits all properties and material IDs.
        std::vector<Mesh> parts{patch(mode),copy};
        auto merged=Mesh::Merge(parts);
        dump(4+mode,merged);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" >"$out/mesh-channels.csv"
