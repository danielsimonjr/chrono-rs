#!/usr/bin/env bash
# bash quadric-solids.sh BUILD OUT [REWRITE_DIR]
# Export both shape records and optionally verify portable rewrites.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/quadric-solids.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChCone.h"
#include "chrono/geometry/ChEllipsoid.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <cmath>
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
template<class T>
void save(const std::string& path, T& solid) {
    std::ofstream out(path);
    if (!out) throw std::runtime_error("write solid");
    ChArchiveOutJSON archive(out);
    archive << CHNVP(solid);
}
template<class T>
void roundtrip(const std::string& out, const std::string& in, const std::string& name, T solid) {
    save(out + "/" + name, solid);
    std::ifstream input(in + "/" + name);
    if (!input) throw std::runtime_error("read solid");
    T copy;
    ChArchiveInJSON archive(input);
    archive >> CHNVP(copy, "solid");
    save(out + "/copy-" + name, copy);
}
void xyz(const ChVector3d& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}
// The mesh is an independent sampled approximation. Chrono integrates its
// signed tetrahedral moments and reports these in the centroid frame.
void sample(int kind, ChVector3d dims, int segments, int bands) {
    const double r = dims.x();
    const double half = (kind == 0 ? dims.y() : dims.z())/2;
    ChTriangleMeshConnected m;
    auto& v = m.GetCoordsVertices();
    auto& f = m.GetIndicesVertices();
    v.emplace_back(0,0,-half);
    for (int k=1; k<bands; ++k) {
        double angle = CH_PI*(double(k)/bands - .5);
        for (int j=0; j<segments; ++j) {
            double phi = CH_2PI*j/segments;
            if (kind == 0)
                v.emplace_back(r*std::cos(phi), r*std::sin(phi), -half);
            else
                v.emplace_back(.5*dims.x()*std::cos(phi)*std::cos(angle),
                               .5*dims.y()*std::sin(phi)*std::cos(angle),
                               half*std::sin(angle));
        }
    }
    int top = int(v.size());
    v.emplace_back(0,0,half);
    for (int j=0; j<segments; ++j) {
        int a=1+j, b=1+(j+1)%segments;
        f.emplace_back(0,b,a);
        for (int k=2; k<bands; ++k) {
            f.emplace_back(a,b,a+segments);
            f.emplace_back(b,b+segments,a+segments);
            a+=segments;
            b+=segments;
        }
        f.emplace_back(a,b,top);
    }
    double volume;
    ChVector3d center;
    ChMatrix33d inertia;
    m.ComputeMassProperties(true,volume,center,inertia);
    std::cout << ',' << segments << ',' << bands << ',' << v.size() << ',' << f.size() << ',' << volume;
    xyz(center);
    for(int i=0;i<3;++i)
        for(int j=0;j<3;++j)
            std::cout << ',' << inertia(i,j);
    std::cout << '\n';
}
template<class T>
void dump(const T& solid, int kind, ChVector3d dims, ChMatrix33d calc) {
    std::unique_ptr<T> copy(solid.Clone());
    for (int segments : {4,12,32,128}) {
        std::cout << std::setprecision(17) << kind;
        xyz(dims);
        std::cout << ',' << copy->GetVolume();
        xyz(copy->GetGyration().diagonal());
        xyz(calc.diagonal());
        xyz(copy->Barycenter());
        xyz(copy->GetBoundingBox().min);
        xyz(copy->GetBoundingBox().max);
        std::cout << ',' << copy->GetBoundingSphereRadius();
        sample(kind,dims,segments,kind==0 ? 2 : segments / 2);
    }
}
int main(int argc, char** argv) {
    if (argc != 3) return 1;
    for (auto d : {ChVector3d(1,2,0),ChVector3d(.25,3,0),ChVector3d(2,.5,0)}) {
        ChCone c(d.x(),d.y());
        dump(c,0,{c.GetRadius(),c.GetHeight(),0},ChCone::CalcGyration(d.x(),d.y()));
    }
    for (auto d : {ChVector3d(2,2,2),ChVector3d(.25,1.5,3),ChVector3d(2,.375,1.25)}) {
        ChEllipsoid e(d);
        dump(e,1,e.GetAxes(),ChEllipsoid::CalcGyration(d));
    }
    roundtrip(argv[1],argv[2],"quadric-cone.json",ChCone(.375,2.));
    roundtrip(argv[1],argv[2],"quadric-ellipsoid.json",ChEllipsoid(.5,1.125,2.));
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" "${3:-$tmp}" >"$out/quadric-solids.csv"
for name in quadric-cone.json quadric-ellipsoid.json; do
    cmp "$tmp/$name" "$tmp/copy-$name"
    sed 's/[[:blank:]]*$//' "$tmp/$name" >"$out/$name"
done
