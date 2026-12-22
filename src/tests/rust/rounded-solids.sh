#!/usr/bin/env bash
# bash rounded-solids.sh BUILD OUT [REWRITE_DIR]
# Export both shape records and optionally verify portable rewrites.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/rounded-solids.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChRoundedBox.h"
#include "chrono/geometry/ChRoundedCylinder.h"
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
template<class T>
void dump(const T& shape, int kind, ChVector3d dims) {
    std::unique_ptr<T> s(shape.Clone());
    std::cout << std::setprecision(17) << kind;
    xyz(dims);
    std::cout << ',' << s->GetSphereRadius() << ',' << s->GetVolume();
    auto inertia = s->GetGyration();
    for(int i=0;i<3;++i)
        for(int j=0;j<3;++j)
            std::cout << ',' << inertia(i,j);
    auto b = s->GetBoundingBox();
    xyz(b.min);
    xyz(b.max);
    std::cout << ',' << s->GetBoundingSphereRadius();
    xyz(s->Barycenter());
    xyz(s->Evaluate(.125, .75, 1));
    std::cout << '\n';
}
int main(int argc, char** argv) {
    if (argc != 3) return 1;
    ChRoundedBox b;
    for (auto l : {ChVector3d(2,2,2),ChVector3d(.75,3.1,1.9),ChVector3d(1.375,.625,.125),ChVector3d(.3,.3,2)}) {
        b.SetLengths(l);
        for (double r : {0.,.01,.0625,.125,.375,1.,4.}) {
            b.SetSphereRadius(r);
            dump(b,0,b.GetLengths());
        }
    }
    for (auto dims : {ChVector3d(1,2,0),ChVector3d(.625,.25,0),ChVector3d(.125,1.91,0),ChVector3d(.33,.01,0)}) {
        for (double r : {0.,.001,.0625,.125,.25,1.,4.}) {
            ChRoundedCylinder c(dims.x(),dims.y(),r);
            dump(c,1,{c.GetRadius(),c.GetHeight(),0});
        }
    }
    roundtrip(argv[1],argv[2],"rounded-box.json",ChRoundedBox(.75,1.125,2.,.5));
    roundtrip(argv[1],argv[2],"rounded-cylinder.json",ChRoundedCylinder(.375,2.,.125));
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" "${3:-$tmp}" >"$out/rounded-solids.csv"
for name in rounded-box.json rounded-cylinder.json; do
    cmp "$tmp/$name" "$tmp/copy-$name"
    sed 's/[[:blank:]]*$//' "$tmp/$name" >"$out/$name"
done
