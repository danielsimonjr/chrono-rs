#!/usr/bin/env bash
# bash nurbs-archive.sh BUILD OUT [REWRITE_DIR]
# Export NURBS surface patches and optionally verify portable rewrites.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/nurbs-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChSurfaceNurbs.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
template<class T>
void save(const std::string& path, T& patch) {
    std::ofstream out(path);
    if (!out) throw std::runtime_error("write patch");
    ChArchiveOutJSON archive(out);
    archive << CHNVP(patch);
}
template<class T>
T roundtrip(const std::string& out, const std::string& in, const std::string& name, T patch) {
    save(out + "/" + name, patch);
    std::ifstream input(in + "/" + name);
    if (!input) throw std::runtime_error("read patch");
    T copy;
    ChArchiveInJSON archive(input);
    archive >> CHNVP(copy, "patch");
    save(out + "/copy-" + name, copy);
    return copy;
}

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main(int argc,char** argv) {
    if (argc != 3) return 1;
    ChMatrixDynamic<ChVector3d> points(4,3);
    ChMatrixDynamic<> weights(4,3);
    for (int i=0;i<4;i++) {
        for (int j=0;j<3;j++) {
            points(i,j) = ChVector3d(i*0.5-1.,j*.25,i*j*.125);
            weights(i,j) = (i+j+1)*.5;
        }
    }
    ChVectorDynamic<> ku(7), kv(5);
    ku << -3,-3,-3,-1,1,1,1;
    kv << 2,2,5,8,8;
    ChSurfaceNurbs surface;
    std::cout << std::setprecision(17);
    for (int k=0;k<3;k++) {
        if (k==1) {
            surface.Setup(2,1,points,&ku,&kv,&weights);
            surface.SetWireframe(true);
        } else if (k==2) {
            surface.Points()(1,1) = ChVector3d(.125,-.625,.875);
            surface.Weights()(1,1) = 4.25;
        }
        auto name = "nurbs-archive-" + std::to_string(k) + ".json";
        auto copy = roundtrip(argv[1],argv[2],name,surface);
        std::unique_ptr<ChSurfaceNurbs> clone(copy.Clone());
        for (double u : {0.,.125,.5,.625,1.}) {
            for (double v : {0.,.25,.5,.75,1.}) {
                double a = clone->ComputeKnotUfromU(u);
                double b = clone->ComputeKnotVfromV(v);
                std::cout << k << ',' << clone->GetOrder_u() << ',' << clone->GetOrder_v()
                          << ',' << clone->Points().rows() << ',' << clone->Points().cols()
                          << ',' << clone->IsWireframe() << ',' << u << ',' << v << ',' << a << ',' << b
                          << ',' << clone->ComputeUfromKnotU(a) << ',' << clone->ComputeVfromKnotV(b);
                xyz(clone->Evaluate(u,v));
                xyz(clone->GetNormal(u,v));
                std::cout << '\n';
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" "${3:-$tmp}" >"$out/nurbs-archive.csv"
for name in nurbs-archive-{0..2}.json; do
    cmp "$tmp/$name" "$tmp/copy-$name"
    sed 's/[[:blank:]]*$//' "$tmp/$name" >"$out/$name"
done
