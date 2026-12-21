#!/usr/bin/env bash
# bash core-vector3.sh BUILD OUT (shared Chrono_core)
# Vector rows contain a, b, scalar and the ChVector3d operations below.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vector3.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/core/ChVector3.h"
#include <iostream>
#include <iomanip>
#include <vector>
using namespace chrono;

void vector3(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    for (ChVector3d a : std::vector<ChVector3d>{{0,0,0},{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,-1},
             {-1,1,1},{1,-5,2},{.25,6.5,-.75},{2,3,4},{-7,0,0},{0,-1,1},{0,0,0.125}}) {
        for (ChVector3d b : std::vector<ChVector3d>{{1,1,1},{-2,2,-1},{2.25,-.5,.125}}) {
            for (double s : {-1.5,.125,1.0}) {
                std::cout << a.x() << ',' << a.y() << ',' << a.z();
                vector3(b);
                std::cout << ',' << s;
                for (auto v : {a+b,a-b,a*b,a/b,-a,a*s,a/s,Vmin(a,b),Vmax(a,b),a%b}) vector3(v);
                std::cout << ',' << (a^b) << ',' << a.Length() << ',' << a.Length2() << ',' << a.LengthInf();
                auto unit = a;
                std::cout << ',' << unit.Normalize();
                vector3(unit);
                vector3(a.GetOrthogonalVector());
                auto resized = a;
                resized.SetLength(s);
                vector3(resized);
                auto magnitude = a;
                magnitude.Abs();
                vector3(magnitude);
                std::cout << ',' << a.GetMaxComponent() << ',' << a.IsNull() << ',' << a.Equals(b)
                          << ',' << a.Equals(b,std::abs(s)) << ',' << (a<b) << ',' << (a<=b)
                          << ',' << (a>b) << ',' << (a>=b)
                          << ',' << VangleYZplane(unit) << ',' << VangleYZplaneNorm(unit) << ',' << VangleRX(a);
                vector3(VfromPolar<double>(s,b.y()));
                std::cout << '\n';
            }
        }
    }
}

CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/core-vector3.csv"
