#!/usr/bin/env bash
# bash line-poly.sh BUILD OUT [REWRITE_DIR]
# Export open and closed paths and optionally verify portable rewrites.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/line-poly.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChLinePoly.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
template<class T>
void save(const std::string& path, T& line) {
    std::ofstream out(path);
    if (!out) throw std::runtime_error("write line");
    ChArchiveOutJSON archive(out);
    archive << CHNVP(line);
}
template<class T>
void roundtrip(const std::string& out, const std::string& in, const std::string& name, T line) {
    save(out + "/" + name, line);
    std::ifstream input(in + "/" + name);
    if (!input) throw std::runtime_error("read line");
    T copy;
    ChArchiveInJSON archive(input);
    archive >> CHNVP(copy, "line");
    save(out + "/copy-" + name, copy);
}
void xyz(const ChVector3d& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}
int main(int argc, char** argv) {
    if (argc != 3) return 1;
    std::cout << std::setprecision(17);
    for (int n : {1,2,4,5}) {
        for (bool closed : {false,true}) {
            ChLinePoly source(n);
            source.SetClosed(closed);
            source.SetComplexity(45);
            const ChVector3d vertices[] = {{1,0,-1},{-2,.5,0},{-2,.5,0},{2,3,4},{.375,1,2}};
            for (int i=0; i<n; ++i)
                if (!source.SetPoint(i,vertices[i])) return 2;
            if (source.SetPoint(n,VNULL) || source.GetPoint(n) != VNULL) return 3;
            std::unique_ptr<ChLinePoly> line(source.Clone());
            if (n==5)
                roundtrip(argv[1], argv[2], closed ? "line-poly-closed.json" : "line-poly-open.json",*line);
            source.SetPoint(0,VNULL);
            for (double u : {-.75,0.,.125,.25,.4,.5,.6,.75,.875,1.,1.25}) {
                std::cout << n << ',' << closed << ',' << u << ',' << line->GetDegree()
                          << ',' << line->GetComplexity() << ',' << line->Length(7);
                xyz(line->Evaluate(u));
                xyz(line->GetTangent(u));
                double nearest = 0;
                bool converged = line->FindNearestLinePoint({u,.2,-.5},nearest,0.,2e-5);
                std::cout << ',' << nearest << ',' << converged << '\n';
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$tmp" "${3:-$tmp}" >"$out/line-poly.csv"
for name in line-poly-open.json line-poly-closed.json; do
    cmp "$tmp/$name" "$tmp/copy-$name"
    sed 's/[[:blank:]]*$//' "$tmp/$name" >"$out/$name"
done
