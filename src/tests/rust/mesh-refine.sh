#!/usr/bin/env bash
# bash mesh-refine.sh BUILD OUT
# case, pass, threshold, vertex/face/mark counts, total area, min angle (rad),
# positions, faces, next marks, interpolated scalar field.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/mesh-refine.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace chrono;
using Mesh = ChTriangleMeshConnected;

struct Metric : Mesh::ChRefineEdgeCriterion {
    double ComputeLength(int a, int b, Mesh* m) override {
        if (a >= b) throw std::runtime_error("Expected canonical edge");
        auto d = m->GetCoordsVertices()[b] - m->GetCoordsVertices()[a];
        return ChVector3d(2*d.x()+d.y(), .25*d.y(), d.z()).Length();
    }
};

void run(int id) {
    Mesh mesh;
    auto& p = mesh.GetCoordsVertices();
    auto& f = mesh.GetIndicesVertices();
    p = {{0,0,0},{1,0,0},{0,1,0},{id==1 ? 1. : 2.,1,0}};
    f = {{0,1,2},{1,3,2}};
    std::vector<int> marks{0};
    if (id==0) { marks={1}; }
    if (id==1 || id==4) marks.push_back(1);
    Metric metric;
    std::vector<double> field{0,1,4,9};
    std::vector<std::vector<double>*> sd{&field};
    std::vector<std::vector<int>*> si;
    std::vector<std::vector<bool>*> sb;
    std::vector<std::vector<ChVector3d>*> sv;
    double threshold = id==0 ? 2. : .4;
    for (int pass=0;pass<(id>=3 ? 3 : 1);++pass) {
        mesh.RefineMeshEdges(marks,threshold,id==4 ? &metric : nullptr,nullptr,sd,si,sb,sv);
        double area = 0, angle = 4;
        for (auto face : f) {
            for (int i=0; i<3; ++i) {
                auto a=p[face[(i+1)%3]]-p[face[i]];
                auto b=p[face[(i+2)%3]]-p[face[i]];
                double cross=a.Cross(b).Length();
                if (!(cross>0)) throw std::runtime_error("Collapsed triangle");
                if (!i) area += cross*.5;
                angle = std::min(angle, std::atan2(cross,a.Dot(b)));
            }
        }
        std::cout << id << ',' << pass << ',' << threshold << ',' << p.size() << ',' << f.size()
                  << ',' << marks.size() << ',' << area << ',' << angle;
        for (auto v:p) std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        for (auto v:f) std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        for (int i:marks) std::cout << ',' << i;
        for (double x:field) std::cout << ',' << x;
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int i=0;i<5;++i) run(i);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
timeout 10 "$tmp/reference" > "$out/mesh-refine.csv"
