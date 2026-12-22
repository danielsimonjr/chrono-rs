#!/usr/bin/env bash
# bash nurbs-adaptive.sh BUILD OUT
# C++ marks by sampled chord deviation then calls Chrono longest-edge refinement.
# CSV case, tolerance, passes, error, area, vertex/face counts, UV+XYZ, faces.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/nurbs-adaptive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/geometry/ChSurfaceNurbs.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <vector>

using namespace chrono;
using Mesh = ChTriangleMeshConnected;

ChSurfaceNurbs surface(int id) {
    if (!id) return {};
    ChMatrixDynamic<ChVector3d> points(3,3);
    ChMatrixDynamic<> weights(3,3);
    for (int i=0; i<3; ++i) {
        for (int j=0; j<3; ++j) {
            if (id==1) {
                points(i,j) = ChVector3d(i==2 ? 0 : 1, i==0 ? 0 : 1, j*.5);
                weights(i,j) = i==1 ? std::sqrt(.5) : 1;
            } else {
                const bool corner = i==2 && j==2;
                points(i,j) = ChVector3d(i*.5, j*.5, corner ? 1 : 0);
                weights(i,j) = corner ? 1.5 : 1.;
            }
        }
    }
    return ChSurfaceNurbs(2,2,points,nullptr,nullptr,&weights);
}

void run(int id, double tolerance) {
    auto patch = surface(id);
    Mesh mesh;
    auto& p = mesh.GetCoordsVertices();
    auto& f = mesh.GetIndicesVertices();
    p = {{0,0,0},{1,0,0},{1,1,0},{0,1,0}};
    f = {{3,0,1},{1,2,3}};
    if (id==3) {
        // Seed same square annulus as the trim API, clockwise hole.
        p.insert(p.end(),{{.375,.375,0},{.375,.625,0},{.625,.625,0},{.625,.375,0}});
        f = {{3,0,4},{7,4,0},{3,4,5},{7,0,1},{2,3,5},{6,7,1},{2,5,6},{6,1,2}};
    }
    auto evaluate = [&](ChVector3d uv){return patch.Evaluate(uv.x(),uv.y());};
    std::vector<std::vector<double>*> sd;
    std::vector<std::vector<int>*> si;
    std::vector<std::vector<bool>*> sb;
    std::vector<std::vector<ChVector3d>*> sv;
    for (int pass=0;pass<=24;++pass) {
        std::vector<int> marks;
        std::vector<ChVector3d> xyz;
        for (auto uv:p) xyz.push_back(evaluate(uv));
        double worst=0,area=0;
        for (int i=0;i<int(f.size());++i) {
            int a=f[i].x(),b=f[i].y(),c=f[i].z();
            area += .5*(xyz[b]-xyz[a]).Cross(xyz[c]-xyz[a]).Length();
            double error=0;
            for (auto w : {ChVector3d(.5,.5,0),ChVector3d(.5,0,.5),ChVector3d(0,.5,.5),
                           ChVector3d(1./3,1./3,1./3),ChVector3d(.5,.25,.25),
                           ChVector3d(.25,.5,.25),ChVector3d(.25,.25,.5)}) {
                auto blend = [&](const auto& points){
                    return points[a]*w.x()+points[b]*w.y()+points[c]*w.z();
                };
                error = std::max(error,(evaluate(blend(p))-blend(xyz)).Length());
            }
            worst = std::max(error,worst);
            if (error>tolerance) marks.push_back(i);
        }
        if (marks.empty()) {
            std::cout << id << ',' << tolerance << ',' << pass << ',' << worst << ',' << area
                      << ',' << p.size() << ',' << f.size();
            for (size_t i=0;i<p.size();i++)
                std::cout << ',' << p[i].x() << ',' << p[i].y() << ',' << xyz[i].x() << ',' << xyz[i].y() << ',' << xyz[i].z();
            for (auto face:f) std::cout << ',' << face.x() << ',' << face.y() << ',' << face.z();
            std::cout << '\n';
            return;
        }
        mesh.RefineMeshEdges(marks,1e-100,nullptr,nullptr,sd,si,sb,sv);
    }
    throw std::runtime_error("Refinement limit");
}

int main(){
    std::cout << std::setprecision(17);
    run(0,1e-6);
    for (int id=1;id<=3;id++)
        for (double tol : {.08,.025,.009}) run(id,tol);
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
timeout 10 "$tmp/reference" > "$out/nurbs-adaptive.csv"
