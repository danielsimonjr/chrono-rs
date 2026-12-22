#!/usr/bin/env bash
# Usage: bash utils-samplers.sh BUILD OUT
# Writes OUT/utils-samplers.csv from the real utils::ChGridSampler and utils::ChHCPSampler
# (double precision), 17 digits, no header. Rows by kind:
#   0,case,sampler,volume,cx,cy,cz,a,b,c,sx,sy,sz   input: sampler 0 grid, 1 HCP; volume
#       0 box (a,b,c half sizes), 1 sphere (a radius), 2/3/4 cylinder along X/Y/Z
#       (a radius, b half height); separation sx,sy,sz (the HCP sampler uses sx)
#   1,case,count                                     number of points
#   2,case,index,x,y,z                               the points in sampler order
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-samplers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <vector>
#include "chrono/utils/ChUtilsSamplers.h"

using namespace chrono;
using namespace chrono::utils;

struct Case {
    int sampler, volume;
    ChVector3d center, size, sep;
};

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d c0(0, 0, 0), c1(0.3, -1.7, 2.25);
    std::vector<Case> cases = {
        {0, 0, c1, {1, 0.5, 0.25}, {0.2, 0.2, 0.2}},
        {0, 0, c0, {1, 0.5, 0.25}, {0.3, 0.15, 0.7}},      // uneven spacing, single Z layer
        {0, 0, c1, {0.4, 0.4, 0}, {0.1, 0.1, 0.1}},        // flat box
        {0, 1, c1, {0.5, 0, 0}, {0.1, 0.1, 0.1}},
        {0, 1, c0, {2.5, 0, 0}, {0.5, 0.5, 0.5}},          // points on the sphere
        {0, 2, c1, {0.5, 0.3, 0}, {0.1, 0.1, 0.1}},
        {0, 3, c0, {1.5, 1.0, 0}, {0.25, 0.25, 0.25}},     // boundary points on the radius
        {0, 4, c1, {0.35, 0.2, 0}, {0.07, 0.07, 0.07}},
        {0, 4, c0, {3, 0, 0}, {0.6, 0.6, 0.6}},            // disk
        {0, 0, c0, {0.01, 0.01, 0.01}, {1, 1, 1}},          // one point at the center
        {0, 2, c0, {0.7, 0.9, 0}, {0.1, 0.35, 0.35}},
        {1, 0, c1, {1, 0.5, 0.25}, {0.2, 0, 0}},
        {1, 0, c0, {0.5, 0.5, 0.5}, {0.1, 0, 0}},
        {1, 1, c1, {0.5, 0, 0}, {0.1, 0, 0}},
        {1, 2, c0, {0.4, 0.6, 0}, {0.13, 0, 0}},
        {1, 3, c1, {0.4, 0.6, 0}, {0.13, 0, 0}},
        {1, 4, c0, {1.0, 0.5, 0}, {0.25, 0, 0}},
        {1, 0, c0, {0.01, 0.01, 0.01}, {1, 0, 0}},
    };
    for (size_t id = 0; id < cases.size(); id++) {
        const auto& k = cases[id];
        std::cout << "0," << id << ',' << k.sampler << ',' << k.volume << ',' << k.center.x() << ','
                  << k.center.y() << ',' << k.center.z() << ',' << k.size.x() << ',' << k.size.y() << ','
                  << k.size.z() << ',' << k.sep.x() << ',' << k.sep.y() << ',' << k.sep.z() << '\n';
        std::vector<ChVector3d> pts;
        auto run = [&](ChSampler<double>& s) {
            switch (k.volume) {
                case 0: return s.SampleBox(k.center, k.size);
                case 1: return s.SampleSphere(k.center, k.size.x());
                case 2: return s.SampleCylinderX(k.center, k.size.x(), k.size.y());
                case 3: return s.SampleCylinderY(k.center, k.size.x(), k.size.y());
                default: return s.SampleCylinderZ(k.center, k.size.x(), k.size.y());
            }
        };
        if (k.sampler == 0) {
            ChGridSampler<double> s(k.sep);
            pts = run(s);
        } else {
            ChHCPSampler<double> s(k.sep.x());
            pts = run(s);
        }
        std::cout << "1," << id << ',' << pts.size() << '\n';
        for (size_t i = 0; i < pts.size(); i++)
            std::cout << "2," << id << ',' << i << ',' << pts[i].x() << ',' << pts[i].y() << ',' << pts[i].z() << '\n';
    }
    return 0;
}
CPP
"$compiler" -std=c++17 -g0 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/utils-samplers.csv"
