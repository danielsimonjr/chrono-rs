#!/usr/bin/env bash
# Usage: bash utils-poisson.sh BUILD OUT
# Writes OUT/utils-poisson.csv from the real chrono/utils/ChUtilsSamplers.h, 17 digits, no header.
# Every case runs in double and in float (single 1). Rows by kind:
#   0,case,single,sampler,separation,ppi,seed,call,volume,cx,cy,cz,a,b,c   one Sample call of sampler
#       0 grid, 1 HCP, 2 Poisson disk (constructed for call 0, kept for later calls); seed -1 keeps
#       the engine of the constructor; volume 0 box (a, b, c half sizes), 1 sphere (radius a),
#       2/3/4 cylinder along X/Y/Z (radius a, half height b)
#   1,case,compiled,count,state   number of points and the engine value after the call; compiled is 1
#       where the compiled behaviour differs from the documented one: a later call of a Poisson disk sampler,
#       whose grid still holds earlier points, and a Y cylinder thinner than the separation
#   2,case,index,x,y,z   the points in sampler order
#   3,case,single,cx,cy,cz,hx,hy,hz,diameter,padding   ChPDLayerSamplerBox, followed by its rows 1 and 2
#   4,single,seed,mean,stdev,min,max,values...   sampleTruncatedDist
#   5,sampler,before,after   GetSeparation around SetSeparation(0.5), and the sum of the x of the points after it
#   6,dimx,dimy,dimz,cell[5][x,y,z,empty],outside   ChPDGrid after two SetCellPoint and a Resize
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/utils-poisson.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include "chrono/utils/ChUtilsSamplers.h"
using namespace chrono;
using namespace chrono::utils;

struct Call {
    int volume;
    ChVector3d center, size;
};
struct Case {
    int sampler, ppi;
    double separation;
    long seed;
    std::vector<Call> calls;
};
int id = 0;

template <class T>
void points(const std::vector<ChVector3<T>>& p, bool compiled) {
    std::ostringstream state;
    state << rengine();
    std::cout << "1," << id << ',' << compiled << ',' << p.size() << ',' << state.str() << '\n';
    for (size_t i = 0; i < p.size(); i++)
        std::cout << "2," << id << ',' << i << ',' << p[i].x() << ',' << p[i].y() << ',' << p[i].z() << '\n';
}

template <class T>
void sample(const Case& k) {
    std::unique_ptr<ChSampler<T>> s;
    const T sep = (T)k.separation;
    if (k.sampler == 0) s = std::make_unique<ChGridSampler<T>>(sep);
    if (k.sampler == 1) s = std::make_unique<ChHCPSampler<T>>(sep);
    if (k.sampler == 2) {
        auto p = std::make_unique<ChPDSampler<T>>(sep, k.ppi);
        if (k.seed >= 0) p->SetRandomEngineSeed((unsigned)k.seed);
        s = std::move(p);
    }
    int call = 0;
    for (auto& c : k.calls) {
        std::cout << "0," << id << ',' << (sizeof(T) == 4) << ',' << k.sampler << ',' << k.separation << ',' << k.ppi << ','
                  << k.seed << ',' << call << ',' << c.volume << ',' << c.center.x() << ',' << c.center.y() << ','
                  << c.center.z() << ',' << c.size.x() << ',' << c.size.y() << ',' << c.size.z() << '\n';
        const ChVector3<T> center(c.center), size(c.size);
        std::vector<ChVector3<T>> p;
        if (c.volume == 0) p = s->SampleBox(center, size);
        if (c.volume == 1) p = s->SampleSphere(center, size.x());
        if (c.volume == 2) p = s->SampleCylinderX(center, size.x(), size.y());
        if (c.volume == 3) p = s->SampleCylinderY(center, size.x(), size.y());
        if (c.volume == 4) p = s->SampleCylinderZ(center, size.x(), size.y());
        points(p, k.sampler == 2 && (call > 0 || (c.volume == 3 && c.size.x() < k.separation)));
        call++;
    }
    id++;
}

template <class T>
void layers(const ChVector3d& center, const ChVector3d& half, double diameter, double padding) {
    std::cout << "3," << id << ',' << (sizeof(T) == 4) << ',' << center.x() << ',' << center.y() << ',' << center.z() << ','
              << half.x() << ',' << half.y() << ',' << half.z() << ',' << diameter << ',' << padding << '\n';
    points(ChPDLayerSamplerBox<T>(ChVector3<T>(center), ChVector3<T>(half), (T)diameter, (T)padding), false);
    id++;
}

template <class T>
void truncated(unsigned seed, double mean, double stdev, double lo, double hi) {
    std::normal_distribution<T> d((T)mean, (T)stdev);
    rengine().seed(seed);
    std::cout << "4," << (sizeof(T) == 4) << ',' << seed << ',' << mean << ',' << stdev << ',' << lo << ',' << hi;
    for (int i = 0; i < 40; i++) std::cout << ',' << sampleTruncatedDist<T>(d, (T)lo, (T)hi);
    std::cout << '\n';
}

template <class S>
void separation(int code) {
    S s(0.25);
    const double before = s.GetSeparation();
    s.SetSeparation(0.5);
    double sum = 0;
    for (auto& p : s.SampleBox(ChVector3d(1, 0, 0), ChVector3d(1, 1, 1))) sum += p.x();
    std::cout << "5," << code << ',' << before << ',' << s.GetSeparation() << ',' << sum << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChVector3d o(0, 0, 0), c(0.3, -1.7, 2.25);
    const std::vector<Case> cases = {
        {2, 30, 0.35, -1, {{0, c, {1, 0.8, 0.6}}}},
        {2, 30, 0.35, 42, {{1, c, {1, 0, 0}}}},
        {2, 30, 0.3, 7, {{2, c, {0.6, 0.9, 0}}}},
        {2, 30, 0.3, 7, {{3, o, {0.6, 0.9, 0}}}},
        {2, 30, 0.3, 7, {{4, c, {0.6, 0.9, 0}}}},
        {2, 30, 0.2, 1, {{0, c, {1.5, 1, 0}}}},     // planes across Z, Y and X
        {2, 30, 0.2, 1, {{0, c, {1.5, 0.1, 1}}}},
        {2, 30, 0.2, 1, {{0, c, {0.1, 1.5, 1}}}},
        {2, 30, 0.2, 5, {{4, o, {1.2, 0, 0}}}},     // disk
        {2, 5, 0.35, 3, {{0, o, {1, 1, 1}}}},       // fewer attempts
        {2, 30, 0.5, 9, {{0, o, {0.1, 0.1, 0.1}}}}, // one point
        {2, 30, 0.35, 11, {{0, o, {1, 1, 0.7}}, {0, {3, 0, 0}, {1, 1, 0.7}}}},    // second call far from the first
        {2, 30, 0.35, 11, {{0, o, {1, 1, 0.7}}, {0, {0.2, 0, 0}, {1, 0.9, 0.7}}}},  // overlapping the first
        {2, 30, 0.2, 5, {{3, o, {0.15, 1, 0}}}},    // Y cylinder thinner than the separation
        {0, 30, 0.31, -1, {{0, c, {1, 0.5, 0.25}}, {1, c, {0.8, 0, 0}}}},
        {1, 30, 0.31, -1, {{0, c, {1, 0.5, 0.25}}, {4, c, {0.8, 0.4, 0}}}},
    };
    for (auto& k : cases) sample<double>(k);
    for (auto& k : cases) sample<float>(k);
    layers<double>(c, ChVector3d(0.8, 0.6, 0.35), 0.2, 1.02);
    layers<float>(c, ChVector3d(0.8, 0.6, 0.35), 0.2, 1.02);
    truncated<double>(0, 1, 0.5, 0.8, 1.6);
    truncated<float>(0, 1, 0.5, 0.8, 1.6);
    truncated<double>(12345, -2, 0.1, -3, -1);
    truncated<float>(12345, -2, 0.1, -3, -1);
    separation<ChGridSampler<double>>(0);
    separation<ChHCPSampler<double>>(1);
    separation<ChPDSampler<double>>(2);
    ChPDGrid<> grid;
    grid.Resize(3, 4, 5);
    grid.SetCellPoint(0, 0, 1, ChVector3d(1, 2, 3));
    grid.SetCellPoint(1, 2, 3, ChVector3d(4, 5, 6));
    grid.Resize(4, 5, 6);  // the values keep their place in the list, not in the grid
    std::cout << "6," << grid.GetDimX() << ',' << grid.GetDimY() << ',' << grid.GetDimZ();
    const int cells[5][3] = {{0, 0, 1}, {1, 2, 3}, {1, 0, 3}, {3, 4, 5}, {0, 0, 0}};
    for (auto& k : cells) {
        auto& p = grid.GetCellPoint(k[0], k[1], k[2]);
        std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << grid(k[0], k[1], k[2]).second;
    }
    std::cout << ',' << grid.IsCellEmpty(-1, 0, 0) << ',' << grid.IsCellEmpty(0, 5, 0) << '\n';
}
CPP
"$compiler" -std=c++17 -g0 -O2 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/utils-poisson.csv"
