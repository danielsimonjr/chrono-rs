#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-random-surface.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-random-surface.csv from RandomSurfaceTerrain.cpp. Nine
# columns per row: case, kind, then
#   kind 0 summary: spectral line count, RMS, IRI (-1 when the FLAT preset
#          leaves it unset), FFT size, node count along X, friction;
#   kind 1 query:   index, x, y, height, normal xyz;
#   kind 2 mesh:    vertex index, vertex xyz, vertex normal xyz;
#   kind 3 curve:   point index, left xyz, right xyz.
# The engine is libstdc++'s std::default_random_engine (minstd_rand0).
# Cases 40 to 46 call the correlated overloads on fresh objects whose stored
# unevenness and waviness equal the arguments: the documented behaviour.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/terrain-random-surface.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/core/ChBezierCurve.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
// Read the private spectrum size and mesh, and seed the members that the
// correlated Initialize overload reads before any assignment.
#define private public
#include "chrono_vehicle/terrain/RandomSurfaceTerrain.cpp"
#undef private

using namespace chrono;
using namespace chrono::vehicle;
using Surface = RandomSurfaceTerrain::SurfaceType;
constexpr auto kNone = RandomSurfaceTerrain::VisualisationType::NONE;

std::ofstream out;

void Row(int c, int kind, double i, ChVector3d a, ChVector3d b) {
    out << c << ',' << kind << ',' << i << ',' << a.x() << ',' << a.y() << ',' << a.z() << ',' << b.x() << ','
        << b.y() << ',' << b.z() << '\n';
}

void Dump(int c, RandomSurfaceTerrain& t, bool iri_set) {
    double iri = iri_set ? t.GetIRI() : -1.0;
    Row(c, 0, double(t.m_ck.size()), ChVector3d(t.GetRMS(), iri, t.m_Nfft),
        ChVector3d(t.m_nx, t.GetCoefficientFriction(ChVector3d(1, 0, 0)), 0));
    const double xmax = t.m_xmax, ymin = t.m_ymin, ymax = t.m_ymax;
    std::vector<double> xs{-0.5, 0.0, 0.05, 0.1, 0.37, 1.0, 4.04, 0.13 * xmax, 0.5 * xmax + 0.031, 0.77 * xmax,
                           xmax - 0.03, xmax - 1e-7, xmax, xmax + 0.2};
    std::vector<double> ys{ymin - 0.1, ymin, ymin + 0.1, ymin + 0.2, -0.35, -0.2, -0.07, 0.0,
                           0.13, 0.2, ymax - 0.2, ymax - 0.05, ymax, ymax + 0.3};
    int k = 0;
    for (double x : xs)
        for (double y : ys) {
            ChVector3d p(x, y, 0.4);
            ChVector3d n = t.GetNormal(p);
            Row(c, 1, k++, ChVector3d(x, y, t.GetHeight(p)), n);
        }
    t.GenerateMesh();
    auto& v = t.m_mesh->GetCoordsVertices();
    auto& nv = t.m_mesh->GetCoordsNormals();
    for (size_t i = 0; i < v.size(); i += (i + 1 == v.size() || v.size() < 200) ? 1 : 97)
        Row(c, 2, double(i), v[i], nv[i]);
    if (v.size() > 1)
        Row(c, 2, double(v.size() - 1), v.back(), nv.back());
    auto& f = t.m_mesh->GetIndicesVertices();
    Row(c, 2, -1.0, ChVector3d(double(v.size()), double(f.size()), f.back().x()),
        ChVector3d(f.back().y(), f.back().z(), f[f.size() / 2].x()));
    t.GenerateCurves();
    unsigned int np = t.m_road_left->GetNumPoints();
    for (unsigned int i = 0; i < np; i += (i + 1 == np || np < 100) ? 1 : 31)
        Row(c, 3, double(i), t.m_road_left->GetPoint(i), t.m_road_right->GetPoint(i));
    Row(c, 3, double(np - 1), t.m_road_left->GetPoint(np - 1), t.m_road_right->GetPoint(np - 1));
}

int main(int, char** argv) {
    out.open(argv[1]);
    out << std::setprecision(17);
    ChSystemNSC sys;
    const double lengths[] = {300.0, 120.0, 75.5, 40.0, 8.6, 12.0, 31.25};
    const double widths[] = {5.0, 3.3, 0.3, 7.9, 4.0};
    const double heights[] = {0.0, 0.25, -1.5};
    const float frictions[] = {0.8f, 0.55f, 1.1f};
    const double tracks[] = {2.0, 1.6, 2.4};
    int c = 0;
    // Every preset, fresh object each time.
    for (int s = 0; s <= 18; s++, c++) {
        RandomSurfaceTerrain t(&sys, lengths[s % 7], widths[s % 5], heights[s % 3], frictions[s % 3]);
        t.Initialize(Surface(s), tracks[s % 3], kNone);
        Dump(c, t, s != 0);
    }
    // Unevenness overload without correlation, through every ISO class and both clamps.
    const double uneven[] = {0.5e-6, 1e-6, 2e-6, 3e-6, 1e-5, 5e-5, 2e-4, 1e-3, 4e-3, 9e-3, 2e-2};
    const double wavy[] = {2.0, 1.5, 2.5, 3.0};
    for (int i = 0; i < 11; i++, c++) {
        RandomSurfaceTerrain t(&sys, lengths[(i + 2) % 7], widths[(i + 1) % 5], heights[i % 3]);
        t.Initialize(uneven[i], wavy[i % 4], tracks[i % 3], false, kNone);
        Dump(c, t, true);
    }
    // IRI overload without correlation, and correlated classes F to H which ignore correlation.
    {
        RandomSurfaceTerrain t(&sys, 60.0, 4.0, 0.1);
        t.Initialize(3.0, 1.8, false, kNone);
        Dump(c++, t, true);
    }
    {
        RandomSurfaceTerrain t(&sys, 45.0, 3.0);
        t.Initialize(1e-3, 2.0, 2.0, true, kNone);
        Dump(c++, t, true);
    }
    // Compiled behaviour only: the correlated overload reads the stored
    // unevenness and waviness, and repeated generation appends spectral lines.
    {
        RandomSurfaceTerrain t(&sys, 50.0, 5.0, 0.2);
        t.Initialize(7e-6, 2.2, 2.0, false, kNone);
        t.Initialize(3e-6, 1.8, 1.7, true, kNone);
        Dump(c++, t, true);
    }
    {
        RandomSurfaceTerrain t(&sys, 40.0, 4.0);
        t.Initialize(Surface::ISO8608_C_NOCORR, 2.0, kNone);
        t.Initialize(Surface::ISO8608_B_CORR, 1.5, kNone);
        Dump(c++, t, true);
    }
    // Correlated classes A to E at their upper limits, compiled behaviour: the
    // uncorrelated call stores the unevenness and waviness that the correlated
    // call reads, and the spectral lines of both calls add up.
    const double limits[] = {2e-6, 8e-6, 32e-6, 128e-6, 512e-6};
    for (int i = 0; i < 5; i++, c++) {
        RandomSurfaceTerrain t(&sys, 30.0 + 7 * i, 4.0, 0.05 * i);
        t.Initialize(limits[i], 2.0 + 0.1 * i, tracks[i % 3], false, kNone);
        t.Initialize(limits[i], 2.0 + 0.1 * i, tracks[(i + 1) % 3], true, kNone);
        Dump(c, t, true);
    }
    // Correlated IRI overload (class A) after a class B generation.
    {
        RandomSurfaceTerrain t(&sys, 55.0, 4.0);
        t.Initialize(4e-6, 2.3, 1.9, false, kNone);
        t.Initialize(2.5, 1.9, true, kNone);
        Dump(c++, t, true);
    }
    // A fresh object whose stored unevenness and waviness equal the arguments
    // of the correlated call: the compiled class then follows its documented
    // arguments with one spectrum. Classes A (from the lower clamp) to E with
    // waviness 2.5, then the IRI overload in classes B and E.
    const double fresh[] = {0.5e-6, 3e-6, 2e-5, 1e-4, 4e-4};
    for (int i = 0; i < 5; i++, c++) {
        RandomSurfaceTerrain t(&sys, 33.2, 2.6, -0.4, 0.6f);
        t.m_unevenness = std::max(fresh[i], 1e-6);
        t.m_waviness = 2.5;
        t.Initialize(fresh[i], 2.5, tracks[(i + 2) % 3], true, kNone);
        Dump(c, t, true);
    }
    for (double iri : {6.0, 30.0}) {
        RandomSurfaceTerrain t(&sys, 27.9, 0.3, 1.5, 0.9f);
        t.m_unevenness = std::pow(iri / 2.21, 2) * 1.0e-6;
        t.m_waviness = 2.0;
        t.Initialize(iri, 2.2, true, kNone);
        Dump(c++, t, true);
    }
    if (!out)
        throw std::runtime_error("cannot write the table");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/terrain-random-surface.csv"
