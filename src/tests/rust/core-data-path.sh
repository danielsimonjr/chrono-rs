#!/usr/bin/env bash
# Usage: bash core-data-path.sh BUILD OUT
# All directory creation tests are confined to a fresh temporary working directory.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-data-path.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChBezierCurve.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <fstream>
#include <iomanip>
#include <stdexcept>
namespace fs = std::filesystem;
using namespace chrono;
int main() {
    std::ofstream paths("core-data-path.csv");
    auto emit = [&](const std::string& file) {
        paths << GetChronoDataPath() << ',' << file << ',' << GetChronoDataFile(file) << ','
              << GetChronoOutputPath() << ',' << GetChronoTestOutputPath() << '\n';
    };
    if (fs::exists("DEMO_OUTPUT") || fs::exists("TEST_OUTPUT")) return 1;
    emit("vehicle/paths/curve.txt");
    if (!fs::is_directory("DEMO_OUTPUT") || !fs::is_directory("TEST_OUTPUT")) return 2;
    SetChronoOutputPath("results/demo/");
    SetChronoTestOutputPath("results/test");
    if (fs::exists("results")) return 3;
    SetChronoDataPath("assets");
    emit("cube.obj");
    SetChronoDataPath("assets/");
    emit("/cube.obj");
    emit("../data/other");
    emit("");
    SetChronoDataPath("résultats/");
    emit("pièce 2.obj");
    SetChronoDataPath("");
    emit("one_facet.obj");
    if (!fs::is_directory("results/test") || !fs::is_directory("results/demo")) return 4;
    std::ofstream("file").close();
    if (!CreateOutputDirectory(std::string("x/y")) || !CreateOutputDirectory(fs::path("x/y")) ||
        CreateOutputDirectory(std::string("file")) || CreateOutputDirectory(fs::path("file/child")) ||
        CreateOutputDirectory(std::string())) return 5;
    SetChronoOutputPath("file/child");
    SetChronoTestOutputPath("file");
    SetChronoDataPath("data/");
    emit("testing/dem/one_facet.obj");
    auto path = ChBezierCurve::Read(GetChronoDataFile("vehicle/paths/curve.txt"));
    ChTriangleMeshConnected mesh;
    if (!mesh.LoadWavefrontMesh(GetChronoDataFile("testing/dem/one_facet.obj")) ||
        mesh.GetNumTriangles() != 1 || !path) return 6;
    auto face = mesh.GetTriangle(0);
    std::ofstream samples("core-data-samples.csv");
    samples << std::setprecision(17);
    samples << mesh.GetNumVertices() << ',' << mesh.GetNumTriangles() << ','
            << ChTriangle::CalcArea(face.p1, face.p2, face.p3) << '\n';
    for (int i=0; i<=12; ++i) {
        double t = i / 12.;
        auto p = path->Eval(t);
        samples << t << ',' << p.x() << ',' << p.y() << ',' << p.z() << '\n';
    }
    return (paths && samples) ? 0 : 7;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/probe.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
mkdir -p "$tmp/data/vehicle/paths" "$tmp/data/testing/dem"
cp "$root/data/vehicle/paths/curve.txt" "$tmp/data/vehicle/paths/"
cp "$root/data/testing/dem/one_facet.obj" "$tmp/data/testing/dem/"
(cd "$tmp" && ./probe)
cp "$tmp"/core-data-*.csv "$out/"
cp "$tmp/data/vehicle/paths/curve.txt" "$out/core-data-curve.txt"
cp "$tmp/data/testing/dem/one_facet.obj" "$out/core-data-facet.txt"
