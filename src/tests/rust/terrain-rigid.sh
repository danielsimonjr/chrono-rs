#!/usr/bin/env bash
# Usage: bash src/tests/rust/terrain-rigid.sh BUILD OUT (shared Chrono_core)
# Headerless terrain-rigid.csv from FlatTerrain.cpp and RigidTerrain.cpp.
# Query rows (14 columns): scene, index, location xyz, FindPoint hit flag,
# then GetProperties height, point xyz, normal xyz and friction.
# Scene 0 is FlatTerrain. Scene 1 holds box patches, scene 2 a Wavefront mesh
# patch (halfround_100mm.obj) above a box, scene 3 a height-map patch from bump64.bmp.
# Scene 4 loads terrain/RigidObstacle2.json (a box and the half-round mesh).
# Scene 5 is the half-round mesh alone with a 2 cm sweep-sphere radius.
# Scene 6 is the half-round mesh rolled 5 degrees about X, then pitched -3
# degrees about Y, so that the ray leaves the vertical in the mesh frame.
# Scene 3 also writes the 16-bit gray levels that STB returns: a row (3, -1000, range,
# width, height), then one row (3, -1 - iy, Gray(0, iy) ... Gray(w-1, iy))
# per image row.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/terrain-rigid.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The adapter uses only core JSON helpers. Leave all executable statements intact.
sed 's@chrono_vehicle/utils/ChVehicleUtilsJSON.h@chrono/input_output/ChUtilsJSON.h@' \
    "$root/src/chrono_vehicle/terrain/RigidTerrain.cpp" > "$tmp/RigidTerrain.cpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/core/ChRotation.h"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
#include "chrono_vehicle/terrain/FlatTerrain.cpp"
#include "RigidTerrain.cpp"
#include "chrono_thirdparty/stb/stb_image.cpp"

using namespace chrono;
using namespace chrono::vehicle;

std::ofstream out;

void Query(int scene, int& k, const ChTerrain& t, ChVector3d loc, bool hit) {
    ChVector3d p, n;
    double h;
    float mu;
    t.GetProperties(loc, p, h, n, mu);
    if (t.GetHeight(loc) != h || !(t.GetNormal(loc) == n) || !(t.GetPoint(loc) == p) ||
        t.GetCoefficientFriction(loc) != mu)
        throw std::runtime_error("inconsistent terrain queries");
    out << scene << ',' << k++ << ',' << loc.x() << ',' << loc.y() << ',' << loc.z() << ',' << hit << ',' << h
        << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << n.x() << ',' << n.y() << ',' << n.z() << ','
        << double(mu) << '\n';
}

void Rigid(int scene, int& k, const RigidTerrain& t, ChVector3d loc) {
    ChVector3d p, n;
    double h;
    float mu;
    Query(scene, k, t, loc, t.FindPoint(loc, p, h, n, mu));
}

std::shared_ptr<ChContactMaterialNSC> Material(float mu) {
    auto m = chrono_types::make_shared<ChContactMaterialNSC>();
    m->SetFriction(mu);
    return m;
}

int main(int, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    out.open(argv[2]);
    out << std::setprecision(17);
    {
        FlatTerrain flat(0.3, 0.7f);
        int k = 0;
        for (ChVector3d loc : {ChVector3d(0, 0, 0), ChVector3d(-12.5, 3.25, 7), ChVector3d(1e3, -2e3, -4)})
            Query(0, k, flat, loc, true);
    }
    {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        t.AddPatch(Material(0.9f), ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 20, 10);
        t.AddPatch(Material(0.5f), ChCoordsys<>(ChVector3d(12, 3, 0.4), QuatFromAngleZ(0.5) * QuatFromAngleY(-0.08)), 8,
                   4, 0.5);
        // Same height as patch A where they overlap: the first patch wins the tie.
        t.AddPatch(Material(0.3f), ChCoordsys<>(ChVector3d(-6, -3, 0), QUNIT), 6, 3, 1, true, 1.5);
        t.Initialize();
        int k = 0;
        for (double x = -15; x <= 25; x += 1.7)
            for (double y = -8; y <= 8; y += 1.3)
                Rigid(1, k, t, ChVector3d(x, y, 2 - 0.05 * x));
        // Patch edges: exactly on the boundary of A and of the tie patch.
        for (ChVector3d loc : {ChVector3d(10, 5, 1), ChVector3d(-10, -5, 1), ChVector3d(-3, -1.5, 1),
                               ChVector3d(10.0000001, 0, 1), ChVector3d(-9, -4.5, -3)})
            Rigid(1, k, t, loc);
    }
    {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        t.AddPatch(Material(0.45f), ChCoordsys<>(ChVector3d(0, 0, -0.1), QUNIT), 30, 30);
        const ChFrame<> pose(ChVector3d(3, -2, 0.25), QuatFromAngleZ(0.4));
        t.AddPatch(Material(0.6f), pose.GetCoordsys(), GetVehicleDataFile("terrain/meshes/halfround_100mm.obj"));
        t.Initialize();
        sys.DoStepDynamics(1e-3);
        int k = 0;
        std::vector<double> xs;
        for (double x = -12; x <= 52; x += 2.9)
            xs.push_back(x);
        for (double x = 24.8; x <= 25.25; x += 0.013)
            xs.push_back(x);
        for (double x : xs)
            for (double y : {-3.2, -2.9, -1.1, 0.4, 2.7, 3.1})
                Rigid(2, k, t, pose.TransformPointLocalToParent(ChVector3d(x, y, 1.5)));
        // Below the mesh the downward ray misses it and the box below wins.
        for (double x = 24.9; x <= 25.1; x += 0.05)
            Rigid(2, k, t, pose.TransformPointLocalToParent(ChVector3d(x, 0.5, 0.05)));
    }
    {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        const std::string bmp = GetVehicleDataFile("terrain/height_maps/bump64.bmp");
        t.AddPatch(Material(0.75f), ChCoordsys<>(ChVector3d(1, 2, 0.2), QuatFromAngleZ(-0.3)), bmp, 30, 20, -0.5, 1.5);
        t.Initialize();
        sys.DoStepDynamics(1e-3);
        STB img;
        if (!img.ReadFromFile(bmp, 1))
            throw std::runtime_error("cannot read the height map");
        out << 3 << ',' << -1000 << ',' << img.GetRange() << ',' << img.GetWidth() << ',' << img.GetHeight() << '\n';
        for (int iy = 0; iy < img.GetHeight(); iy++) {
            out << 3 << ',' << -1 - iy;
            for (int ix = 0; ix < img.GetWidth(); ix++)
                out << ',' << img.Gray(ix, iy);
            out << '\n';
        }
        int k = 0;
        for (double x = -16; x <= 18; x += 0.61)
            for (double y = -10; y <= 14; y += 0.83)
                Rigid(3, k, t, ChVector3d(x, y, 5));
        // Below the lowest vertex and outside the image.
        for (ChVector3d loc : {ChVector3d(1, 2, -0.4), ChVector3d(1, 2, -0.31), ChVector3d(40, 2, 5)})
            Rigid(3, k, t, loc);
    }
    {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys, GetVehicleDataFile("terrain/RigidObstacle2.json"));
        t.Initialize();
        sys.DoStepDynamics(1e-3);
        int k = 0;
        for (double x = 95; x <= 165; x += 0.83)
            for (double y : {-3.5, -1.2, 0.0, 2.9})
                Rigid(4, k, t, ChVector3d(x, y, 2));
        for (double x = 134.88; x <= 135.12; x += 0.011)
            Rigid(4, k, t, ChVector3d(x, 0.7, 2));
    }
    {
        // Scene 5: the half-round mesh alone with a 2 cm sweep-sphere radius.
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        const ChFrame<> pose(ChVector3d(-1, 1, 0.1), QuatFromAngleZ(-0.7));
        t.AddPatch(Material(0.65f), pose.GetCoordsys(), GetVehicleDataFile("terrain/meshes/halfround_100mm.obj"), true,
                   0.02);
        t.Initialize();
        sys.DoStepDynamics(1e-3);
        int k = 0;
        for (double x = 24.6; x <= 25.4; x += 0.023)
            for (double y : {-1.0, 0.3})
                Rigid(5, k, t, pose.TransformPointLocalToParent(ChVector3d(x, y, 1.5)));
        for (double x : {-60.0, 0.0, 49.0})
            Rigid(5, k, t, pose.TransformPointLocalToParent(ChVector3d(x, 0.3, 1.5)));
    }
    {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain t(&sys);
        const ChFrame<> pose(ChVector3d(2, -1, 0.3), QuatFromAngleX(5 * CH_DEG_TO_RAD) * QuatFromAngleY(-3 * CH_DEG_TO_RAD));
        t.AddPatch(Material(0.35f), pose.GetCoordsys(), GetVehicleDataFile("terrain/meshes/halfround_100mm.obj"));
        t.Initialize();
        sys.DoStepDynamics(1e-3);
        int k = 0;
        for (double x = 24.6; x <= 25.4; x += 0.023)
            for (double y : {-2.6, 0.3, 1.7})
                Rigid(6, k, t, pose.TransformPointLocalToParent(ChVector3d(x, y, 1.5)));
        for (double x : {-40.0, 10.0, 45.0})
            Rigid(6, k, t, pose.TransformPointLocalToParent(ChVector3d(x, 2.2, 1.5)));
    }
    if (!out)
        throw std::runtime_error("cannot write the table");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" -isystem "$yaml" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root" "$out/terrain-rigid.csv"
