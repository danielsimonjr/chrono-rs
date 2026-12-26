#!/usr/bin/env bash
# bash body-easy-archive.sh BUILD OUT [REWRITTEN_CHECKPOINT_DIR]
# JSON archives of systems with ChBodyEasy bodies (ChBodyEasy.h), before the first step and after step 8 of 16, and
# body-easy-archive.csv with the motion that follows.
# System 0 has the six classes that C++ reads back: it is read from the first archive, and again from the archive at
# step 8. Systems 1 and 2 have the two hulls. The compiled reader fails on their archives, which this script checks:
# ChBodyEasy.cpp:323 and :409 write the mesh of a hull as m_mesh, :330 and :416 read mesh. Their rows continue the
# system that wrote the archive.
# Rows: system, restart, step, time, then for each body the position, the rotation (WXYZ), the world velocity and
# angular velocity, the mass and the inertia (diagonal), and the reference position and rotation (of the center of mass
# for a class without a reference frame).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/body-easy-archive.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveJSON.h"

using namespace chrono;
using Points = std::vector<ChVector3d>;
constexpr double dt = 1. / 128;

void save(ChSystemNSC& sys, const std::string& file) {
    std::ofstream out(file);
    {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(sys);
    }
    out.close();
    if (!out)
        throw std::runtime_error("failed export");
}

void load(ChSystemNSC& sys, const std::string& file) {
    std::ifstream in(file);
    if (!in)
        throw std::runtime_error("missing input " + file);
    ChArchiveInJSON archive(in);
    archive >> CHNVP(sys);
}

void setup(ChSystemNSC& sys, int id) {
    sys.SetGravitationalAcceleration({.25, -.5, -2.});
    std::vector<std::shared_ptr<ChBody>> bodies;
    // The mass properties of the hull are exactly diagonal.
    Points octahedron{{1, 0, 0}, {-1, 0, 0}, {0, .5, 0}, {0, -.5, 0}, {0, 0, .25}, {0, 0, -.25}};
    Points wedge{{0, 0, 0}, {1, 0, 0}, {0, .5, 0}, {0, 0, .75}, {1, .5, .75}};
    auto hull = [&] { return std::make_shared<ChBodyEasyConvexHull>(octahedron, 1000, false, false); };
    auto auxiliary = [&] { return std::make_shared<ChBodyEasyConvexHullAuxRef>(wedge, 1000, false, false); };
    if (id == 0) {
        auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
        mesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, .5, 0}, {0, 0, .75}};
        mesh->GetIndicesVertices() = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
        bodies = {std::make_shared<ChBodyEasySphere>(.5, 1000, false, false),
                  std::make_shared<ChBodyEasyEllipsoid>(ChVector3d(1, .5, .25), 1000, false, false),
                  std::make_shared<ChBodyEasyCylinder>(ChAxis::Y, .5, 1, 1000, false, false),
                  std::make_shared<ChBodyEasyMesh>(mesh, 1000, true, false, false),
                  std::make_shared<ChBodyEasyBox>(1, .5, .25, 1000, false, false),
                  std::make_shared<ChBodyEasyClusterOfSpheres>(Points{{0, 0, 0}, {1, 0, 0}}, std::vector<double>{.5, .25}, 1000, false, false)};
    } else if (id == 1) {
        bodies = {hull(), auxiliary(), hull()};
    } else {
        bodies = {std::make_shared<ChBodyEasyBox>(1, .5, .25, 1000, false, false), auxiliary(), hull()};
    }
    for (size_t i = 0; i < bodies.size(); i++) {
        auto body = bodies[i];
        body->SetPos({double(i), 0., .25 * i});
        body->SetRot(QuatFromAngleY(.375) * QuatFromAngleX(.25 * (i + 1)));
        // After SetRot, which keeps the derivative of the quaternion.
        body->SetPosDt({.5, .25 * i, -.125});
        body->SetAngVelParent({.75, -1.25, .5});
        sys.AddBody(body);
    }
}

void step(ChSystemNSC& sys, int id, bool resume, int k) {
    if (!sys.DoStepDynamics(dt))
        throw std::runtime_error("integration failed");
    std::cout << id << ',' << resume << ',' << k << ',' << sys.GetChTime();
    auto vec = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    auto quat = [](const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); };
    for (const auto& body : sys.GetBodies()) {
        vec(body->GetPos());
        quat(body->GetRot());
        vec(body->GetPosDt());
        vec(body->GetAngVelParent());
        std::cout << ',' << body->GetMass();
        vec(body->GetInertiaXX());
        vec(body->GetFrameRefToAbs().GetPos());
        quat(body->GetFrameRefToAbs().GetRot());
    }
    std::cout << '\n';
}

int main(int argc, char** argv) {
    const std::string out = argv[1], rewritten = argc > 2 ? argv[2] : argv[1];
    std::cout << std::setprecision(17);
    for (int id = 0; id < 3; id++) {
        const auto suffix = std::to_string(id) + ".json";
        const auto initial = out + "/body-easy-archive-" + suffix, checkpoint = "/body-easy-archive-resume-" + suffix;
        ChSystemNSC original, read;
        setup(original, id);
        save(original, initial);
        bool failed = false;
        try {
            load(read, initial);
        } catch (const std::exception&) {
            failed = true;
        }
        if (failed != (id > 0))
            throw std::runtime_error("the reader of the hulls changed");
        ChSystemNSC& sys = failed ? original : read;
        for (int k = 1; k <= 16; k++) {
            step(sys, id, false, k);
            if (k == 8)
                save(sys, out + checkpoint);
        }
        if (failed)
            continue;
        ChSystemNSC resumed;
        load(resumed, rewritten + checkpoint);
        for (int k = 9; k <= 16; k++)
            step(resumed, id, true, k);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/body-easy-archive.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/body-easy-archive"
"$out/body-easy-archive" "$out" "${@:3}" > "$out/body-easy-archive.csv"
sed -i 's/[[:space:]]*$//' "$out"/body-easy-archive-{,resume-}{0..2}.json
