#!/usr/bin/env bash
# bash body-mesh-load.sh BUILD OUT
# ChLoadBodyMesh on a free cube: OutputSimpleMesh feeds a spring-damper law at
# a changing set of vertices, InputSimpleForces replaces the force set each step
# (including an empty set), and the body integrates the resulting wrench.
# Headerless cpp.csv, one row per step: step, time, forced vertex count, body
# position, velocity and angular velocity, then vertices 0 and 6 in world axes
# and the world velocity of vertex 7.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/body-mesh-load.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLoadBodyMesh.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include <iomanip>
#include <iostream>
#include <vector>

using namespace chrono;

void xyz(ChVector3d v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

int main() {
    std::cout << std::setprecision(17);
    constexpr double dt = 1. / 128;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0, -10, 0});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(100);
    sys.GetSolver()->AsIterative()->SetTolerance(0);

    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(3);
    body->SetInertiaXX({.5, .7, .9});
    body->SetPos({.1, .2, -.3});
    body->SetRot(QuatFromAngleAxis(.4, ChVector3d(1, 2, 3).GetNormalized()));
    body->SetPosDt({.3, -.2, .1});
    body->SetAngVelParent({.5, -.25, .75});
    sys.AddBody(body);

    ChTriangleMeshConnected mesh;
    for (int i = 0; i < 8; ++i)
        mesh.m_vertices.push_back({(i & 1 ? .25 : -.25), (i & 2 ? .25 : -.25), (i & 4 ? .25 : -.25)});
    const int faces[12][3] = {{0, 1, 3}, {0, 3, 2}, {4, 6, 7}, {4, 7, 5}, {0, 4, 5}, {0, 5, 1},
                              {2, 3, 7}, {2, 7, 6}, {0, 2, 6}, {0, 6, 4}, {1, 5, 7}, {1, 7, 3}};
    for (auto& f : faces) mesh.m_face_v_indices.push_back(ChVector3i(f[0], f[1], f[2]));

    auto container = chrono_types::make_shared<ChLoadContainer>();
    sys.Add(container);
    auto load = chrono_types::make_shared<ChLoadBodyMesh>(body, mesh);
    container->Add(load);

    std::vector<ChVector3d> rest, rest_vel, positions, velocities;
    std::vector<ChVector3i> triangles;
    load->OutputSimpleMesh(rest, rest_vel, triangles);
    if (triangles.size() != 12) throw std::runtime_error("triangle copy failed");

    for (int step = 1; step <= 24; ++step) {
        std::vector<int> indices;
        if (step <= 6) indices = {0, 3, 5};
        else if (step <= 12) indices = {1, 2};
        else if (step <= 15) indices = {};
        else indices = {7, 4, 6};
        load->OutputSimpleMesh(positions, velocities, triangles);
        std::vector<ChVector3d> forces;
        for (int i : indices) forces.push_back(-40. * (positions[i] - rest[i]) - 2. * velocities[i] + ChVector3d(0, 0, 1.5));
        load->InputSimpleForces(forces, indices);
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        load->OutputSimpleMesh(positions, velocities, triangles);
        std::cout << step << ',' << sys.GetChTime() << ',' << indices.size();
        xyz(body->GetPos());
        xyz(body->GetPosDt());
        xyz(body->GetAngVelParent());
        xyz(positions[0]);
        xyz(positions[6]);
        xyz(velocities[7]);
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
