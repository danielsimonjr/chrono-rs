#!/usr/bin/env bash
# bash body-easy-mesh.sh BUILD OUT
# body-easy-mesh.csv: ChBodyEasyMesh bodies (ChBodyEasy.h) with a reference frame turned and away from the origin, and
# body-easy-mesh.obj, the file of the constructors with a file name.
# Cases: 0 a tetrahedron without collision, 1 the same with a ball above it at the default sweep radius, 2 with a sweep
# radius of 0.05, 3 without its mass, 4 moved, with one face missing, 5 and 6 the file (constructors with all options, and with
# a material). Columns: case, mass, the center of mass in the reference frame, the inertia about it in the axes of the
# reference frame (xx, yy, zz, xy, xz, yz), the count and the distance of the contacts of the first step, then after
# 16 steps the time and the position, the rotation (WXYZ), the velocity and the angular velocity of the reference frame
# in the world.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/body-easy-mesh.obj" <<'OBJ'
v 0 0 0
v 1 0 0
v 0 0.5 0
v 0 0 0.75
v 1 0.5 0.75
vt 0 0
vt 1 0
vt 0 1
vn 0 0 -1
vn 0 -1 0
vn -1 0 0
f 1/1/1 3/2/1 2/3/1
f 1/1/2 2/2/2 4/3/2
f 1/1/3 4/2/3 3/3/3
f 2/1/1 3/2/1 5/3/1
f 2/1/1 5/2/1 4/3/1
f 3/1/1 4/2/1 5/3/1
OBJ
cat > "$out/body-easy-mesh.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

struct Report : ChContactContainer::ReportContactCallback {
    int count = 0;
    double distance = 0;
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&, double d, double, const ChVector3d&,
                         const ChVector3d&, ChContactable*, ChContactable*, int) override {
        count++;
        distance += d;
        return true;
    }
};

int main(int, char** argv) {
    const std::string file = argv[1];
    std::cout << std::setprecision(17);
    for (int id = 0; id < 7; id++) {
        auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
        mesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, .5, 0}, {0, 0, .75}};
        mesh->GetIndicesVertices() = {{0, 2, 1}, {0, 1, 3}, {0, 3, 2}, {1, 2, 3}};
        if (id == 4) {
            for (auto& v : mesh->GetCoordsVertices())
                v += ChVector3d(.25, .125, .25);
            mesh->GetIndicesVertices().erase(mesh->GetIndicesVertices().begin() + 2);
        }
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        std::shared_ptr<ChBodyEasyMesh> body;
        if (id == 0 || id == 4)
            body = std::make_shared<ChBodyEasyMesh>(mesh, 1000, true, false, false);
        else if (id == 1)
            body = std::make_shared<ChBodyEasyMesh>(mesh, 1000, true, false, true, material);
        else if (id == 2)
            body = std::make_shared<ChBodyEasyMesh>(mesh, 1000, material, .05);
        else if (id == 3)
            body = std::make_shared<ChBodyEasyMesh>(mesh, 1000, false, false, false);
        else if (id == 5)
            body = std::make_shared<ChBodyEasyMesh>(file, 500, true, false, false);
        else
            body = std::make_shared<ChBodyEasyMesh>(file, 500, material, .001);
        ChSystemNSC sys;
        sys.SetGravitationalAcceleration({.25, -.5, -2.});
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        const bool contact = id == 1 || id == 2;
        ChFramed reference({1, -.5, .25}, QuatFromAngleY(.375) * QuatFromAngleX(.25));
        body->SetFrameRefToAbs(reference);
        body->SetFixed(contact);
        // After the pose, which keeps the derivative of the quaternion. A fixed body has no speed.
        if (!contact) {
            body->SetPosDt({.5, .25, -.125});
            body->SetAngVelParent({.75, -1.25, .5});
        }
        sys.AddBody(body);
        if (contact) {
            // A ball below the face y = 0, 0.06 from it.
            auto ball = std::make_shared<ChBodyEasySphere>(.25, 1000, false, true, material);
            ball->SetPos(reference.TransformPointLocalToParent({.25, -.31, .25}));
            sys.AddBody(ball);
        }
        std::cout << id << ',' << body->GetMass();
        auto vec = [](const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
        auto local = body->GetFrameCOMToRef();
        vec(local.GetPos());
        ChMatrix33<> r = local.GetRotMat(), j = r * body->GetInertia() * r.transpose();
        vec({j(0, 0), j(1, 1), j(2, 2)});
        vec({j(0, 1), j(0, 2), j(1, 2)});
        auto report = std::make_shared<Report>();
        for (int k = 0; k < 16; k++) {
            if (!sys.DoStepDynamics(1. / 1024))
                throw std::runtime_error("integration failed");
            if (k == 0)
                sys.GetContactContainer()->ReportAllContacts(report);
        }
        std::cout << ',' << report->count << ',' << report->distance << ',' << sys.GetChTime();
        const auto& frame = body->GetFrameRefToAbs();
        vec(frame.GetPos());
        auto q = frame.GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(frame.GetPosDt());
        vec(frame.GetAngVelParent());
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/body-easy-mesh.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/body-easy-mesh"
"$out/body-easy-mesh" "$out/body-easy-mesh.obj" > "$out/body-easy-mesh.csv"
