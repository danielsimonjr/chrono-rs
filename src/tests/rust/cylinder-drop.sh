#!/usr/bin/env bash
# Chrono NSC with the Bullet collision system: a free cylinder that lies on its side falls 0.01 m onto a fixed box floor,
# with a small tilt of its axis. Writes cylinder-drop.csv into OUT. Headerless rows of 12 columns with 17 significant digits:
#   case, step, position XYZ, rotation e0 e1 e2 e3, angular velocity XYZ (parent frame)
# The floor is a box of 20 x 20 x 1 m with its top face at z = 0. The cylinder (the HMMWV rigid tire) has radius 0.467 m,
# height 0.254 m, mass 66.4 kg and the inertia of a solid cylinder. Cases 0, 1, 2 rotate the cylinder about X by 0.02,
# 0.1 and 0.3 rad before it lies with its axis along Y. Gravity (0, 0, -9.81), step 1e-3 s, 3000 steps, one row per 10 steps.
# Default envelope, safe margin, solver and contact material of ChSystemNSC.
# Usage: bash cylinder-drop.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/cylinder-drop.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionSystem.h"

using namespace chrono;

int main(int, char** argv) {
    std::ofstream csv(std::string(argv[1]) + "/cylinder-drop.csv");
    csv << std::setprecision(17);
    const double radius = 0.467, height = 0.254, mass = 66.4;
    const double tilts[] = {0.02, 0.1, 0.3};
    for (int c = 0; c < 3; ++c) {
        ChSystemNSC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration({0, 0, -9.81});
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        auto floor = chrono_types::make_shared<ChBody>();
        floor->SetFixed(true);
        floor->SetPos({0, 0, -0.5});
        floor->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 20, 20, 1));
        floor->EnableCollision(true);
        sys.AddBody(floor);
        auto body = chrono_types::make_shared<ChBody>();
        body->SetMass(mass);
        const double transverse = mass * (3 * radius * radius + height * height) / 12;
        body->SetInertiaXX({transverse, mass * radius * radius / 2, transverse});
        const ChQuaternion<> q = QuatFromAngleAxis(tilts[c], ChVector3d(1, 0, 0)) * QuatFromAngleAxis(CH_PI / 2, ChVector3d(1, 0, 0));
        body->SetRot(q);
        // After the turn about X by 90 degrees the cylinder axis lies along -Y, so the local Z axis is the symmetry axis.
        body->SetPos({0, 0, radius + 0.5 * height * std::sin(tilts[c]) + 0.01});
        body->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeCylinder>(material, radius, height));
        body->EnableCollision(true);
        sys.AddBody(body);
        for (int step = 0; step <= 3000; ++step) {
            if (step % 10 == 0) {
                const auto p = body->GetPos();
                const auto r = body->GetRot();
                const auto w = body->GetAngVelParent();
                csv << c << ',' << step << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << r.e0() << ',' << r.e1()
                    << ',' << r.e2() << ',' << r.e3() << ',' << w.x() << ',' << w.y() << ',' << w.z() << '\n';
            }
            sys.DoStepDynamics(1e-3);
        }
    }
    if (!csv)
        throw std::runtime_error("failed to write the cylinder drop rows");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")"
