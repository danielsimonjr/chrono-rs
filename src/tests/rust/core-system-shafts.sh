#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-system-shafts.sh BUILD OUT (shared Chrono_core)
# Headerless OUT/core-system-shafts.csv from a compiled ChSystemNSC (SPARSE_QR, EULER_IMPLICIT_LINEARIZED, gravity
# (0, 0, -1)) that holds a free body and the shafts of ChSystem::AddShaft: "input" (inertia 2) joined to the body by
# a ChShaftBodyRotation about the body axis (0, 0, 1), "output" (0.5) joined to "input" by a ChShaftsGear of ratio
# -2, "spare" (1.5, free) and "ground" (fixed). One row per step of 1/128 s:
#   step, time, GetNumShafts, GetNumShaftsSleeping, GetNumShaftsFixed, GetNumShaftsTotal, GetShafts().size(),
#   SearchShaft("input") angle and speed, SearchShaft("output") angle and speed, SearchShaft("spare") found (0 or 1),
#   body position xyz, velocity xyz, quaternion e0..e3, angular velocity in body axes xyz.
# The input shaft carries a torque of 3 N m until step 24 and -1 N m after it. RemoveShaft(spare) before step 17;
# before step 33 the gear and the rotation constraint leave the system (Remove) and RemoveAllShafts
# empties the shaft list; the body then moves alone.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
compiler=$(setting CMAKE_CXX_COMPILER)
root=$(setting CMAKE_HOME_DIRECTORY)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/core-system-shafts.XXXXXXXX")
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/probe.cpp" <<'CPP'
#include <iomanip>
#include <iostream>

#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChSystemNSC.h"

using namespace chrono;

static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetGravitationalAcceleration({0, 0, -1});
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(3);
    body->SetInertiaXX({2, 3, 4});
    body->SetPos({1, -0.5, 2});
    body->SetRot(QuatFromAngleX(0.3));
    body->SetPosDt({0.5, 0.25, -0.5});
    body->SetAngVelParent({0.25, -0.125, 0.5});
    sys.AddBody(body);
    auto shaft = [&](const char* name, double inertia, double angle, double speed, bool fixed) {
        auto s = chrono_types::make_shared<ChShaft>();
        s->SetName(name);
        s->SetInertia(inertia);
        s->SetPos(angle);
        s->SetPosDt(speed);
        s->SetFixed(fixed);
        sys.AddShaft(s);
        return s;
    };
    auto input = shaft("input", 2, 0.5, 0.25, false);
    auto output = shaft("output", 0.5, -1, -0.5, false);
    auto spare = shaft("spare", 1.5, 0, 2, false);
    auto ground = shaft("ground", 1, 0, 0, true);
    auto gear = chrono_types::make_shared<ChShaftsGear>();
    gear->Initialize(input, output);
    gear->SetTransmissionRatio(-2);
    sys.Add(gear);
    auto rot = chrono_types::make_shared<ChShaftBodyRotation>();
    if (!rot->Initialize(input, body, {0, 0, 1}))
        return 1;
    sys.Add(rot);
    for (int n = 1; n <= 48; n++) {
        if (n == 17)
            sys.RemoveShaft(spare);
        if (n == 33) {
            sys.Remove(gear);
            sys.Remove(rot);
            sys.RemoveAllShafts();
        }
        input->SetAppliedLoad(n <= 24 ? 3 : -1);
        sys.DoStepDynamics(1. / 128);
        std::cout << n << ',' << sys.GetChTime() << ',' << sys.GetNumShafts() << ',' << sys.GetNumShaftsSleeping()
                  << ',' << sys.GetNumShaftsFixed() << ',' << sys.GetNumShaftsTotal() << ',' << sys.GetShafts().size();
        for (const char* name : {"input", "output"}) {
            auto s = sys.SearchShaft(name);
            std::cout << ',' << (s ? s->GetPos() : 0.) << ',' << (s ? s->GetPosDt() : 0.);
        }
        std::cout << ',' << (sys.SearchShaft("spare") ? 1 : 0);
        put(body->GetPos());
        put(body->GetPosDt());
        auto q = body->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        put(body->GetAngVelLocal());
        std::cout << '\n';
    }
    (void)ground;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/probe.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/probe"
"$tmp/probe" > "$tmp/out.csv"
mv "$tmp/out.csv" "$out/core-system-shafts.csv"
