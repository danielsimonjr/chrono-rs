#!/usr/bin/env bash
# Usage: bash src/tests/rust/shaft-gear.sh BUILD OUT (shared Chrono_core)
# Test 4 from utest_CH_gears.cpp with load reversal and SparseQR.
# cpp.csv: case, step, h, torqueA/B, angle/speed/acceleration A then B,
# constraint violation, tangential contact force, reactions 1 and 2.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/gear.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

using namespace chrono;

int main() {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 2; ++id) {
        ChSystemNSC sys;
        sys.SetSolverType(ChSolver::Type::SPARSE_QR);
        auto a = std::make_shared<ChShaft>();
        auto b = std::make_shared<ChShaft>();
        a->SetInertia(100);
        a->SetFixed(id == 0);
        b->SetInertia(314);
        if (id) {
            a->SetPos(.25);
            b->SetPos(-.125);
        }
        sys.AddShaft(a);
        sys.AddShaft(b);
        auto gear = std::make_shared<ChShaftsGear>();
        gear->Initialize(a, b);
        gear->SetTransmissionRatio(-2);
        sys.Add(gear);
        b->SetAppliedLoad(1000);
        if (id == 0) {
            for (int i = 0; i < 20; ++i)
                sys.DoStepDynamics(.001);
        }
        const double ca = std::cos(20 * CH_DEG_TO_RAD);
        const double cb = std::cos(10 * CH_DEG_TO_RAD);
        gear->SetTeethStiffnessTangential(1e6 * (ca * ca) * cb * cb, 2);
        gear->SetTorsionalDamping(id ? 1500 : 0);
        auto hht = std::make_shared<ChTimestepperHHT>(&sys);
        hht->SetStepControl(false);
        hht->SetJacobianUpdateMethod(ChTimestepperHHT::JacobianUpdate::EVERY_ITERATION);
        hht->SetMaxIters(4);
        sys.SetTimestepper(hht);
        for (int i = 0; i <= 80; ++i) {
            double h = id ? .005 : .05;
            double ta = id ? -35 : 0;
            double tb = i <= 40 ? 1000 : -1000;
            a->SetAppliedLoad(ta);
            b->SetAppliedLoad(tb);
            if (i > 0)
                sys.DoStepDynamics(h);
            std::cout << id << ',' << i << ',' << h << ',' << ta << ',' << tb;
            for (auto s : {a,b})
                std::cout << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
            std::cout << ',' << gear->GetConstraintViolation() << ',' << gear->GetContactForceTangential(2)
                      << ',' << gear->GetReaction1() << ',' << gear->GetReaction2() << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/gear.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/gear"
"$out/gear" > "$out/cpp.csv"
