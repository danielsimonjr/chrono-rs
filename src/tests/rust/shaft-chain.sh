#!/usr/bin/env bash
# Usage: bash src/tests/rust/shaft-chain.sh BUILD OUT (shared Chrono_core)
# Extend utest_CH_gears.cpp test 4 to two meshes on a shared shaft.
# cpp.csv: case, step, h, applied torques A/B/C, then three shaft blocks
# (angle, speed, acceleration), then two gear blocks (violation, slip rate,
# tooth force, reactions 1 and 2, elastic energy, damping power).
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/chain.cpp" <<'CPP'
#include <array>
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
        std::array<std::shared_ptr<ChShaft>, 3> shafts;
        std::array<std::shared_ptr<ChShaftsGear>, 2> gears;
        const double inertia[] = {100, 314, 85};
        const double phase[] = {.25, -.125, .0625};
        const double ratio[] = {-2, .75};
        const double radius[] = {2, .5};
        const double stiffness[] = {800000, 1200000};
        const double damping[] = {1500, 3100};
        for (int i = 0; i < 3; ++i) {
            auto s = shafts[i] = std::make_shared<ChShaft>();
            s->SetInertia(inertia[i]);
            s->SetFixed(id == 0 && i == 0);
            if (id)
                s->SetPos(phase[i]);
            sys.AddShaft(s);
        }
        for (int j = 0; j < 2; ++j) {
            auto gear = gears[j] = std::make_shared<ChShaftsGear>();
            gear->Initialize(shafts[j], shafts[j+1]);
            gear->SetTransmissionRatio(ratio[j]);
            sys.Add(gear);
        }
        if (id == 0) {
            shafts[1]->SetAppliedLoad(-75);
            shafts[2]->SetAppliedLoad(800);
            for (int i = 0; i < 20; ++i)
                sys.DoStepDynamics(.001);
        }
        for (int j = 0; j < 2; ++j)
            gears[j]->SetCompliant(true, stiffness[j], damping[j]);
        auto hht = std::make_shared<ChTimestepperHHT>(&sys);
        hht->SetStepControl(false);
        hht->SetJacobianUpdateMethod(ChTimestepperHHT::JacobianUpdate::EVERY_ITERATION);
        hht->SetMaxIters(4);
        sys.SetTimestepper(hht);
        for (int i = 0; i <= 80; ++i) {
            const double h = id ? .005 : .01;
            const double load[] = {id ? 12. : 0., -75., i <= 40 ? 800. : -800.};
            for (int j = 0; j < 3; ++j)
                shafts[j]->SetAppliedLoad(load[j]);
            if (i)
                sys.DoStepDynamics(h);
            std::cout << id << ',' << i << ',' << h;
            for (auto t : load)
                std::cout << ',' << t;
            for (auto s : shafts)
                std::cout << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
            for (int j = 0; j < 2; ++j) {
                auto gear = gears[j];
                const double err = gear->GetConstraintViolation();
                const double speed = shafts[j+1]->GetPosDt() - ratio[j] * shafts[j]->GetPosDt();
                std::cout << ',' << err << ',' << speed << ',' << gear->GetContactForceTangential(radius[j])
                          << ',' << gear->GetReaction1() << ',' << gear->GetReaction2()
                          << ',' << .5 * stiffness[j] * err * err << ',' << damping[j] * speed * speed;
            }
            std::cout << '\n';
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$out/chain.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/chain"
"$out/chain" > "$out/cpp.csv"
