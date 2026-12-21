#!/usr/bin/env bash
# Usage: bash joint-driven-loop.sh BUILD OUT [--limited]
# Prescribed moving support for a loop closed twice by the same offset rod.
# Guide and speed actuator are separate to expose their individual reactions.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-driven-loop.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChSystemNSC.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/functions/ChFunctionConst.h"
using namespace chrono;

void run(bool tracked, double recovery, bool report_guide) {
    constexpr double dt = 1. / 1024;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    // Finite sweeps leave a measurable residual for the drift corrector.
    sys.GetSolver()->AsIterative()->SetMaxIterations(12);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    sys.SetMaxPenetrationRecoverySpeed(recovery);
    auto body = [&](double mass, ChVector3d p, bool fixed = false) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(mass);
        b->SetInertiaXX({.5,.5,.5});
        b->SetPos(p);
        b->SetFixed(fixed);
        sys.AddBody(b);
        return b;
    };
    auto ground = body(1, VNULL, true);
    auto a = body(2, {0,0,.375});
    auto b = body(1, {.625,-.125,.125});
    auto c = body(3, {1.25,.25,-.375});
    ChFramed mount(a->GetPos(), QUNIT);
    auto guide = chrono_types::make_shared<ChLinkLockPrismatic>();
    guide->Initialize(a,ground,mount);
    sys.AddLink(guide);
    auto drive = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
    auto command = chrono_types::make_shared<ChFunctionConst>(0.);
    drive->SetSpeedFunction(command);
    drive->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
    drive->SetAvoidPositionDrift(tracked);
    drive->Initialize(a,ground,mount);
    sys.AddLink(drive);
    ChVector3d pa(0,.25,.125), pc(1,.25,.5);
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(a,c,false,pa,pc);
    sys.AddLink(rod);
    auto link = [&](auto first, auto second, ChVector3d p) {
        auto u = chrono_types::make_shared<ChLinkUniversal>();
        u->Initialize(first, second, ChFramed(p, QUNIT));
        sys.AddLink(u);
    };
    link(a,b,{.25,.125,0});
    link(b,c,{1,.125,0});
    // Reversed duplicate, inserted after the two universal joints. Its
    // multiplier need not vanish at a finite PSOR iteration budget.
    auto reverse = chrono_types::make_shared<ChLinkDistance>();
    reverse->Initialize(c,a,false,pc,pa);
    sys.AddLink(reverse);
    double target = 0;
    for(int step=1; step<=128; ++step) {
        double speed = step<=32 ? .25 : step<=64 ? -.375 : step<=96 ? .125 : 0;
        command->SetConstant(speed);
        target += dt * speed;
        if(!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        std::cout << tracked << ',' << step << ',' << speed << ',' << target
                  << ',' << drive->GetMotorPos() << ',' << drive->GetMotorForce()
                  << ',' << rod->GetReaction2().force.x() << ',' << reverse->GetReaction2().force.x();
        for (auto part : {a,b,c}) {
            auto q=part->GetRot();
            auto vec=[](ChVector3d v){ std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
            vec(part->GetPos());
            vec(part->GetPosDt());
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            vec(part->GetAngVelParent());
        }
        if (report_guide) {
            const auto w = guide->GetReaction2();
            const auto q = guide->GetFrame2Abs().GetRot();
            for (auto v : {q.Rotate(w.force), q.Rotate(w.torque)})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
        }
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const double recovery = argc == 1 ? .6 : std::stod(argv[1]);
    run(false, recovery, argc > 1);
    run(true, recovery, argc > 1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
case "${3:-}" in
    "") "$tmp/reference" >"$out/cpp.csv" ;;
    --limited)
        for cap in 0.03125 0.001953125; do
            "$tmp/reference" "$cap" | sed "s/^/$cap,/"
        done >"$out/cpp.csv"
        ;;
    *) exit 2 ;;
esac
