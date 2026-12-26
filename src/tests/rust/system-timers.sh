#!/usr/bin/env bash
# Usage: bash system-timers.sh BUILD OUT (shared Chrono_core)
# The timers and the real-time factor of ChSystem, in system-timers.csv: facts that hold on every run, 1 for true. Rows are
#   scene, stage, whether each of GetTimerStep, GetTimerAdvance, GetTimerLSsolve, GetTimerLSsetup, GetTimerJacobian,
#   GetTimerCollision, GetTimerSetup and GetTimerUpdate is positive, whether step >= advance + collision + setup, whether
#   advance >= LSsolve + LSsetup + Jacobian, whether GetRTF is GetTimerStep over the step size bit for bit, GetRTF - 0 if it
#   comes from a timer - and the time of the system.
# Scenes, each with a fixed floor and a ball of radius 0.5 m and mass 2 kg at height 0.4 m (in contact) in gravity: 0 NSC, 1 SMC, 2 NSC without the
# floor, 3 as 2 with HHT, 4 as 0 with a second ball that a ChLinkDistance holds.
# Stages: 0 a new system, 1 after two steps of 1/128 s, 2 after ResetTimers, 3 after SetRTF(2.5), 4 after another step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/system-timers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cstdio>
#include "chrono/physics/ChBodyEasy.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
using namespace chrono;

static void facts(const ChSystem& s, int scene, int stage, double h) {
    const double t[] = {s.GetTimerStep(),     s.GetTimerAdvance(),   s.GetTimerLSsolve(), s.GetTimerLSsetup(),
                        s.GetTimerJacobian(), s.GetTimerCollision(), s.GetTimerSetup(),   s.GetTimerUpdate()};
    std::printf("%d,%d", scene, stage);
    for (double x : t)
        std::printf(",%d", x > 0);
    const bool timed = stage == 1 || stage == 4;
    std::printf(",%d,%d,%d,%.17g,%.17g\n", t[0] >= t[1] + t[5] + t[6], t[1] >= t[2] + t[3] + t[4], s.GetRTF() == t[0] / h,
                timed || stage == 2 ? 0. : s.GetRTF(), s.GetChTime());
}

int main() {
    const double h = 1. / 128;
    for (int scene = 0; scene < 5; scene++) {
        std::shared_ptr<ChSystem> sys;
        if (scene == 1)
            sys = chrono_types::make_shared<ChSystemSMC>();
        else
            sys = chrono_types::make_shared<ChSystemNSC>();
        sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys->SetGravitationalAcceleration(ChVector3d(0, 0, -10));
        if (scene == 3) 
{
            sys->SetSolverType(ChSolver::Type::SPARSE_LU);
            sys->SetTimestepperType(ChTimestepper::Type::HHT);
        }
        const auto material = ChContactMaterial::DefaultMaterial(sys->GetContactMethod());
        auto ball = [&](double x) {
            const double r = 0.5;
            auto b = chrono_types::make_shared<ChBodyEasySphere>(r, 2 / (CH_4_3 * CH_PI * r * r * r), false, scene < 2 || scene == 4, material);
            b->SetPos(ChVector3d(x, 0, 0.4));
            sys->AddBody(b);
            return b;
        };
        auto a = ball(0);
        if (scene == 4) {
            auto b = ball(3);
            auto rod = chrono_types::make_shared<ChLinkDistance>();
            rod->Initialize(a, b, false, a->GetPos(), b->GetPos());
            sys->AddLink(rod);
        }
        if (scene < 2 || scene == 4) {
            auto floor = chrono_types::make_shared<ChBodyEasyBox>(20, 20, 1, 1000, false, true, material);
            floor->SetPos(ChVector3d(0, 0, -0.5));
            floor->SetFixed(true);
            sys->AddBody(floor);
        }
        facts(*sys, scene, 0, h);
        sys->DoStepDynamics(h);
        sys->DoStepDynamics(h);
        facts(*sys, scene, 1, h);
        sys->ResetTimers();
        facts(*sys, scene, 2, h);
        sys->SetRTF(2.5);
        facts(*sys, scene, 3, h);
        sys->DoStepDynamics(h);
        facts(*sys, scene, 4, h);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/system-timers.csv"
