#!/usr/bin/env bash
# bash joint-loop.sh BUILD OUT (shared Chrono_core).
# Universal or prismatic guide, universal joint and rod on a moving three-body loop.
# step, time, kinetic energy, rod length and tension, then universal and rod
# endpoint (world position, reaction force and moment at that endpoint).
# The slider run appends net work of the guide and slider reactions.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/joint-loop.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChLinkLock.h"
#include <fstream>
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChSystemNSC.h"
#include <array>
#include <iomanip>
#include <iostream>

using namespace chrono;

void run(bool slider, std::ostream& out) {
    out << std::setprecision(17);
    constexpr double dt = 1. / 1024;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(slider ? 300 : 50);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto body = [&](double m, ChVector3d p) {
        auto b = chrono_types::make_shared<ChBody>();
        b->SetMass(m);
        b->SetInertiaXX({.5,.5,.5});
        b->SetPos(p);
        b->SetPosDt({.125,.25,-.0625});
        sys.AddBody(b);
        return b;
    };
    auto a = body(2, {0,0,.375});
    auto b = body(1, {.625,-.125,.125});
    auto c = body(3, {1.25,.25,-.375});
    auto link = [&](auto first, auto second, ChVector3d p) {
        auto u = chrono_types::make_shared<ChLinkUniversal>();
        u->Initialize(first, second, ChFramed(p, QUNIT));
        sys.AddLink(u);
        return u;
    };
    std::shared_ptr<ChLink> ab;
    if (slider) {
        // The Rust guide A corresponds to Chrono's marker 2.
        auto guide = chrono_types::make_shared<ChLinkLockPrismatic>();
        guide->Initialize(b,a,ChFramed({.25,.125,0},QUNIT));
        sys.AddLink(guide);
        ab = guide;
    } else {
        ab = link(a,b,{.25,.125,0});
    }
    auto bc = link(b,c,{1,.125,0});
    auto rod = chrono_types::make_shared<ChLinkDistance>();
    rod->Initialize(a,c,false,{0,.25,.125},{1,.25,.5});
    sys.AddLink(rod);
    auto ia = a->AddAccumulator();
    auto ic = c->AddAccumulator();
    double work = 0;
    const int period = slider ? 128 : 256;
    for (int step = 1; step <= 4 * period; ++step) {
        double load = slider ? (step > period && step <= 3*period ? -8 : 8)
                             : (step <= period ? 8 : step <= 2*period ? -8 : 0);
        ChVector3d force(slider ? .25*load : 0,0,load);
        a->EmptyAccumulator(ia);
        c->EmptyAccumulator(ic);
        a->AccumulateForce(ia, force, a->GetPos(), false);
        c->AccumulateForce(ic, -force, c->GetPos(), false);
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (slider) {
            auto power = [](const ChBody& body, ChFramed frame, ChWrenchd wrench) {
                auto r = frame.GetPos() - body.GetPos();
                auto velocity = body.GetPosDt() + body.GetAngVelParent().Cross(r);
                return frame.GetRot().Rotate(wrench.force).Dot(velocity)
                     + frame.GetRot().Rotate(wrench.torque).Dot(body.GetAngVelParent());
            };
            work += dt * (power(*a, ab->GetFrame2Abs(), ab->GetReaction2())
                        + power(*b, ab->GetFrame1Abs(), ab->GetReaction1()));
        }
        if (step % 16 != 0 && step % period != 1) continue;
        double energy = 0;
        for (const auto& body : {a,b,c}) energy += .5 * body->GetMass() * body->GetPosDt().Length2()
                                                  + .25 * body->GetAngVelParent().Length2();
        out << step << ',' << sys.GetChTime() << ',' << energy
                  << ',' << (rod->GetEndPoint1Abs() - rod->GetEndPoint2Abs()).Length()
                  << ',' << rod->GetReaction2().force.x();
        for (const auto& joint : std::array<std::shared_ptr<ChLink>,3>{ab,bc,rod}) {
            auto report = [&](ChFramed f, ChWrenchd r) {
                auto vec = [&](ChVector3d v) { out << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
                vec(f.GetPos());
                vec(f.GetRot().Rotate(r.force));
                vec(f.GetRot().Rotate(r.torque));
            };
            if (slider && joint == ab) {
                report(joint->GetFrame2Abs(), joint->GetReaction2());
                report(joint->GetFrame1Abs(), joint->GetReaction1());
            } else {
                report(joint->GetFrame1Abs(), joint->GetReaction1());
                report(joint->GetFrame2Abs(), joint->GetReaction2());
            }
        }
        if (slider) out << ',' << work;
        out << '\n';
    }
}

int main() {
    std::ofstream universal("joint-loop.csv"), slider("joint-slider-loop.csv");
    run(false, universal);
    run(true, slider);
    return universal.flush() && slider.flush() ? 0 : 1;
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
(cd "$out" && "$tmp/reference")
