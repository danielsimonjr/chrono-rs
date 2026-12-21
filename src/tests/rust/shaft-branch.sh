#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# Usage: bash shaft-branch.sh BUILD OUT. CSV columns: step, modulation, four
# applied torques, four (angle,speed,acceleration) blocks, two (tooth torque,
# reaction1,reaction2,energy,damping power) blocks, clutch mode (1=slipping),
# relative angle, relative speed, reactions 1/2, kinetic energy, cumulative
# applied work, damper loss and signed clutch work (trapezoidal torques).
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/network.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/timestepper/ChTimestepperHHT.h"

using namespace chrono;

int main() {
    ChSystemNSC sys;
    sys.SetSolverType(ChSolver::Type::SPARSE_QR);
    std::array<std::shared_ptr<ChShaft>, 4> shafts;
    std::array<std::shared_ptr<ChShaftsGear>, 2> gears;
    const double inertia[] = {2, 1, 1.5, .75};
    const double ratio[] = {-2, .75};
    const double stiffness[] = {800, 1200};
    const double damping[] = {4, 7};
    for (int i = 0; i < 4; ++i) {
        auto s = shafts[i] = std::make_shared<ChShaft>();
        s->SetInertia(inertia[i]);
        sys.AddShaft(s);
    }
    for (int j = 0; j < 2; ++j) {
        auto gear = gears[j] = std::make_shared<ChShaftsGear>();
        gear->Initialize(shafts[0], shafts[j+1]);
        gear->SetTransmissionRatio(ratio[j]);
        gear->SetCompliant(true, stiffness[j], damping[j]);
        sys.Add(gear);
    }
    auto clutch = std::make_shared<ChShaftsClutch>();
    clutch->Initialize(shafts[2], shafts[3]);
    clutch->SetTorqueLimit(12.);
    sys.Add(clutch);
    auto hht = std::make_shared<ChTimestepperHHT>(&sys);
    hht->SetStepControl(false);
    hht->SetJacobianUpdateMethod(ChTimestepperHHT::JacobianUpdate::EVERY_ITERATION);
    hht->SetMaxIters(6);
    sys.SetTimestepper(hht);

    std::cout << std::setprecision(17);
    const double dt = 1./128;
    double work=0, loss=0, friction=0;
    for (int n=1; n<=128; ++n) {
        const double load[] = {n<=56 ? 24. : -36., n<=56 ? 1. : -1., 0., n<=56 ? -2. : 2.};
        double modulation = n<=8 ? 0 : n<=16 ? .25 : n<=56 ? 1 : n<=88 ? .125 : 1;
        double old[4], rate[2];
        for (int i=0; i<4; ++i) {
            old[i] = shafts[i]->GetPos();
            shafts[i]->SetAppliedLoad(load[i]);
        }
        for (int j=0; j<2; ++j)
            rate[j] = shafts[j+1]->GetPosDt() - ratio[j]*shafts[0]->GetPosDt();
        double previous = clutch->GetReaction1();
        clutch->SetModulation(modulation);
        sys.DoStepDynamics(dt);
        std::cout << n << ',' << modulation;
        for (auto torque : load) std::cout << ',' << torque;
        double kinetic=0;
        for (int i=0; i<4; ++i) {
            auto s = shafts[i];
            std::cout << ',' << s->GetPos() << ',' << s->GetPosDt() << ',' << s->GetPosDt2();
            work += load[i]*(s->GetPos()-old[i]);
            kinetic += .5*inertia[i]*s->GetPosDt()*s->GetPosDt();
        }
        for (int j=0; j<2; ++j) {
            auto gear = gears[j];
            double err = gear->GetConstraintViolation();
            double speed = shafts[j+1]->GetPosDt()-ratio[j]*shafts[0]->GetPosDt();
            double change = shafts[j+1]->GetPos()-old[j+1]-ratio[j]*(shafts[0]->GetPos()-old[0]);
            loss += .5*damping[j]*(rate[j]+speed)*change;
            std::cout << ',' << gear->GetContactForceTangential(1.) << ',' << gear->GetReaction1()
                      << ',' << gear->GetReaction2() << ',' << .5*stiffness[j]*err*err
                      << ',' << damping[j]*speed*speed;
        }
        friction += .5*(previous+clutch->GetReaction1())*(clutch->GetSlippage()-(old[2]-old[3]));
        std::cout << ',' << clutch->IsSlipping() << ',' << clutch->GetSlippage() << ',' << clutch->GetSlippageDt()
                  << ',' << clutch->GetReaction1() << ',' << clutch->GetReaction2() << ',' << kinetic
                  << ',' << work << ',' << loss << ',' << friction << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/network.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/network"
"$tmp/network" > "$out/cpp.csv"
