#!/usr/bin/env bash
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
# bash shaft-sweep.sh BUILD OUT
# cpp.csv: case, step, dt, lock modulation, brake modulation, then for
# each active shaft in descriptor order: ID, offset, inertia, applied load,
# incoming angle and speed, M*v + dt*load, solved speed, outgoing angle
# and acceleration. Finally gear and planetary multipliers, lock and brake
# torque and iterations. Reaction signs correspond to the stored Jacobians.
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/sweep.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "chrono/physics/ChShaftsGear.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSolverPJacobi.h"

using namespace chrono;
void require(bool ok) {
    if (!ok) throw std::runtime_error("shaft descriptor mismatch");
}

void run(int id) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    std::shared_ptr<ChIterativeSolverVI> solver;
    if (id < 2) solver = std::make_shared<ChSolverPSOR>();
    else solver = std::make_shared<ChSolverPJacobi>();
    solver->SetMaxIterations(8);
    solver->SetTolerance(0);
    solver->SetOmega(id < 2 ? .75 : .25);
    solver->SetSharpnessLambda(.875);
    solver->EnableWarmStart(id % 2);
    sys.SetSolver(solver);
    std::array<std::shared_ptr<ChShaft>,5> shafts;
    for (int i = 0; i < 5; i++) {
        auto shaft = std::make_shared<ChShaft>();
        shaft->SetInertia(std::array<double,5>{2.,1.,.5,.75,1.5}[i]);
        shaft->SetFixed(i == 1);
        shafts[i] = shaft;
        sys.AddShaft(shaft);
    }
    auto gear = std::make_shared<ChShaftsGear>();
    gear->Initialize(shafts[0],shafts[2]);
    gear->SetTransmissionRatio(-.75);
    gear->AvoidPhaseDrift(false);
    sys.Add(gear);
    auto diff = std::make_shared<ChShaftsPlanetary>();
    diff->Initialize(shafts[2],shafts[3],shafts[4]);
    diff->SetTransmissionRatios(-1.,.5,.5);
    diff->AvoidPhaseDrift(false);
    sys.Add(diff);
    auto lock = std::make_shared<ChShaftsClutch>();
    lock->Initialize(shafts[3],shafts[4]);
    lock->SetTorqueLimit(2.5);
    sys.Add(lock);
    auto brake = std::make_shared<ChShaftsClutch>();
    brake->Initialize(shafts[4],shafts[1]);
    brake->SetTorqueLimit(1.5);
    sys.Add(brake);
    sys.Setup();

    for (int step = 1; step <= 32; ++step) {
        const double dt = step <= 24 ? 1./128 : 1./256;
        const double engagement = step <= 4 ? 0. : step <= 12 ? .5 : step <= 27 ? 1. : .25;
        const double braking = step <= 8 ? .125 : step <= 20 ? 1. : 0.;
        const std::array<double,5> loads = {step <= 16 ? 10. : -18.,0.,.125,step <= 21 ? 3. : -2.,-1.};
        lock->SetModulation(engagement);
        brake->SetModulation(braking);
        for (int i=0;i<5;++i) shafts[i]->SetAppliedLoad(loads[i]);
        sys.ForceUpdate();
        ChVectorDynamic<> mass(4), rhs(4);
        mass.setZero();
        rhs.setZero();
        ChState x(4, &sys), next(4, &sys);
        ChStateDelta v(4, &sys), dv(4, &sys);
        double error = 0.;
        for (int i : {0,2,3,4}) {
            auto s = shafts[i];
            int off = s->GetSubBlockOffset(0);
            require(off == (i == 0 ? 0 : i-1) && s->IsSubBlockActive(0));
            require(s->GetNumSubBlocks()==1 && s->GetNumFieldCoords()==1 && s->GetSubBlockSize(0)==1);
            require(s->GetLoadableNumCoordsPosLevel()==1 && s->GetLoadableNumCoordsVelLevel()==1);
            s->LoadableGetStateBlockPosLevel(off,x);
            s->LoadableGetStateBlockVelLevel(off,v);
            s->IntLoadLumpedMass_Md(off,mass,error,1.);
            s->IntLoadResidual_F(off,rhs,dt);
            s->IntLoadResidual_Mv(off,rhs,v,1.);
            // Cross-check the legacy ChVariables assembly before the actual solve.
            s->VariablesFbReset();
            s->VariablesFbLoadForces(dt);
            s->VariablesQbLoadSpeed();
            s->VariablesFbIncrementMq();
            require(std::abs(rhs[off]-s->Variables().Force()[0]) < 1e-12);
        }
        require(!shafts[1]->IsSubBlockActive(0) && error==0.);
        require(sys.DoStepDynamics(dt));
        std::cout << id << ',' << step << ',' << dt << ',' << engagement << ',' << braking;
        for (int i : {0,2,3,4}) {
            auto s = shafts[i];
            int off = s->GetSubBlockOffset(0);
            double solved = s->Variables().State()[0];
            dv[off] = dt*solved;
            s->LoadableStateIncrement(off,next,x,off,dv);
            require(std::abs(next[off]-s->GetPos()) < 1e-12 && std::abs(solved-s->GetPosDt()) < 1e-12);
            std::cout << ',' << i << ',' << off << ',' << mass[off] << ',' << loads[i]
                      << ',' << x[off] << ',' << v[off] << ',' << rhs[off] << ',' << solved
                      << ',' << next[off] << ',' << s->GetPosDt2();
        }
        std::cout << ',' << -gear->GetReaction2() << ',' << -diff->GetReaction1() << ','
                  << lock->GetReaction1() << ',' << brake->GetReaction1() << ',' << solver->GetIterations() << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int id=0; id<4; ++id) run(id);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/sweep.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/sweep"
"$tmp/sweep" > "$out/cpp.csv"
