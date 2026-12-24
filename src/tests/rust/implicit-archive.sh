#!/usr/bin/env bash
# bash implicit-archive.sh BUILD OUT [REWRITTEN_DIR]
# ChArchiveJSON value and pointer records, and post-load slider trajectories.
# CSV: case, frame, method, recovery clamp, max iterations, step/cumulative
# iterations, setups and solves, total terminations, time, planar q/v/a,
# ten system multipliers and ten integrator multipliers. For projected Euler
# the latter belong to the position correction.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/implicit-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <cassert>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#define main original_validation
#include "tests/unit_tests/physics/utest_CH_slider_pend.cpp"
#undef main

template<class T>
std::string save(T& timestepper) {
    std::ostringstream out;
    {
        ChArchiveOutJSON archive(out);
        archive << CHNVP(timestepper);
    }
    return out.str();
}

class Support : public ChBody {
  public:
    void Update(double t, UpdateFlags flags) override {
        SetPos({.025*(1-std::cos(6*t)),0,0});
        SetPosDt({.15*std::sin(6*t),0,0});
        ChBody::Update(t,flags);
    }
};

template<class Model, class T>
void run(int id, int method, int argc, char** argv) {
    Model model;
    auto system = model.GetSystem();
    auto support = std::make_shared<Support>();
    support->SetFixed(true);
    system->AddBody(support);
    auto cart = system->GetBodies().at(1);
    auto spring = std::dynamic_pointer_cast<ChLinkTSDA>(system->GetLinks().at(0));
    spring->Initialize(cart,support,false,VNULL,VNULL);
    auto extra = std::make_shared<ChLinkMateGeneric>(false,true,false,false,false,false);
    extra->Initialize(system->GetBodies().at(0),cart,ChFrame<>());
    system->AddLink(extra);
    system->Setup();
    system->Update(UpdateFlags::UPDATE_ALL);
    system->LoadConstraintJacobians();
    if (system->RemoveRedundantConstraints(false,1e-10,false) != 1)
        throw std::runtime_error("Unexpected assembly rank");
    system->SetSolver(std::make_shared<ChSolverSparseLU>());
    auto original = std::make_shared<T>(system.get());
    if (id%2 || id==6 || id==12) {
        original->SetMaxIters(id==6 || id==13 ? 1 : (id==12 ? 28 : 8));
        original->SetRelTolerance(1e-5);
        original->SetAbsTolerances(1e-8,2e-8);
        original->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
        original->SetStepControl(false);
        original->AcceptTerminatedStep(false);
        original->SetTime(2.5);
    }
    const bool pointer=id%2;
    auto json=pointer ? save(original) : save(*original);
    auto name="/implicit-archive-"+std::to_string(id)+".json";
    if (argc==2) std::ofstream(std::string(argv[1])+name)<<json;
    std::ifstream in(std::string(argv[argc-1])+name);
    if (!in) throw std::runtime_error("Missing "+name);
    ChArchiveInJSON archive(in);
    std::shared_ptr<T> timestepper;
    if (pointer) {
        archive >> CHNVP(timestepper);
    } else {
        timestepper=std::make_shared<T>();
        archive >> CHNVP(*timestepper,"timestepper");
    }
    const char* names[]={"EULER_IMPLICIT","EULER_IMPLICIT_LINEARIZED","EULER_IMPLICIT_PROJECTED",
                         "TRAPEZOIDAL","TRAPEZOIDAL_LINEARIZED"};
    if (!timestepper || timestepper->GetTypeAsString()!=names[method] || timestepper->GetTime()!=0 ||
        timestepper->GetIntegrable() || timestepper->GetNumIterations() ||
        timestepper->GetJacobianUpdateMethod()!=ChTimestepperImplicit::JacobianUpdate::EVERY_STEP)
        throw std::runtime_error("Changed type or transient controls");
    if ((pointer ? save(timestepper) : save(*timestepper))!=json)
        throw std::runtime_error("Changed settings");
    timestepper->SetIntegrable(system.get());
    system->SetTimestepper(timestepper);
    const double clamp=id==7 ? 1e-6 : 0.6;
    system->SetMaxPenetrationRecoverySpeed(clamp);
    for (int i=1;i<=24;i++) {
        spring->SetSpringCoefficient(i>=7 && i<=14 ? 400. : 10.);
        system->Update(UpdateFlags::UPDATE_ALL);
        if (!system->DoStepDynamics(1./64)) throw std::runtime_error("Step failed");
        const auto& x=timestepper->GetStatePos();
        const auto& v=timestepper->GetStateVel();
        ChStateDelta a(12, system.get());
        ChVectorDynamic<> l(10);
        system->StateGatherAcceleration(a);
        system->StateGatherReactions(l);
        const auto& work=timestepper->GetLagrangeMultipliers();
        if (l.size()!=10 || work.size()!=10) throw std::runtime_error("Unexpected size");
        std::cout << id << ',' << i << ',' << method << ',' << clamp << ',' << timestepper->GetMaxIters()
                  << ',' << timestepper->GetNumStepIterations() << ',' << timestepper->GetNumStepSetupCalls()
                  << ',' << timestepper->GetNumStepSolveCalls() << ',' << timestepper->GetNumIterations()
                  << ',' << timestepper->GetNumSetupCalls() << ',' << timestepper->GetNumSolveCalls()
                  << ',' << timestepper->GetNumTerminated() << ',' << timestepper->GetTime()
                  << ',' << x[0] << ',' << x[7] << ',' << x[8] << ',' << 2*std::atan2(x[13],x[10]);
        for (int j : {0,6,7,11}) std::cout << ',' << v[j];
        for (int j : {0,6,7,11}) std::cout << ',' << a[j];
        for (int j=0; j<10; ++j) std::cout << ',' << l[j];
        for (int j=0; j<10; ++j) std::cout << ',' << work[j];
        std::cout << '\n';
    }
}

int main(int argc,char** argv) {
    std::cout << std::setprecision(17);
    run<ChronoModelL,ChTimestepperEulerImplicit>(0,0,argc,argv);
    run<ChronoModelM,ChTimestepperEulerImplicit>(1,0,argc,argv);
    run<ChronoModelL,ChTimestepperEulerImplicitLinearized>(2,1,argc,argv);
    run<ChronoModelM,ChTimestepperEulerImplicitLinearized>(3,1,argc,argv);
    run<ChronoModelL,ChTimestepperEulerImplicitProjected>(4,2,argc,argv);
    run<ChronoModelM,ChTimestepperEulerImplicitProjected>(5,2,argc,argv);
    run<ChronoModelL,ChTimestepperEulerImplicit>(6,0,argc,argv);
    run<ChronoModelM,ChTimestepperEulerImplicitLinearized>(7,1,argc,argv);
    run<ChronoModelL,ChTimestepperTrapezoidal>(8,3,argc,argv);
    run<ChronoModelM,ChTimestepperTrapezoidal>(9,3,argc,argv);
    run<ChronoModelL,ChTimestepperTrapezoidalLinearized>(10,4,argc,argv);
    run<ChronoModelM,ChTimestepperTrapezoidalLinearized>(11,4,argc,argv);
    run<ChronoModelL,ChTimestepperTrapezoidal>(12,3,argc,argv);
    run<ChronoModelM,ChTimestepperTrapezoidal>(13,3,argc,argv);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" "$out" "${@:3}" > "$out/implicit-archive.csv"
if [[ $# == 2 ]]; then
    sed -i 's/[[:blank:]]*$//' "$out"/implicit-archive-*.json
fi
