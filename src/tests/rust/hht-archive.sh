#!/usr/bin/env bash
# bash hht-archive.sh BUILD OUT [REWRITTEN_DIR]
# Standalone ChTimestepperHHT records and post-import LinkLock/LinkMate solves.
# CSV: case, frame, original alpha input, restored alpha, iteration budget,
# cumulative iterations, setups and solves, time, two-body planar q/v/a and
# ten Lagrange multipliers. Omit REWRITTEN_DIR to regenerate the JSON.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/hht-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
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

template<class Model>
void run(int id, int argc, char** argv) {
    Model model;
    auto system = model.GetSystem();
    auto spring = std::dynamic_pointer_cast<ChLinkTSDA>(system->GetLinks().at(0));
    system->SetSolver(std::make_shared<ChSolverSparseLU>());
    const double inputs[] = {-.2, -.125, .25, -.8, -.1, -.25};
    auto original = std::make_shared<ChTimestepperHHT>(system.get());
    if (id) {
        original->SetAlpha(inputs[id]);
        original->SetMaxIters(5+id);
        original->SetRelTolerance(1e-5);
        original->SetAbsTolerances(1e-8, 2e-8);
        original->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
        original->SetStepControl(false);
        original->SetVerbose(true);
        original->SetTime(2.5);
    }
    bool pointer = id % 2;
    auto json = pointer ? save(original) : save(*original);
    auto name = "/hht-archive-" + std::to_string(id) + ".json";
    if (argc == 2)
        std::ofstream(std::string(argv[1]) + name) << json;
    std::ifstream in(std::string(argv[argc-1]) + name);
    if (!in) throw std::runtime_error("Missing archive " + name);
    ChArchiveInJSON archive(in);
    std::shared_ptr<ChTimestepperHHT> timestepper;
    if (pointer) {
        archive >> CHNVP(timestepper);
    } else {
        timestepper = std::make_shared<ChTimestepperHHT>();
        archive >> CHNVP(*timestepper, "timestepper");
    }
    if (!timestepper || timestepper->GetTypeAsString() != "HHT" || timestepper->GetTime() != 0 ||
        timestepper->GetIntegrable() || timestepper->GetNumIterations() ||
        timestepper->GetJacobianUpdateMethod() != ChTimestepperImplicit::JacobianUpdate::EVERY_STEP)
        throw std::runtime_error("Unexpected restored controls " + name);
    if ((pointer ? save(timestepper) : save(*timestepper)) != json)
        throw std::runtime_error("Changed serialized fields " + name);
    timestepper->SetIntegrable(system.get());
    system->SetTimestepper(timestepper);
    for (int i = 1; i <= 8; ++i) {
        spring->SetSpringCoefficient(i >= 5 && i <= 6 ? 8000. : 10.);
        system->Update(UpdateFlags::UPDATE_ALL);
        if (!system->DoStepDynamics(1./64))
            throw std::runtime_error("HHT step failed");
        const auto& x = timestepper->GetStatePos();
        const auto& v = timestepper->GetStateVel();
        const auto& a = timestepper->GetStateAcc();
        const auto& l = timestepper->GetLagrangeMultipliers();
        std::cout << id << ',' << i << ',' << inputs[id] << ',' << timestepper->GetAlpha() << ','
                  << timestepper->GetMaxIters() << ',' << timestepper->GetNumIterations() << ','
                  << timestepper->GetNumSetupCalls() << ',' << timestepper->GetNumSolveCalls() << ','
                  << timestepper->GetTime() << ',' << x[0] << ',' << x[7] << ',' << x[8] << ','
                  << 2*std::atan2(x[13], x[10]);
        for (int j : {0, 6, 7, 11}) std::cout << ',' << v[j];
        for (int j : {0, 6, 7, 11}) std::cout << ',' << a[j];
        for (int j = 0; j < l.size(); ++j) std::cout << ',' << l[j];
        std::cout << '\n';
    }
}
int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int id = 0; id < 6; ++id) {
        if (id%2) run<ChronoModelM>(id, argc, argv);
        else run<ChronoModelL>(id, argc, argv);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "${@:3}" > "$out/hht-archive.csv"
if [[ $# == 2 ]]; then
    sed -i 's/[[:blank:]]*$//' "$out"/hht-archive-*.json
fi
