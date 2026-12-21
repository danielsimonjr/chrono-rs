#!/usr/bin/env bash
# bash slider-hht.sh BUILD OUT. Run the original slider-pendulum models with
# a sparse direct solve and fixed HHT steps. Columns: spring, model, dt, time,
# slider x, bob x and y, angle, corresponding four speeds, max violation, energy.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/slider-hht.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <cassert>
#include <iomanip>
#include <iostream>
#include <stdexcept>

#define main original_validation
#include "tests/unit_tests/physics/utest_CH_slider_pend.cpp"
#undef main

template <class Model>
void run(int kind, int frequency) {
    Model model;
    auto system = model.GetSystem();
    system->SetSolver(std::make_shared<ChSolverSparseLU>());
    system->SetTimestepperType(ChTimestepper::Type::HHT);
    auto stepper = std::static_pointer_cast<ChTimestepperHHT>(system->GetTimestepper());
    stepper->SetAlpha(-0.2);
    stepper->SetMaxIters(25);
    stepper->SetStepControl(false);
    stepper->SetRelTolerance(1e-11);
    stepper->SetAbsTolerances(1e-11);
    auto cart = system->GetBodies().at(1);
    auto bob = system->GetBodies().at(2);
    const double dt = 1.0 / frequency;
    for (int i = 1; i <= 2 * frequency; ++i) {
        if (!system->DoStepDynamics(dt))
            throw std::runtime_error("HHT step failed");
        if (i != 1 && i % (frequency / 32) != 0)
            continue;
        auto x = cart->GetPos().x();
        auto v = cart->GetPosDt().x();
        auto p = bob->GetPos();
        auto u = bob->GetPosDt();
        auto w = bob->GetAngVelParent().z();
        auto axis = bob->GetRot().Rotate(VECT_X);
        double error = (p - 0.5 * l2 * axis - cart->GetPos()).Length();
        double energy = 0.5 * (k1 * x * x + m1 * v * v + m2 * u.Length2() + J2 * w * w) + m2 * g * p.y();
        std::cout << k1 << ',' << kind << ',' << dt << ',' << system->GetChTime() << ',' << x << ',' << p.x() << ','
                  << p.y() << ',' << std::atan2(axis.y(), axis.x()) << ',' << v << ',' << u.x() << ',' << u.y() << ','
                  << w << ',' << std::max(error, std::abs(cart->GetPos().y())) << ',' << energy << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (double spring : {10., 1000.}) {
        k1 = spring;
        for (int frequency : {128, 256, 512, 1024}) {
            run<ChronoModelL>(0, frequency);
            run<ChronoModelM>(1, frequency);
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/slider-hht.csv"
