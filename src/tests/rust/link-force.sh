#!/usr/bin/env bash
# bash link-force.sh BUILD OUT
# ChLinkForce and the force terms of ChLinkLimit sampled over a grid of
# coordinate, rate and time. Headerless cpp.csv with two row kinds.
# Kind 0, ChLinkForce: 0, config, x, x_dt, t, actuator term, spring coefficient,
#   damping coefficient, total force.
# Kind 1, ChLinkLimit: 1, setup, x, x_dt, min, max, min cushion, max cushion,
#   active, penalty, lower row active, upper row active, violation, force,
#   polar angle max at 0 and 0.7, polar force at 0 and 0.7.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-force.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkForce.h"
#include "chrono/physics/ChLinkLimit.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionSineStep.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>

using namespace chrono;

std::shared_ptr<ChFunction> ramp(double a, double b) { return chrono_types::make_shared<ChFunctionRamp>(a, b); }
std::shared_ptr<ChFunction> sine(double a, double f, double p, double s) {
    return chrono_types::make_shared<ChFunctionSine>(a, f, p, s);
}
std::shared_ptr<ChFunction> step(double x1, double y1, double x2, double y2) {
    return chrono_types::make_shared<ChFunctionSineStep>(ChVector2d(x1, y1), ChVector2d(x2, y2));
}

void forces() {
    for (int cfg = 0; cfg < 4; ++cfg) {
        ChLinkForce f;
        if (cfg != 3) f.SetActive(true);
        f.SetActuatorForceTorque(3);
        f.SetSpringCoefficient(10);
        f.SetDampingCoefficient(2);
        if (cfg == 1) {
            f.SetActuatorModulation(ramp(0.25, 0.5));
            f.SetSpringModulation(ramp(1, 2));
            f.SetDamperModulation(sine(0.5, 0.75, 0.1, 1.5));
        }
        if (cfg == 2) {
            f.SetActuatorModulation(step(0.5, -1, 2, 2));
            f.SetSpringModulation(step(-1, 0.5, 1, 3));
            f.SetDamperModulation(chrono_types::make_shared<ChFunctionConst>(0.25));
        }
        for (double x : {-1.5, -0.25, 0.0, 0.5, 2.0})
            for (double v : {-2.0, 0.0, 0.75})
                for (double t : {0.0, 0.3, 1.7})
                    std::cout << "0," << cfg << ',' << x << ',' << v << ',' << t << ','
                              << f.GetCurrentActuatorForceTorque(x, v, t) << ','
                              << f.GetCurrentSpringCoefficient(x, v, t) << ','
                              << f.GetCurrentDampingCoefficient(x, v, t) << ','
                              << f.GetForceTorque(x, v, t) << '\n';
    }
}

ChLinkLimit make(int setup) {
    ChLinkLimit l;
    switch (setup) {
        case 0:  // defaults, zero cushions
            l.SetActive(true);
            break;
        case 1:
            l.SetMaxCushion(0.5);
            l.SetMinCushion(0.25);
            l.SetSpringCoefficientMax(800);
            l.SetDampingCoefficientMax(40);
            l.SetSpringCoefficientMin(1200);
            l.SetDampingCoefficientMin(60);
            l.SetActive(true);
            break;
        case 2:  // penalty only, wide cushions clipped by the setters, modulated
            l.SetPenalty(true);
            l.SetMax(2);
            l.SetMin(-2);
            l.SetMaxCushion(5);
            l.SetMinCushion(1.5);
            l.SetSpringModulationMax(ramp(1, 0.5));
            l.SetDamperModulationMin(sine(0.5, 1, 0, 1));
            l.SetSpringModulationMin(step(0, 0.5, 1, 2));
            l.SetActive(true);
            break;
        case 3:  // call order: the maximum drags the minimum, then the reverse
            l.SetMaxCushion(0.3);
            l.SetMinCushion(0.2);
            l.SetMax(-3);
            l.SetMin(4);
            l.SetMaxCushion(0.3);
            l.SetMinCushion(0.2);
            l.SetActive(true);
            break;
        case 4:  // inactive limit with cushions: GetForceTorque ignores the flag
            l.SetMaxCushion(0.5);
            l.SetMinCushion(0.5);
            l.constr_upper.SetActive(false);
            break;
        case 5:  // cushions thinner than 1e-7 take the unit normalised branch
            l.SetMaxCushion(5e-8);
            l.SetMinCushion(5e-8);
            l.SetMax(1);
            l.SetMin(-1);
            l.SetActive(true);
            l.constr_lower.SetActive(false);
            break;
        case 6:  // conical limit
            l.SetMax(1.2);
            l.SetMaxCushion(0.3);
            l.SetPolarAngleModulationMax(sine(0.2, 0.5, 0.1, 1.0));
            l.SetSpringModulationMax(ramp(1, 0.5));
            l.SetActive(true);
            break;
        case 7:  // cushion thicker than the polar angle
            l.SetMax(1.5);
            l.SetMaxCushion(1.4);
            l.SetPolarAngleModulationMax(sine(0.2, 0.5, 0.1, 0.5));
            l.SetDampingCoefficientMax(10);
            l.SetActive(true);
            break;
    }
    return l;
}

void limits() {
    for (int setup = 0; setup < 8; ++setup) {
        auto l = make(setup);
        std::vector<double> xs;
        for (int k = 0; k <= 64; ++k) xs.push_back(-3 + 0.125 * k);
        xs.push_back(l.GetMin());
        xs.push_back(l.GetMax());
        xs.push_back(l.GetMin() + l.GetMinCushion());
        xs.push_back(l.GetMax() - l.GetMaxCushion());
        for (double x : xs)
            for (double v : {-2.0, 0.0, 1.5})
                std::cout << "1," << setup << ',' << x << ',' << v << ',' << l.GetMin() << ',' << l.GetMax() << ','
                          << l.GetMinCushion() << ',' << l.GetMaxCushion() << ',' << l.IsActive() << ','
                          << l.IsPenalty() << ',' << l.constr_lower.IsActive() << ',' << l.constr_upper.IsActive() << ','
                          << l.GetViolation(x) << ',' << l.GetForceTorque(x, v) << ',' << l.GetPolarAngleMax(0) << ','
                          << l.GetPolarAngleMax(0.7) << ',' << l.GetPolarForce(x, v, 0) << ','
                          << l.GetPolarForce(x, v, 0.7) << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    forces();
    limits();
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
