#!/usr/bin/env bash
# Reproduce the adaptive Newton iteration with Chrono_core. Based on
# demo_POST_timestepping.cpp example 4, using a hardening cubic spring.
# --policy as third argument emits the non-dividing growth/shrink and
# disabled-control cases, with cumulative terminated solves as the last column.
# --convergence emits one row per solve with the pre-correction norms,
# final update norms and rate estimate and both C++ report strings.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/step-control.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/timestepper/ChTimestepperHHT.h"
#include <iomanip>
#include <iostream>
using namespace chrono;

class Oscillator : public ChIntegrableIIorder {
  public:
    double time = 0, x = 0, v = 2, a = -1;
    unsigned int GetNumCoordsPosLevel() override { return 1; }
    unsigned int GetNumCoordsVelLevel() override { return 1; }
    unsigned int GetNumCoordsAccLevel() override { return 1; }
    void StateGather(ChState& X, ChStateDelta& V, double& T) override { X(0) = x; V(0) = v; T = time; }
    void StateScatter(const ChState& X, const ChStateDelta& V, const double T, UpdateFlags) override {
        x = X(0); v = V(0); time = T;
    }
    void StateGatherAcceleration(ChStateDelta& A) override { A(0) = a; }
    void StateScatterAcceleration(const ChStateDelta& A) override { a = A(0); }
    void LoadResidual_F(ChVectorDynamic<>& R, double c) override {
        R(0) -= c * ((30 + 1e5*x*x)*x + 0.5*v);
    }
    void LoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, double c) override {
        R(0) += c * w(0);
    }
    bool StateSolveCorrection(ChStateDelta& dv, ChVectorDynamic<>&, const ChVectorDynamic<>& R,
            const ChVectorDynamic<>&, double ca, double cv, double cx, const ChState&, const ChStateDelta&,
            double, bool, UpdateFlags, bool, bool) override {
        dv(0) = R(0) / (ca - cv * 0.5 - cx * (30 + 3e5*x*x));
        return true;
    }
    void LoadResidual_CqL(ChVectorDynamic<>&, const ChVectorDynamic<>&, double) override {}
    void LoadConstraint_C(ChVectorDynamic<>&, double, double, bool, double) override {}
    void LoadConstraint_Ct(ChVectorDynamic<>&, double, double) override {}
};

class Probe : public ChTimestepperHHT {
  public:
    using ChTimestepperHHT::ChTimestepperHHT;
    double step() const { return h; }
    unsigned int streak() const { return num_successful_steps; }
    void report(double id, double dt) const {
        std::cout << id << '\t' << dt << '\t' << max_iters << '\t' << step_control << '\t'
                  << GetNumStepIterations() << '\t' << GetNumTerminated() << '\t' << R_nrm << '\t' << C_nrm
                  << '\t' << Ds_nrm << '\t' << Dl_nrm << '\t' << GetEstimatedConvergenceRate()
                  << '\t' << GetResidualTestReport() << '\t' << GetConvergenceReport() << '\n';
    }
};

int main(int argc, char** argv) {
    const bool policy = argc > 1 && std::string(argv[1]) == "--policy";
    std::cout << std::setprecision(17);
    if (argc > 1 && std::string(argv[1]) == "--convergence") {
        for (double alpha : {0., -0.2}) {
            for (double dt : {0.25, 0.125}) {
                for (int limit : {1, 2, 3, 4, 5, 6, 7, 10, 11}) {
                    Oscillator model;
                    Probe hht(&model);
                    hht.SetAlpha(alpha);
                    hht.SetStepControl(limit >= 7);
                    hht.SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
                    hht.SetMaxIters(limit);
                    hht.SetRelTolerance(limit == 11 ? 0.1 : 1e-5);
                    hht.SetAbsTolerances(limit >= 7 ? 1e-3 : 1e-10);
                    hht.Advance(dt);
                    hht.report(alpha, dt);
                }
            }
        }
        return 0;
    }
    for (double alpha : {0., -0.2}) {
        Oscillator model;
        Probe stepper(&model);
        stepper.SetAlpha(alpha);
        stepper.SetStepControl(true);
        stepper.SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
        stepper.SetMaxIters(4);
        stepper.SetRelTolerance(1e-6);
        stepper.SetAbsTolerances(1e-10);
        if (policy) {
            stepper.SetMaxItersSuccess(4);
            stepper.SetRequiredSuccessfulSteps(2);
            stepper.SetStepIncreaseFactor(1.5);
            stepper.SetStepDecreaseFactor(0.375);
        }
        for (int i = 0; i < (policy ? 20 : 64); ++i) {
            if (policy) stepper.SetStepControl(i >= 4);
            stepper.Advance(0.0625);
            std::cout << alpha << ',' << model.time << ',' << model.x << ',' << model.v << ',' << model.a << ','
                      << stepper.step() << ',' << stepper.streak() << ',' << stepper.GetNumStepIterations();
            if (policy) std::cout << ',' << stepper.GetNumTerminated();
            std::cout << '\n';
        }
    }
    if (policy) {
        Oscillator osc;
        Probe hht(&osc);
        hht.SetStepControl(false);
        hht.AcceptTerminatedStep(false);
        hht.SetMaxIters(1);
        try {
            hht.Advance(0.0625);
        } catch (const std::runtime_error&) {
            return 0;
        }
        throw std::runtime_error("Expected failed fixed step");
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
if [[ ${3:-} == --convergence ]]; then
    "$tmp/reference" --convergence > "$out/step-control-convergence.txt"
elif [[ ${3:-} == --policy ]]; then
    "$tmp/reference" --policy > "$out/step-control-policy.csv"
else
    "$tmp/reference" > "$out/step-control.csv"
fi
