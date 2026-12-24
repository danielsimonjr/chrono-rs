#!/usr/bin/env bash
# bash newmark-archive.sh BUILD OUT [REWRITTEN_DIR]
# Standalone ChTimestepperNewmark records and post-import LinkLock/LinkMate solves.
# CSV: case, frame, original and clamped gamma/beta, Jacobian mode, iteration
# limit, step and cumulative work, termination count, time, two-body planar
# q/v/a, ten multipliers. Case with beta=0 is exercised on a linear ODE only.
# Omit REWRITTEN_DIR to regenerate value and shared pointer JSON records.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/newmark-archive.XXXXXXXX")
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

const double gamma_in[] = {.6, .5, .2, 1.4, .9, .5, .75, .6};
const double beta_in[] = {.3, .25, 1./6, 2., -.1, .25, .45, .3};

class Oscillator : public ChIntegrableIIorder {
  public:
    double time = 0, x = 0.25, v = -1.2, a = (1 - 3.5*x - .25*v)/2, load = 1;
    unsigned int GetNumCoordsPosLevel() override { return 1; }
    unsigned int GetNumCoordsVelLevel() override { return 1; }
    unsigned int GetNumCoordsAccLevel() override { return 1; }
    void StateGather(ChState& X, ChStateDelta& V, double& T) override { X(0) = x; V(0) = v; T = time; }
    void StateScatter(const ChState& X, const ChStateDelta& V, const double T, UpdateFlags) override {
        x = X(0); v = V(0); time = T;
    }
    void StateGatherAcceleration(ChStateDelta& A) override { A(0) = a; }
    void StateScatterAcceleration(const ChStateDelta& A) override { a = A(0); }
    void LoadResidual_F(ChVectorDynamic<>& R, double c) override { R(0) += c*(load - 3.5*x - .25*v); }
    void LoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, double c) override { R(0) += c*2*w(0); }
    bool StateSolveCorrection(ChStateDelta& dv, ChVectorDynamic<>&, const ChVectorDynamic<>& R,
            const ChVectorDynamic<>&, double ca, double cv, double cx, const ChState&, const ChStateDelta&,
            double, bool, UpdateFlags, bool, bool) override {
        dv(0) = R(0) / (2*ca - cv*.25 - cx*3.5);
        return true;
    }
    void LoadResidual_CqL(ChVectorDynamic<>&, const ChVectorDynamic<>&, double) override {}
    void LoadConstraint_C(ChVectorDynamic<>&, double, double, bool, double) override {}
    void LoadConstraint_Ct(ChVectorDynamic<>&, double, double) override {}
};

void linear(int id, std::ostream& out) {
    Oscillator model;
    ChTimestepperNewmark stepper(&model);
    stepper.SetGammaBeta(gamma_in[id], beta_in[id]);
    for (int i=1; i<=32; ++i) {
        model.load = i<=10 ? 1 : i<=20 ? -2 : 0;
        stepper.Advance(1./32);
        out << id << ',' << i << ',' << model.time << ',' << model.load << ','
            << model.x << ',' << model.v << ',' << model.a << '\n';
    }
}

template<class Model>
void run(int id, int argc, char** argv, ChTimestepperImplicit::JacobianUpdate mode, std::ostream& trace) {
    using Mode = ChTimestepperImplicit::JacobianUpdate;
    const bool refresh = mode == Mode::EVERY_ITERATION;
    Model model;
    auto system = model.GetSystem();
    auto spring = std::dynamic_pointer_cast<ChLinkTSDA>(system->GetLinks().at(0));
    system->SetSolver(std::make_shared<ChSolverSparseLU>());
    auto original = std::make_shared<ChTimestepperNewmark>(system.get());
    if (id) {
        original->SetGammaBeta(gamma_in[id], beta_in[id]);
        original->SetMaxIters(id == 7 ? 1 : 7+id);
        original->SetRelTolerance(1e-5);
        original->SetAbsTolerances(1e-8, 2e-8);
        original->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
        original->SetStepControl(false);
        original->AcceptTerminatedStep(false);
        original->SetVerbose(true);
        original->SetTime(2.5);
    }
    bool pointer = id % 2;
    auto json = pointer ? save(original) : save(*original);
    auto name = "/newmark-archive-" + std::to_string(id) + ".json";
    if (mode == Mode::EVERY_STEP && argc == 2)
        std::ofstream(std::string(argv[1]) + name) << json;
    std::ifstream in(std::string(argv[argc-1]) + name);
    if (!in) throw std::runtime_error("Missing archive " + name);
    ChArchiveInJSON archive(in);
    std::shared_ptr<ChTimestepperNewmark> timestepper;
    if (pointer) {
        archive >> CHNVP(timestepper);
    } else {
        timestepper = std::make_shared<ChTimestepperNewmark>();
        archive >> CHNVP(*timestepper, "timestepper");
    }
    if (!timestepper || timestepper->GetTypeAsString() != "NEWMARK" || timestepper->GetTime() != 0 ||
        timestepper->GetIntegrable() || timestepper->GetNumIterations() ||
        timestepper->GetJacobianUpdateMethod() != ChTimestepperImplicit::JacobianUpdate::EVERY_STEP)
        throw std::runtime_error("Unexpected restored controls " + name);
    if ((pointer ? save(timestepper) : save(*timestepper)) != json)
        throw std::runtime_error("Changed serialized fields " + name);
    if (id == 4) return; // beta == 0 cannot enforce a position constraint
    timestepper->SetJacobianUpdateMethod(mode);
    timestepper->SetIntegrable(system.get());
    system->SetTimestepper(timestepper);
    for (int i = 1; i <= 12; ++i) {
        spring->SetSpringCoefficient(i >= 5 && i <= 8 ? 8000. : 10.);
        system->Update(UpdateFlags::UPDATE_ALL);
        if (!system->DoStepDynamics(1./64))
            throw std::runtime_error("NEWMARK step failed");
        const auto& x = timestepper->GetStatePos();
        const auto& v = timestepper->GetStateVel();
        const auto& a = timestepper->GetStateAcc();
        const auto& l = timestepper->GetLagrangeMultipliers();
        trace << id << ',' << i << ',' << gamma_in[id] << ',' << beta_in[id] << ','
                  << timestepper->GetGamma() << ',' << timestepper->GetBeta() << ',' << refresh << ','
                  << timestepper->GetMaxIters() << ',' << timestepper->GetNumStepIterations() << ','
                  << timestepper->GetNumStepSetupCalls() << ',' << timestepper->GetNumStepSolveCalls() << ','
                  << timestepper->GetNumIterations() << ','
                  << timestepper->GetNumSetupCalls() << ',' << timestepper->GetNumSolveCalls() << ','
                  << timestepper->GetNumTerminated() << ',' << timestepper->GetTime() << ',' << x[0] << ',' << x[7] << ',' << x[8] << ','
                  << 2*std::atan2(x[13], x[10]);
        for (int j : {0, 6, 7, 11}) trace << ',' << v[j];
        for (int j : {0, 6, 7, 11}) trace << ',' << a[j];
        for (int j = 0; j < l.size(); ++j) trace << ',' << l[j];
        trace << '\n';
    }
}
int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    std::ofstream out(std::string(argv[1]) + "/newmark-linear.csv");
    out << std::setprecision(17);
    for (int id = 0; id < 8; ++id) {
        linear(id, out);
        // Newmark forces Setup on each Advance, even under NEVER and
        // AUTOMATIC. Verify identical trajectories before sharing the CSV.
        using Mode = ChTimestepperImplicit::JacobianUpdate;
        std::string base;
        for (auto mode : {Mode::EVERY_STEP, Mode::EVERY_ITERATION, Mode::NEVER, Mode::AUTOMATIC}) {
            std::ostringstream trace;
            trace << std::setprecision(17);
            if (id%2) run<ChronoModelM>(id, argc, argv, mode, trace);
            else run<ChronoModelL>(id, argc, argv, mode, trace);
            if (mode == Mode::EVERY_STEP) base = trace.str();
            if (mode == Mode::EVERY_STEP || mode == Mode::EVERY_ITERATION)
                std::cout << trace.str();
            else if (base != trace.str())
                throw std::runtime_error("Unexpected Newmark factor reuse");
        }
    }
    Oscillator model;
    ChTimestepperNewmark reject(&model);
    reject.SetMaxIters(1);
    reject.AcceptTerminatedStep(false);
    try { reject.Advance(.01); }
    catch (const std::runtime_error&) { return 0; }
    throw std::runtime_error("nonconvergence should throw");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "${@:3}" > "$out/newmark-archive.csv"
if [[ $# == 2 ]]; then
    sed -i 's/[[:blank:]]*$//' "$out"/newmark-archive-*.json
fi
