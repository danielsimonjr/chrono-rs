#!/usr/bin/env bash
# bash slider-control.sh BUILD OUT
# Each accepted endpoint has the interval's alpha, frame, stiffness, final h,
# streak, accepted/rejected counts and total Newton iterations, then endpoint
# time, energy, drift, four coordinates, four velocities, four accelerations,
# and the horizontal and vertical reaction multipliers on the pendulum.
# --policy as third argument emits the non-dividing growth/shrink and
# disabled-control cases, with cumulative terminated solves as the last column.
# --convergence emits one row per solve with the pre-correction norms,
# final update norms and rate estimate and both C++ report strings.
# --newmark instead captures the fixed Newmark correction counts,
# infinity-norm residuals, two reactions and all four coordinates.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "$out/slider-control.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/timestepper/ChTimestepperHHT.h"
#include <Eigen/LU>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace chrono;

// As in utest_CH_slider_pend, with the cart's locked directions eliminated.
// Use world x,y constraints rather than a rotating LinkMate frame. This keeps
// the error weights on the same two physical multipliers as the planar model.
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

struct Sample {
    double time, energy, drift;
    Eigen::Vector4d q, v, a;
    Eigen::Vector2d lambda;
};

class Slider : public ChIntegrableIIorder {
  public:
    Probe hht{this};
    double time = 0, spring = 10;
    Eigen::Vector4d q{0, 0.5, 0, 0}, v = Eigen::Vector4d::Zero(), a = Eigen::Vector4d::Zero();
    Eigen::Vector2d lambda = Eigen::Vector2d::Zero();
    std::vector<Sample> accepted;
    int attempts = 0;
    double previous = 0;

    unsigned int GetNumCoordsPosLevel() override { return 4; }
    unsigned int GetNumCoordsVelLevel() override { return 4; }
    unsigned int GetNumCoordsAccLevel() override { return 4; }
    unsigned int GetNumConstraints() override { return 2; }
    void StateGather(ChState& X, ChStateDelta& V, double& T) override { X = q; V = v; T = time; }
    void StateScatter(const ChState& X, const ChStateDelta& V, const double T, UpdateFlags) override {
        q = X; v = V; time = T;
    }
    void StateGatherAcceleration(ChStateDelta& A) override { A = a; }
    void StateScatterAcceleration(const ChStateDelta& A) override { a = A; }
    void StateGatherReactions(ChVectorDynamic<>& L) override { L = lambda; }
    void StateScatterReactions(const ChVectorDynamic<>& L) override { lambda = L; }
    Eigen::Vector2d constraint() const {
        return {q[1] - q[0] - 0.5 * std::cos(q[3]), q[2] - 0.5 * std::sin(q[3])};
    }
    Eigen::Matrix<double, 2, 4> J() const {
        Eigen::Matrix<double, 2, 4> result;
        result << -1, 1, 0, 0.5 * std::sin(q[3]), 0, 0, 1, -0.5 * std::cos(q[3]);
        return result;
    }
    void record() {
        if (time == previous) return;  // beginning of outer interval or retry
        if (time < previous) throw std::runtime_error("non-monotonic accepted times");
        previous = time;
        double energy = 0.5 * (v.squaredNorm() + spring*q[0]*q[0]) + 10*q[2];
        accepted.push_back({time, energy, constraint().norm(), q, v, hht.GetStateAcc(), hht.GetLagrangeMultipliers()});
    }
    void LoadConstraintJacobians() override {
        // Called once from PrepareStep at the last accepted state, including
        // the state restored after a failed attempt. The final point is
        // recorded separately after Advance returns.
        record();
        ++attempts;
    }
    void LoadResidual_F(ChVectorDynamic<>& R, double c) override {
        R[0] -= c * spring * q[0];
        R[2] -= c * 10;
    }
    void LoadResidual_Mv(ChVectorDynamic<>& R, const ChVectorDynamic<>& w, double c) override { R += c*w; }
    void LoadResidual_CqL(ChVectorDynamic<>& R, const ChVectorDynamic<>& L, double c) override {
        R += c * J().transpose() * L;
    }
    void LoadConstraint_C(ChVectorDynamic<>& C, double c, double, bool, double) override { C += c*constraint(); }
    void LoadConstraint_Ct(ChVectorDynamic<>&, double, double) override {}
    bool StateSolveCorrection(ChStateDelta& da, ChVectorDynamic<>& dl, const ChVectorDynamic<>& R,
            const ChVectorDynamic<>& C, double ca, double, double, const ChState&, const ChStateDelta&,
            double, bool, UpdateFlags, bool, bool) override {
        // Independent full saddle-point solve. Update the constraint rows
        // every iteration but omit force derivatives, like a non-stiff TSDA.
        Eigen::MatrixXd K = Eigen::MatrixXd::Zero(6, 6);
        K.topLeftCorner(4,4).diagonal().setConstant(ca);
        K.topRightCorner(4,2) = -J().transpose();
        K.bottomLeftCorner(2,4) = J();
        Eigen::VectorXd b(6);
        b << R, -C;
        Eigen::VectorXd correction = K.partialPivLu().solve(b);
        da = correction.head(4);
        dl = correction.tail(2);
        return true;
    }
};

class NewmarkProbe : public ChTimestepperNewmark {
  public:
    using ChTimestepperNewmark::ChTimestepperNewmark;
    double dynamics() const { return R_nrm; }
    double violation() const { return C_nrm; }
};

int main(int argc, char** argv) {
    const bool policy = argc > 1 && std::string(argv[1]) == "--policy";
    std::cout << std::setprecision(17);
    if (argc > 1 && std::string(argv[1]) == "--newmark") {
        for (double gamma : {0.6, 0.5}) {
            Slider model;
            NewmarkProbe stepper(&model);
            stepper.SetGammaBeta(gamma, 0.5*gamma);
            stepper.SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
            stepper.SetMaxIters(8);
            stepper.SetAbsTolerances(1e-8, 2e-8);
            for (int frame=1; frame<=16; ++frame) {
                model.spring = frame >= 5 && frame <= 8 ? 8000. : 10.;
                stepper.Advance(1./64);
                std::cout << gamma << ',' << frame << ',' << stepper.GetNumStepIterations()
                          << ',' << stepper.GetNumTerminated() << ',' << stepper.dynamics()
                          << ',' << stepper.violation() << ',' << model.time;
                for (const auto* v : {&model.q, &model.v, &model.a})
                    for (int j=0; j<4; ++j) std::cout << ',' << (*v)[j];
                std::cout << ',' << model.lambda[0] << ',' << model.lambda[1] << '\n';
            }
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--convergence") {
        for (double alpha : {-0.2, -0.1}) {
            for (double dt : {0.25, 0.125}) {
                for (int limit : {1, 2, 3, 4}) {
                    Slider model;
                    auto& hht = model.hht;
                    hht.SetAlpha(alpha);
                    hht.SetStepControl(false);
                    hht.SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
                    hht.SetMaxIters(limit);
                    hht.SetRelTolerance(1e-5);
                    hht.SetAbsTolerances(1e-8, 1e-6);
                    hht.Advance(dt);
                    hht.report(alpha, dt);
                }
            }
        }
        return 0;
    }
    for (double alpha : {-0.2, -0.1}) {
        Slider model;
        auto& hht = model.hht;
        hht.SetAlpha(alpha);
        hht.SetStepControl(true);
        hht.SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
        hht.SetMaxIters(6);
        hht.SetRelTolerance(1e-5);
        hht.SetAbsTolerances(1e-8);
        if (policy) {
            hht.SetMaxItersSuccess(5);
            hht.SetRequiredSuccessfulSteps(2);
            hht.SetStepIncreaseFactor(1.5);
            hht.SetStepDecreaseFactor(0.375);
        }
        for (int i = 1; i <= (policy ? 18 : 32); ++i) {
            if (policy) {
                hht.SetStepControl(i > 4);
                hht.SetMaxIters(i > 4 ? 6 : 2);
            }
            model.spring = i >= 7 && i <= 12 ? 8000 : 10;
            model.accepted.clear();
            model.attempts = 0;
            hht.Advance(1./32);
            model.record();
            if ((!policy && model.time != i/32.) || model.accepted.empty()) throw std::runtime_error("incomplete interval");
            int count = static_cast<int>(model.accepted.size());
            for (const auto& s : model.accepted) {
                std::cout << alpha << ',' << i << ',' << model.spring << ',' << hht.step() << ',' << hht.streak()
                          << ',' << count << ',' << model.attempts-count << ',' << hht.GetNumStepIterations()
                          << ',' << s.time << ',' << s.energy << ',' << s.drift;
                for (int j = 0; j < 4; ++j) std::cout << ',' << s.q[j];
                for (int j = 0; j < 4; ++j) std::cout << ',' << s.v[j];
                for (int j = 0; j < 4; ++j) std::cout << ',' << s.a[j];
                std::cout << ',' << s.lambda[0] << ',' << s.lambda[1];
                if (policy) std::cout << ',' << hht.GetNumTerminated();
                std::cout << '\n';
            }
        }
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
if [[ ${3:-} == --newmark ]]; then
    "$tmp/reference" --newmark > "$out/newmark-slider.csv"
elif [[ ${3:-} == --convergence ]]; then
    "$tmp/reference" --convergence > "$out/slider-control-convergence.txt"
elif [[ ${3:-} == --policy ]]; then
    "$tmp/reference" --policy > "$out/slider-control-policy.csv"
else
    "$tmp/reference" > "$out/slider-control.csv"
fi
