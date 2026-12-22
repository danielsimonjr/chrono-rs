#!/usr/bin/env bash
# Usage: bash system-residuals.sh BUILD OUT [--solve|--explicit]
# Model, update, scale, initial and final lumping error, x and v,
# initial residual, trial vector, force, applied-only, Mv and diagonal results.
# --solve records model, stage, scatter, t, dt, mass factor, resulting time,
# supplied packed y, RHS, correction, acceleration, dy/dt, and resulting y.
# --explicit records model, method, stage, dt, t, solve count, lumping
# error, x/v/a. Stage zero is the initial state.
set -euo pipefail
case ${3:-} in
    "") file=system-residuals ;;
    --solve) file=system-solve ;;
    --explicit) file=system-explicit ;;
    *) exit 2 ;;
esac
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/system.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkTSDA.h"

using namespace chrono;

void emit(ChVectorConstRef value) {
    for (int i = 0; i < value.size(); ++i)
        std::cout << ',' << value[i];
}

void solve(ChSystemNSC& sys, int model) {
    ChIntegrable& first = sys;
    ChState x(&sys), y(&sys), post(&sys);
    ChStateDelta v(&sys), a(&sys), dy(&sys), correction(12,&sys);
    ChVectorDynamic<> rhs(12), lambda(0), qc(0);
    ChConstrParms penalty(500, 0);
    sys.StateSetup(x, v, a);
    first.StateSetup(y, dy);
    post.setZero(y.size(), &sys);
    if (x.size() != 14 || v.size() != 12 || sys.GetNumConstraints() != 0)
        throw std::runtime_error("unexpected free system size");
    for (int stage = 0; stage < 5; ++stage) {
        const double dt = (stage + 1) / 128.;
        const double t = 0.25 + 0.125 * stage;
        const double factor = 0.5 + 0.375 * stage;
        const bool scatter = stage % 2 == 0;
        for (int i = 0; i < 2; ++i) {
            auto q = QuatFromAngleX(0.8*i - 0.5*t) * QuatFromAngleZ(0.45 + 0.1*stage);
            x.segment<3>(7*i) = ChVector3d(2.5*i + t, 0.125 + i*t, -0.75 - t).eigen();
            x.segment<4>(7*i+3) = q.eigen();
        }
        for (int i = 0; i < 12; ++i) {
            v[i] = 0.325 * (i-6) - 0.5*stage;
            rhs[i] = (i+1) * t - 2.25;
        }
        y.head(14) = x;
        y.tail(12) = v;
        a.setZero(12, &sys);
        correction.setZero(12, &sys);
        auto args = (model & 4) ? &penalty : nullptr;
        auto flag = UpdateFlags::UPDATE_ALL;
        auto n = sys.GetSolverSolveCount();
        auto m = sys.GetSolverSetupCount();
        if (!sys.StateSolveA(a, lambda, x, v, t, dt, scatter, flag, args) ||
            !first.StateSolve(dy, lambda, y, t, dt, scatter, flag, args) ||
            !sys.StateSolveCorrection(correction, lambda, rhs, qc, factor, 0, 0,
                                      x, v, t, false, flag, true, true))
            throw std::runtime_error("system solve failed");
        if (sys.GetSolverSolveCount() != n+3 || sys.GetSolverSetupCount() != m+3 ||
            !a.isApprox(dy.tail(12)) || !v.isApprox(dy.head(12)))
            throw std::runtime_error("unexpected first-order solve");
        double post_time = 0.;
        first.StateGather(post, post_time);
        std::cout << model << ',' << stage << ',' << scatter << ',' << t << ',' << dt
                  << ',' << factor << ',' << post_time;
        emit(y);
        emit(rhs);
        emit(correction);
        emit(a);
        emit(dy);
        emit(post);
        std::cout << '\n';
    }
}

std::shared_ptr<ChTimestepperExplicit> explicit_stepper(int method, ChIntegrableIIorder* model) {
    switch(method) {
        case 0: return std::make_shared<ChTimestepperEulerExplicitIorder>(model);
        case 1: return std::make_shared<ChTimestepperEulerExplicitIIorder>(model);
        case 2: return std::make_shared<ChTimestepperEulerSemiImplicit>(model);
        case 3: return std::make_shared<ChTimestepperRungeKutta>(model);
        case 4: return std::make_shared<ChTimestepperHeun>(model);
        default: return std::make_shared<ChTimestepperLeapfrog>(model);
    }
}


void advance(ChSystemNSC& sys, int model, int method) {
    auto stepper = explicit_stepper(method, &sys);
    if (model & 4)
        stepper->SetConstraintsAsPenaltyON(500, 0);
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys);
    sys.StateSetup(x, v, a);
    for (int i = 0; i < a.size(); ++i)
        a[i] = (i-5) * 0.25;
    sys.StateScatterAcceleration(a);
    double t = 0.;
    for (int stage = 0; stage <= 8; ++stage) {
        auto body = sys.GetBodies()[0];
        if (stage == 3)
            body->AccumulateTorque(0, {1.25,-0.25,0.75}, true);
        if (stage == 6)
            body->EmptyAccumulator(0);
        double dt = stage == 0 ? 0 : (1 + (stage % 3)) / 256.;
        auto previous = sys.GetSolverSolveCount();
        if (stage)
            stepper->Advance(dt);
        sys.StateGather(x, v, t);
        sys.StateGatherAcceleration(a);
        std::cout << model << ',' << method << ',' << stage << ',' << dt << ',' << t
                  << ',' << sys.GetSolverSolveCount() - previous << ',' << stepper->GetLumpingError();
        emit(x);
        emit(v);
        emit(a);
        std::cout << '\n';
    }
}

void run(int model, bool solving, int method = -1) {
    ChSystemNSC sys;
    sys.SetNumThreads(1, 1, 1);
    if (solving) {
        if (model & 4)
            sys.SetSolver(std::make_shared<ChSolverLumped>());
        else
            sys.SetSolver(std::make_shared<ChSolverSparseLU>());
    }
    sys.SetGravitationalAcceleration({0.125, -3.5, 0.75});
    for (int i = 0; i < 3; ++i) {
        auto body = std::make_shared<ChBody>();
        body->SetFixed(i == 1);
        body->SetMass(1.25 + i);
        body->SetInertiaXX({0.75 + i, 1.5 + i, 2.25 + i});
        body->SetUseGyroTorque(model & 1);
        body->SetPos({1.25 * i, 0.125, -0.75});
        body->SetRot(QuatFromAngleX(0.5 * i) * QuatFromAngleZ(0.45));
        body->SetAngVelLocal({-1.25, 0.875 - i, 2.5});
        body->SetPosDt({-0.5, 0.25 * i, 0.125});
        body->AddAccumulator();
        body->AddAccumulator();
        if (solving && i == 2 && (model & 1)) {
            body->SetLimitSpeed(true);
            body->SetMaxLinVel(1.25f);
            body->SetMaxAngVel(0.75f);
        }
        sys.AddBody(body);
    }
    if (model & 2) {
        auto spring = std::make_shared<ChLinkTSDA>();
        spring->Initialize(sys.GetBodies()[0], sys.GetBodies()[2], true, {.25,.125,0}, {0,-.125,.25});
        spring->SetRestLength(1.375);
        spring->SetSpringCoefficient(12);
        spring->SetDampingCoefficient(2);
        sys.AddLink(spring);
    }
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    // TSDA distributes loads through solver-variable offsets.
    sys.DescriptorPrepareInject();
    if (sys.GetBodies()[2]->Variables().GetOffset() != 6)
        throw std::runtime_error("inactive or unassigned solver variables");
    if (method >= 0) {
        advance(sys,model,method);
        return;
    }
    if (solving) {
        solve(sys, model);
        return;
    }
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys);
    sys.StateSetup(x, v, a);
    double t = 0.;
    sys.StateGather(x, v, t);
    if (x.size() != 14 || v.size() != 12)
        throw std::runtime_error("unexpected dimensions");
    ChVectorDynamic<> r(12), w(12);
    for (int i = 0; i < 12; ++i) {
        r[i] = i * 0.125 - 0.75;
        w[i] = 0.5 - i * 0.25;
    }
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            auto body = sys.GetBodies()[i];
            if (j == 1) {
                body->AccumulateForce(0, {2.5,-0.25,0.75}, {0,1,-0.25}, i == 0);
                body->AccumulateTorque(1, {1,-1.25,0.5}, i != 0);
            }
            if (j == 2) {
                body->EmptyAccumulator(0);
                body->AccumulateTorque(1, {0.25,-0.5,0.125}, true);
            }
        }
        for (double scale : {1., -0.375, 0., 2.5}) {
            ChVectorDynamic<> force(r), applied(r), mv(r), md(r);
            double error = -1.125;
            sys.LoadResidual_F(force, scale);
            int off = 0;
            for (const auto& body : sys.GetBodies()) {
                if (body->IsFixed())
                    continue;
                static_cast<ChPhysicsItem&>(*body).IntLoadResidual_F_applied(off, applied, scale);
                off += 6;
            }
            sys.LoadResidual_Mv(mv, w, scale);
            sys.LoadLumpedMass_Md(md, error, scale);
            std::cout << model << ',' << j << ',' << scale << ',' << -1.125 << ',' << error;
            emit(x);
            emit(v);
            emit(r);
            emit(w);
            emit(force);
            emit(applied);
            emit(mv);
            emit(md);
            std::cout << '\n';
        }
    }
}

int main(int argc, char** argv) {
    bool solving = argc == 2 && std::string(argv[1]) == "system-solve";
    std::cout << std::setprecision(17);
    if (argc == 2 && std::string(argv[1]) == "system-explicit") {
        for (int model : {1,2,5,7})
            for (int method = 0; method < 6; ++method)
                run(model, true, method);
        return 0;
    }
    for (int model = 0; model < (solving ? 8 : 4); ++model)
        run(model, solving);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/system.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/system"
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$out/system" "$file" > "$out/$file.csv"
