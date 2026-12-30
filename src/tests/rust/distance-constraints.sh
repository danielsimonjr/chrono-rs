#!/usr/bin/env bash
# Usage: bash distance-constraints.sh BUILD OUT [--solve|--projected|--links|--descriptor]
# Per row model, stage, scale, clamp (-1 means off), interval, time, x,
# v, trial velocity, multipliers, initial Qc and R, gap and scaled/clamped C,
# Ct, Cq*v, Cq'*L, centered/forward bias, then Jacobian in column order.
# --solve emits model, method, stage, dt, t, factor, x, v, a, rhs, Qc, dv,
# correction multipliers, acceleration, multipliers, solver calls, end t,
# end x, v, a, gathered multipliers and link reactions.
# --projected emits model, method, penalty flag, stage, dt, stabilization,
# recovery, iteration limit, tolerance, warm flag, calls, iteration count,
# incoming violation, t, x, v, a, gathered multipliers and link reactions.
# --links emits model, stage, relative flag, auto flag, body pose x,
# link mode, counts, imposed/current distance, violation, local and world
# endpoints, relative link frames (position, WXYZ), original imposed length.
# --descriptor emits model, stage, offsets, load scale, clamp, reaction
# scale, x, v, R, L, Qc (padded), unknowns, RHS, product, accumulated
# biases, reset biases, test unknowns, padded output v and L, reactions.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/distance.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChSystemDescriptor.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkDistance.h"

using namespace chrono;

void emit(ChVectorConstRef value) {
    for (int i = 0; i < value.size(); ++i)
        std::cout << ',' << value[i];
}

void initialize(ChSystemNSC& sys, int model) {
    sys.SetNumThreads(1,1,1);
    for (int i = 0; i < 3; ++i) {
        auto b = std::make_shared<ChBody>();
        b->SetFixed(i == 1);
        b->SetMass(1.25 + i);
        b->SetInertiaXX({0.75+i,1.5+i,2.25+i});
        sys.AddBody(b);
    }
    auto link = [&](int a, int b, ChVector3d ra, ChVector3d rb, double length, int mode) {
        auto rod = std::make_shared<ChLinkDistance>();
        rod->Initialize(sys.GetBodies()[a], sys.GetBodies()[b], true, ra, rb, false, length,
                        static_cast<ChLinkDistance::Mode>(mode));
        sys.AddLink(rod);
    };
    link(0,1,{0.25,-0.125,0.375},{0.75,0.25,0},1.5,model);
    link(0,2,{-0.5,0.25,0.125},{0.125,0.5,0.25},2.125,model == 0 ? 0 : 3-model);
    link(2,1,{0,0,0},{0,0,0},2.25,0);
    sys.Setup();
    sys.Update(UpdateFlags::UPDATE_ALL);
    sys.DescriptorPrepareInject();
    if (sys.GetNumConstraints()!=3 || sys.GetNumCoordsVelLevel()!=12)
        throw std::runtime_error("incorrect state dimensions");
}

void rows(ChSystemNSC& sys, int model) {
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys);
    sys.StateSetup(x,v,a);
    ChVectorDynamic<> w(12), lambda(3), qc(3), r(12);
    lambda << -0.75, 2.25, 0.125;
    qc << 0.125, -0.25, 0.375;
    for (int i=0; i<12; ++i) {
        r[i] = i*0.0625 - 0.25;
        w[i] = (5-i)*0.375;
    }
    for (int stage=0; stage<4; ++stage) {
        const double t = stage == 3 ? 1e8 : 0.125*stage;
        const double interval = stage==0 ? 0. : stage==3 ? 1e-8 : 0.00025;
        for (int i=0; i<2; ++i) {
            x.segment<3>(7*i) = ChVector3d(-0.5+2.875*i, 0.25+stage*0.25, 0.25*i-0.125*stage).eigen();
            auto q = QuatFromAngleY(0.3+0.4*i)*QuatFromAngleX(-0.2*stage+0.1);
            x.segment<4>(7*i+3) = q.eigen();
        }
        for (int i=0; i<12; ++i)
            v[i] = (i-6)*0.25+0.125*stage;
        sys.StateScatter(x,v,t,UpdateFlags::UPDATE_ALL);
        for (double scale : {-1.25,0.75}) {
            double clamp = stage == 0 ? -1. : 0.25;
            ChVectorDynamic<> gap(3), c(qc), ct(qc), product(qc), transpose(r), bias(qc), ahead(qc);
            gap.setZero();
            sys.LoadConstraint_C(gap,1.,0.);
            sys.LoadConstraint_C(c,scale,2.,clamp>=0,clamp);
            sys.LoadConstraint_Ct(ct,scale,3.);
            sys.LoadConstraint_Cqv(product,w,scale);
            sys.LoadResidual_CqL(transpose,lambda,scale);
            sys.LoadConstraint_Bias(bias,x,v,t,scale,interval,false,UpdateFlags::UPDATE_ALL);
            sys.LoadConstraint_Bias(ahead,x,v,t,scale,interval,true,UpdateFlags::UPDATE_ALL);
            std::cout << model << ',' << stage << ',' << scale << ',' << clamp << ',' << interval << ',' << t;
            emit(x);
            emit(v);
            emit(w);
            emit(lambda);
            emit(qc);
            emit(r);
            emit(gap);
            emit(c);
            emit(ct);
            emit(product);
            emit(transpose);
            emit(bias);
            emit(ahead);
            for (int k=0; k<12; ++k) {
                ChVectorDynamic<> basis(12), column(3);
                basis.setZero();
                column.setZero();
                basis[k] = 1;
                sys.LoadConstraint_Cqv(column,basis,1.);
                emit(column);
            }
            std::cout << '\n';
        }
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


void seed(ChSystemNSC& sys, ChState& x, ChStateDelta& v, ChStateDelta& a) {
    double t = 0.125;
    for (int i=0; i<2; ++i) {
        x.segment<3>(7*i) = ChVector3d(-0.5+2.875*i, 0.5, 0.25*i-0.125).eigen();
        auto q = QuatFromAngleY(0.3+0.4*i)*QuatFromAngleX(-0.1);
        x.segment<4>(7*i+3) = q.eigen();
    }
    for (int i=0; i<12; ++i) {
        v[i] = (i-6)*0.25+0.125;
        a[i] = (i-5)*0.25;
    }
    auto flag = UpdateFlags::UPDATE_ALL;
    sys.StateScatter(x,v,t,flag);
    sys.StateScatterAcceleration(a);
}

void solve(int model, int method) {
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration({0,0,0});
    if (model)
        sys.SetSolver(std::make_shared<ChSolverLumped>());
    else
        sys.SetSolver(std::make_shared<ChSolverSparseLU>());
    initialize(sys,0);
    auto stepper = explicit_stepper(method, &sys);
    ChConstrParms penalty(20.,3.);
    if (model)
        stepper->SetConstraintsAsPenaltyON(20.,3.);
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys), dv(12,&sys);
    sys.StateSetup(x,v,a);
    seed(sys,x,v,a);
    auto flag = UpdateFlags::UPDATE_ALL;
    double t=0.125;
    for (int stage=0; stage<6; ++stage) {
        double dt = (1+stage%3)/256.;
        double factor = 0.5 + stage*0.25;
        ChVectorDynamic<> rhs(12), qc(3), lambda(3);
        qc << 0.125, -0.25, 0.375;
        for (int i=0; i<12; ++i)
            rhs[i] = i*0.0625 - t;
        sys.StateGather(x,v,t);
        sys.StateGatherAcceleration(a);
        std::cout << model << ',' << method << ',' << stage << ',' << dt << ',' << t << ',' << factor;
        emit(x);
        emit(v);
        emit(a);
        emit(rhs);
        emit(qc);
        dv.setZero(12,&sys);
        lambda.setZero();
        if (!model && !sys.StateSolveCorrection(dv,lambda,rhs,qc,factor,0,0,x,v,t,false,flag,true,true))
            throw std::runtime_error("correction failed");
        emit(dv);
        emit(lambda);
        if (!sys.StateSolveA(a,lambda,x,v,t,dt,stage%2,flag,model ? &penalty : nullptr))
            throw std::runtime_error("acceleration failed");
        emit(a);
        emit(lambda);
        auto before = sys.GetSolverSolveCount();
        stepper->Advance(dt);
        sys.StateGather(x,v,t);
        sys.StateGatherAcceleration(a);
        sys.StateGatherReactions(lambda);
        std::cout << ',' << sys.GetSolverSolveCount()-before << ',' << t;
        emit(x);
        emit(v);
        emit(a);
        emit(lambda);
        for (const auto& link : sys.GetLinks())
            std::cout << ',' << link->GetReaction2().force.x();
        std::cout << '\n';
    }
}

// ChIntegrableIIorder::StateSolveA passes an uninitialized L_discarded to
// the penalty solver. Even with zero iterations LumpedPSOR reads this as
// a warm start. Give the inner predictor a defined zero seed. Leave the
// outer projection's actual dt * L_expl warm start and both solves intact.
class ProjectionSystem : public ChSystemNSC {
  public:
    bool StateSolveCorrection(ChStateDelta& dv, ChVectorDynamic<>& lambda,
                              const ChVectorDynamic<>& r, const ChVectorDynamic<>& qc,
                              double ca, double cv, double cx, const ChState& x,
                              const ChStateDelta& v, double t, bool scatter,
                              UpdateFlags flags, bool setup, bool analyze) override {
        auto solver = std::dynamic_pointer_cast<ChSolverLumpedPSOR>(GetSolver());
        if (solver && solver->GetMaxIterations()==0)
            lambda.setZero();
        return ChSystemNSC::StateSolveCorrection(dv, lambda, r, qc, ca, cv, cx,
                                                 x, v, t, scatter, flags, setup, analyze);
    }
};

void projected(int model, int method, bool penalty) {
    ProjectionSystem sys;
    sys.SetGravitationalAcceleration({0,0,0});
    auto solver = std::make_shared<ChSolverLumpedPSOR>();
    solver->SetOmega(0.95);
    solver->SetSharpnessLambda(0.9);
    sys.SetSolver(solver);
    auto inner = explicit_stepper(method, &sys);
    if (penalty)
        inner->SetConstraintsAsPenaltyON(20.,3.);
    auto stepper = std::make_shared<ChTimestepperExplicitProjected>(&sys,inner);
    sys.SetTimestepper(stepper);
    initialize(sys, model);
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys);
    sys.StateSetup(x,v,a);
    seed(sys,x,v,a);
    double t=0.;
    ChVectorDynamic<> lambda(3);
    for (int stage=0; stage<5; ++stage) {
        double dt = stage==0 ? 0. : (1+stage%3)/256.;
        double stabilization = stage<2 ? 0.8 : stage==2 ? 0. : 0.625;
        double recovery = stage<2 ? 0. : stage==2 ? 1. : 0.25;
        int limit = stage<2 ? 1 : stage==2 ? 3 : stage==3 ? 8 : 100;
        double tolerance = stage==4 ? 1e-6 : 0.;
        bool warm = stage>=3;
        solver->SetMaxIterations(limit);
        solver->SetTolerance(tolerance);
        solver->EnableWarmStart(warm);
        stepper->SetStabilizationFactor(stabilization);
        stepper->SetMaxPenetrationRecoverySpeed(recovery);
        auto before = sys.GetSolverSolveCount();
        if (stage)
            stepper->Advance(dt);
        sys.StateGather(x,v,t);
        sys.StateGatherAcceleration(a);
        sys.StateGatherReactions(lambda);
        if (solver->GetMaxIterations()!=limit || !a.allFinite() || !lambda.allFinite())
            throw std::runtime_error("failed projected step");
        std::cout << model << ',' << method << ',' << penalty << ',' << stage << ',' << dt
                  << ',' << stabilization << ',' << recovery << ',' << limit << ',' << tolerance << ',' << warm
                  << ',' << sys.GetSolverSolveCount()-before << ',' << (stage ? solver->GetIterations() : 0)
                  << ',' << (stage ? solver->GetError() : 0.) << ',' << t;
        emit(x);
        emit(v);
        emit(a);
        emit(lambda);
        for (const auto& link : sys.GetLinks())
            std::cout << ',' << link->GetReaction2().force.x();
        std::cout << '\n';
    }
}

void links(int model) {
    ChSystemNSC sys;
    sys.SetNumThreads(1,1,1);
    auto a = std::make_shared<ChBody>();
    auto b = std::make_shared<ChBody>();
    sys.AddBody(a);
    sys.AddBody(b);
    const bool relative = model%2;
    const bool automatic = model<3;
    if (model>0) {
        a->SetPos({0.75,-0.5,0.25});
        b->SetPos({-1.25,0.25,1.125});
        a->SetRot(QuatFromAngleX(0.125)*QuatFromAngleZ(-0.875));
        b->SetRot(QuatFromAngleY(-0.625)*QuatFromAngleZ(0.25));
    }
    auto original=std::make_shared<ChLinkDistance>();
    // Parallel to the suggested frame Y axis when model==0.
    ChVector3d p(0.125,-0.25,0.5), q(0.125,1.25,0.5);
    original->Initialize(a,b,relative,p,q,automatic,2.75,
                         static_cast<ChLinkDistance::Mode>(model%3));
    sys.AddLink(original);
    auto link=original;
    ChState x(14,&sys);
    ChStateDelta v(12,&sys);
    for (int stage=0; stage<6; ++stage) {
        if (stage==1) {
            link->SetEndPoint1Rel({0.25,0.125,-0.25});
            link->SetEndPoint2Abs({-0.5,0.375,1.25});
        }
        if (stage==2) {
            a->SetPos({1.25,0.25,-0.125});
            b->SetPos({-1.75,0.375,0.5});
            a->SetRot(QuatFromAngleZ(-0.75)*QuatFromAngleX(0.5));
            b->SetRot(QuatFromAngleX(-0.5)*QuatFromAngleY(0.625));
        }
        if (stage==3) {
            link->SetEndPoint1Abs({0.25,-1.5,0.75});
            link->SetEndPoint2Rel({0.125,0.25,-0.625});
            link->SetMode(static_cast<ChLinkDistance::Mode>((model+1)%3));
            link->SetImposedDistance(1.75);
        }
        if (stage==4) {
            link=std::shared_ptr<ChLinkDistance>(original->Clone());
            // Check the copy before Update can reconstruct the missing state.
            if (link->GetConstraintViolation()[0] != original->GetConstraintViolation()[0])
                throw std::runtime_error("distance clone lost the signed gap");
            sys.AddLink(link);
        }
        if (stage==5) {
            link->SetMode(static_cast<ChLinkDistance::Mode>((model+2)%3));
            link->SetImposedDistance(3.125);
            link->SetEndPoint1Rel({-0.375,0.625,0.5});
        }
        sys.Setup();
        sys.Update(UpdateFlags::UPDATE_ALL);
        double t=0.;
        sys.StateGather(x,v,t);
        std::cout << model << ',' << stage << ',' << relative << ',' << automatic;
        emit(x);
        std::cout << ',' << static_cast<int>(link->GetMode())
                  << ',' << link->GetNumConstraintsBilateral() << ',' << link->GetNumConstraintsUnilateral()
                  << ',' << link->GetImposedDistance() << ',' << link->GetCurrentDistance()
                  << ',' << link->GetConstraintViolation()[0];
        for (const auto& point : {link->GetEndPoint1Rel(),link->GetEndPoint2Rel(),
                                  link->GetEndPoint1Abs(),link->GetEndPoint2Abs()})
            std::cout << ',' << point.x() << ',' << point.y() << ',' << point.z();
        for (const auto& frame : {link->GetFrame1Rel(),link->GetFrame2Rel()}) {
            auto point = frame.GetPos();
            std::cout << ',' << point.x() << ',' << point.y() << ',' << point.z();
            emit(frame.GetRot().eigen());
        }
        std::cout << ',' << original->GetImposedDistance() << '\n';
    }
}

void descriptor_trace(int model) {
    ChSystemNSC sys;
    initialize(sys,model);
    ChState x(&sys);
    ChStateDelta v(&sys), a(&sys);
    sys.StateSetup(x,v,a);
    seed(sys,x,v,a);
    auto descriptor=sys.GetSystemDescriptor();
    if (descriptor->GetVariables().size()!=3 || descriptor->GetConstraints().size()!=3)
        throw std::runtime_error("unexpected descriptor blocks");
    ChStateDelta input(17,&sys), output(17,&sys);
    ChVectorDynamic<> rhs(17), lambda(7), qc(7), result(7), test(15), reaction(3);
    for (int stage=0; stage<4; ++stage) {
        int ov=stage, ol=3-stage;
        double scale=stage%2 ? 1.25 : -1.75;
        double clamp=stage==0 ? -1. : 0.125*(stage-1);
        double factor=stage%2 ? -0.75 : 1.5;
        for (int i=0; i<input.size(); ++i) {
            input[i]=(i-8)*0.125;
            rhs[i]=(i-3)*0.375;
        }
        for (int i=0; i<lambda.size(); ++i) {
            lambda[i]=(i-5)*0.75;
            qc[i]=(i-2)*0.25;
        }
        for (int i=0; i<test.size(); ++i)
            test[i]=(i-6)*0.25-stage;
        sys.IntToDescriptor(ov,input,rhs,ol,lambda,qc);
        ChVectorDynamic<> unknowns, d, product, accumulated, reset;
        descriptor->FromUnknownsToVector(unknowns);
        descriptor->BuildDiVector(d);
        descriptor->SystemProduct(product,unknowns);
        sys.ConstraintsBiLoad_C(scale,clamp,clamp>=0.);
        sys.ConstraintsBiLoad_Ct(-1.);
        sys.ConstraintsBiLoad_Qc(0.5);
        descriptor->BuildBiVector(accumulated);
        sys.ConstraintsBiReset();
        descriptor->BuildBiVector(reset);
        descriptor->FromVectorToUnknowns(test);
        output.setConstant(-9.);
        result.setConstant(-8.);
        sys.IntFromDescriptor(ov,output,ol,result);
        sys.ConstraintsFetch_react(factor);
        sys.StateGatherReactions(reaction);
        std::cout << model << ',' << stage << ',' << ov << ',' << ol << ',' << scale << ',' << clamp << ',' << factor;
        emit(x);
        emit(input);
        emit(rhs);
        emit(lambda);
        emit(qc);
        emit(unknowns);
        emit(d);
        emit(product);
        emit(accumulated);
        emit(reset);
        emit(test);
        emit(output);
        emit(result);
        emit(reaction);
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc > 1 && std::string(argv[1]) == "--descriptor") {
        for (int model : {0,1,2})
            descriptor_trace(model);
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--links") {
        for (int model=0; model<6; ++model)
            links(model);
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--projected") {
        for (int model : {0,1,2})
            for (int method=0; method<6; ++method)
                for (bool penalty : {false,true})
                    projected(model,method,penalty);
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--solve") {
        for (int model : {0,1})
            for (int method=0; method<6; ++method)
                solve(model,method);
        return 0;
    }
    for (int model : {0,1,2}) {
        ChSystemNSC sys;
        initialize(sys,model);
        rows(sys,model);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$out/distance.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/distance"
case ${3:-} in
    "") file=distance-constraints ;;
    --solve) file=distance-solve ;;
    --projected) file=distance-projected ;;
    --links) file=distance-links ;;
    --descriptor) file=distance-descriptor ;;
    *) exit 2 ;;
esac
OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$out/distance" "${3:-}" > "$out/$file.csv"
