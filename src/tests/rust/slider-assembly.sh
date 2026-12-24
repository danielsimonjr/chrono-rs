#!/usr/bin/env bash
# bash slider-assembly.sh BUILD OUT
# Full ChSystemNSC slider, including arm and guide constraints. Adaptive HHT
# with sparse LU, both per-step and per-iteration factorization, and a moving spring anchor.
# Columns: joint (Lock 0, Mate 1), frequency, amplitude, removed rows,
# frame, stiffness, final h, streak, accepted, rejected, Newton iterations,
# endpoint time, 12 positions (rotation vectors), 12 velocities, 12
# accelerations and all 10 multipliers in descriptor order.
# The -step variant appends interval setup and solve counts, then cumulative
# iteration, setup and solve counts. All include rejected attempts.
# --explicit emits joint, method, penalty stiffness and damping, frame,
# spring stiffness, time, solver call count, lumping error, both planar q/v/a
# and all ten physical reactions. The bias table includes the final
# centered and forward constraint bias vectors for each run.
# --relaxing emits joint, method, request, iteration count (-1 = dynamics
# step), step, stiffness, time and last interval, outer steps, last solves
# and setups, HHT internal step and streak (or zero), planar q/v/a and
# all ten retained physical reactions after relaxation or restart.
# --hht-frames emits joint, policy case, request, frame flag, target,
# requested dt, stiffness, final time and step, cumulative outer steps,
# internal step and streak, accepted and rejected substeps, cumulative
# iterations, setups, solves and terminations, planar q/v/a and reactions.
# --dynamics emits joint, method, request, frame flag, target, requested dt,
# spring stiffness, time, last step, dynamic step count, solves and setups
# in the last step, planar q/v/a and ten system reactions.
# --kinematics emits joint, scenario, index, operation (step 0, frame 1,
# resumed dynamics 2), PSOR limit, target, requested step, exit flag,
# final time and step size, last assembly solve count, acceleration error,
# planar q/v/a and system reactions.
# --system-assembly emits joint, scenario, action, PSOR limit (0 = direct),
# accuracy tolerance, exit flag, time, solves, setups, model size, position
# and velocity residuals, acceleration error, planar q/v/a and reactions.
# The last field is the velocity residual restricted to the planar rows.
# Normalization can magnify roundoff on discarded 3D quaternion rows.
# --assembly emits joint, scenario, action, interval, controls, exit flag,
# time, last iteration and norms, solve and setup counts, planar q/v/a,
# system reactions and assembly's own last ten multipliers.
# --projected [reload-dir] emits the same explicit columns followed by
# stabilization, recovery speed, iteration limit, actual iterations and
# max violation. Writes or reloads the wrapper's by-value JSON archives.
# --jacobian exercises AUTOMATIC, NEVER, policy changes and forced system
# updates. It appends case, Jacobian mode, step control, iteration limit,
# ForceUpdate flag and cumulative terminations to the -step format.
# --policy as third argument emits the non-dividing growth/shrink and
# disabled-control cases, with cumulative terminated solves as the last column.
# --checkpoint [reload-dir] saves SYSTEM files at start and at two later
# times and continues four frames from each saved (or rewritten) checkpoint.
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
tmp=$(mktemp -d "$out/slider-assembly.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/input_output/ChCheckpointASCII.h"
#include "chrono/timestepper/ChTimestepperHHT.h"
#include "chrono/timestepper/ChAssemblyAnalysis.h"
#include "chrono/timestepper/ChTimestepperExplicit.h"
#include "chrono/timestepper/ChTimestepperImplicit.h"
#include "chrono/solver/ChSolverLumped.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSolverLumpedPSOR.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <sstream>
#include <tuple>
#include "chrono/solver/ChDirectSolverLS.h"
#include <cassert>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>
#define main original_validation
#include "tests/unit_tests/physics/utest_CH_slider_pend.cpp"
#undef main

class Probe : public ChTimestepperHHT {
  public:
    using ChTimestepperHHT::ChTimestepperHHT;
    double time() const { return T; }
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
    double time;
    ChVectorDynamic<> x, v, a, multipliers;
};

// The fixed body remains outside the active state, with position prescribed
// at every trial (including retries). Its spring has zero free length.
class Support : public ChBody {
  public:
    double amplitude = 0;
    Probe* hht = nullptr;
    int attempts = 0;
    double previous = 0;
    std::vector<Sample> accepted;
    void Update(double t, UpdateFlags flags) override {
        SetPos({amplitude*(1-std::cos(6*t)), 0, 0});
        SetPosDt({6*amplitude*std::sin(6*t), 0, 0});
        ChBody::Update(t, flags);
    }
    void record() {
        if (hht->time() == previous) return;
        if (hht->time() < previous) throw std::runtime_error("Non-monotone time");
        previous = hht->time();
        accepted.push_back({previous, hht->GetStatePos(), hht->GetStateVel(), hht->GetStateAcc(), hht->GetLagrangeMultipliers()});
    }
    void LoadConstraintJacobians() override {
        // PrepareStep evaluates Jacobians at the last accepted time. Each
        // correction uses T+h, with the integrator time still at T.
        if (hht && GetChTime() == hht->time()) {
            ++attempts;
            record();
        }
    }
};

template <class Model>
auto prepare(Model& model, double amplitude, bool redundant) {
    auto system = model.GetSystem();
    auto ground = system->GetBodies().at(0);
    auto cart = system->GetBodies().at(1);
    auto support = std::make_shared<Support>();
    support->amplitude = amplitude;
    support->SetFixed(true);
    system->AddBody(support);
    auto spring = std::dynamic_pointer_cast<ChLinkTSDA>(system->GetLinks().at(0));
    spring->Initialize(cart, support, false, VNULL, VNULL);
    unsigned int removed = 0;
    if (redundant) {
        auto extra = std::make_shared<ChLinkMateGeneric>(false, true, false, false, false, false);
        extra->Initialize(ground, cart, ChFrame<>());
        system->AddLink(extra);
        // LinkLock loads its stored Jacobians into the descriptor on demand.
        system->Setup();
        system->Update(UpdateFlags::UPDATE_ALL);
        system->LoadConstraintJacobians();
        removed = system->RemoveRedundantConstraints(false, 1e-10, false);
        if (removed != 1) throw std::runtime_error("Unexpected rank " + std::to_string(removed));
    }
    return std::make_tuple(support, spring, removed);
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

template <class Model>
void explicit_run(int kind, int method, bool penalty, std::ostream& bias,
                  const std::string& out = "", const std::string& input = "") {
    Model model;
    auto [support, spring, removed] = prepare(model, .025, true);
    auto system = model.GetSystem();
    auto stepper = explicit_stepper(method, system.get());
    std::shared_ptr<ChTimestepperExplicitProjected> projected;
    std::shared_ptr<ChSolverLumpedPSOR> solver;
    if (!out.empty()) {
        solver = std::make_shared<ChSolverLumpedPSOR>();
        solver->SetOmega(.95);
        solver->SetSharpnessLambda(.9);
        solver->SetTolerance(1e-9);
        solver->EnableWarmStart(false);
        system->SetSolver(solver);
        if (penalty) stepper->SetConstraintsAsPenaltyON(1000., 3.5);
        auto save = [](ChTimestepperExplicitProjected& timestepper) {
            std::ostringstream stream;
            {
                ChArchiveOutJSON writer(stream);
                writer << CHNVP(timestepper);
            }
            return stream.str();
        };
        // The projected wrapper owns separate penalty data. Its archive
        // omits the inner method and both stabilization controls.
        ChTimestepperExplicitProjected original(system.get(), stepper);
        original.SetMaxPenetrationRecoverySpeed(2.);
        original.SetStabilizationFactor(.25);
        if (penalty) original.SetConstraintsAsPenaltyON(123.,1.5);
        std::string json = save(original);
        std::string name = "/projected-archive-" + std::to_string(int(penalty)) + ".json";
        if (input.empty() && kind==0 && method==0) std::ofstream(out+name) << json;
        std::ifstream in((input.empty() ? out : input)+name);
        if (!in) throw std::runtime_error("Missing "+name);
        ChArchiveInJSON reader(in);
        projected = std::make_shared<ChTimestepperExplicitProjected>(system.get(), stepper);
        reader >> CHNVP(*projected, "timestepper");
        if (save(*projected)!=json || projected->GetType()!=ChTimestepper::Type::CUSTOM ||
            projected->GetIntegrable()!=system.get())
            throw std::runtime_error("Changed projected settings");
    } else if (penalty) {
        system->SetSolver(std::make_shared<ChSolverLumped>());
        stepper->SetConstraintsAsPenaltyON(1000., 3.5);
    } else {
        system->SetSolver(std::make_shared<ChSolverSparseLU>());
    }
    if (projected) system->SetTimestepper(projected);
    else system->SetTimestepper(stepper);
    for (int frame=1; frame<=12; frame++) {
        int limit = frame<=4 ? 1 : (frame<=8 ? 3 : 8);
        double recovery = frame<=4 ? 0. : (frame<=8 ? .0001 : .5);
        double stabilization = frame<=4 ? .8 : (frame<=8 ? .5 : .9);
        if (projected) {
            solver->SetMaxIterations(limit);
            if (frame>4) {
                projected->SetMaxPenetrationRecoverySpeed(recovery);
                projected->SetStabilizationFactor(stabilization);
            }
        }
        double k = frame>=5 && frame<=8 ? 400. : 10.;
        spring->SetSpringCoefficient(k);
        system->Update(UpdateFlags::UPDATE_ALL);
        if (!system->DoStepDynamics(1./128))
            throw std::runtime_error("Explicit step failed");
        ChState x(14,system.get());
        ChStateDelta v(12,system.get()), a(12,system.get());
        ChVectorDynamic<> l(10);
        double t;
        system->StateGather(x,v,t);
        system->StateGatherAcceleration(a);
        system->StateGatherReactions(l);
        if (!x.allFinite() || !v.allFinite() || !a.allFinite() || !l.allFinite())
            throw std::runtime_error("Nonfinite state");
        std::cout << kind << ',' << method << ',' << (penalty ? 1000 : 0) << ',' << (penalty ? 3.5 : 0)
                  << ',' << frame << ',' << k << ',' << t << ',' << system->GetSolverSolveCount()
                  << ',' << stepper->GetLumpingError() << ',' << x[0] << ',' << x[1]
                  << ',' << 2*std::atan2(x[6],x[3]) << ',' << x[7] << ',' << x[8]
                  << ',' << 2*std::atan2(x[13],x[10]);
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << v[j];
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << a[j];
        for (int j=0; j<10; j++) std::cout << ',' << l[j];
        if (projected) {
            if (solver->GetMaxIterations()!=limit) throw std::runtime_error("Changed solver limit");
            std::cout << ',' << stabilization << ',' << recovery << ',' << limit << ','
                      << solver->GetIterations() << ',' << solver->GetError();
        }
        std::cout << '\n';
        if (!projected && frame == 12) {
            bias << kind << ',' << method << ',' << penalty;
            for (bool forward : {false,true}) {
                ChVectorDynamic<> qc = ChVectorDynamic<>::Zero(10);
                system->LoadConstraint_Bias(qc,x,v,t,1.,1./12800,forward,UpdateFlags::UPDATE_ALL_NO_VISUAL);
                for (int j=0;j<10;j++) bias << ',' << qc(j);
            }
            bias << '\n';
        }
    }
}

template <class Model>
auto assembly_predictor(Model& model,int scenario) {
    auto [support, spring, removed] = prepare(model, .025, true);
    auto system = model.GetSystem();
    // A short penalty run generates drift for the assembly to remove.
    auto predictor = explicit_stepper(scenario==0 ? 1 : 4, system.get());
    predictor->SetConstraintsAsPenaltyON(1000.,3.5);
    system->SetSolver(std::make_shared<ChSolverLumped>());
    system->SetTimestepper(predictor);
    for (int i=0; i<(scenario==0 ? 1 : scenario==1 ? 6 : 12); ++i) {
        system->Update(UpdateFlags::UPDATE_ALL);
        if (!system->DoStepDynamics(1./128))
            throw std::runtime_error("Assembly predictor failed");
    }
    return system;
}

void assembly_solver(std::shared_ptr<ChSystem> system,int limit) {
    if (limit==0) {
        system->SetSolver(std::make_shared<ChSolverSparseLU>());
    } else {
        auto solver=std::make_shared<ChSolverPSOR>();
        solver->SetMaxIterations(limit);
        solver->SetOmega(.95);
        solver->SetSharpnessLambda(.9);
        solver->SetTolerance(0.);
        solver->EnableWarmStart(false);
        system->SetSolver(solver);
    }
}

template <class Model>
void hht_frames(int kind, int scenario) {
    Model model;
    auto [support,spring,removed]=prepare(model,.025,true);
    auto system=model.GetSystem();
    assembly_solver(system,0);
    auto hht=std::make_shared<Probe>(system.get());
    system->SetTimestepper(hht);
    hht->SetAlpha(-.2);
    hht->SetRelTolerance(1e-5);
    hht->SetAbsTolerances(1e-8);
    hht->SetMaxIters(scenario==3 ? 2 : 6);
    hht->SetStepControl(scenario!=3);
    hht->SetJacobianUpdateMethod(scenario==2 ? ChTimestepperImplicit::JacobianUpdate::AUTOMATIC :
        scenario==1 ? ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION :
        ChTimestepperImplicit::JacobianUpdate::EVERY_STEP);
    if (scenario==1) {
        hht->SetMaxItersSuccess(5);
        hht->SetRequiredSuccessfulSteps(2);
        hht->SetStepIncreaseFactor(1.5);
        hht->SetStepDecreaseFactor(.375);
    }
    support->hht=hht.get();
    int index=0;
    for (double factor : {1.,2.,3.25,.5,2.5,3.25,1.,1.25,3.,0.,-1.,1e-12,4.25}) {
        double dt=index<5 ? 1./32 : 1./64;
        double target=system->GetChTime()+factor*dt;
        bool frame=index!=0 && index!=6;
        double k=index>=2 && index<=5 ? (scenario==3 ? 400. : 8000.) : 10.;
        spring->SetSpringCoefficient(k);
        system->Update(UpdateFlags::UPDATE_ALL);
        support->accepted.clear();
        support->attempts=0;
        bool success=frame ? system->DoFrameDynamics(target,dt) : system->DoStepDynamics(dt);
        if (!success) throw std::runtime_error("HHT dynamics request failed");
        support->record();
        ChState x(14,system.get());
        ChStateDelta v(12,system.get()), a(12,system.get());
        ChVectorDynamic<> l(10);
        double t;
        system->StateGather(x,v,t);
        system->StateGatherAcceleration(a);
        system->StateGatherReactions(l);
        int accepted=int(support->accepted.size());
        if (support->attempts<accepted || !x.allFinite() || !v.allFinite() ||
            !a.allFinite() || !l.allFinite()) throw std::runtime_error("Unexpected HHT state");
        std::cout << kind << ',' << scenario << ',' << index << ',' << frame << ',' << target
                  << ',' << dt << ',' << k << ',' << t << ',' << system->GetStep()
                  << ',' << system->GetNumSteps() << ',' << hht->step() << ',' << hht->streak()
                  << ',' << accepted << ',' << support->attempts-accepted << ',' << hht->GetNumIterations()
                  << ',' << hht->GetNumSetupCalls() << ',' << hht->GetNumSolveCalls() << ',' << hht->GetNumTerminated()
                  << ',' << x[0] << ',' << x[1] << ',' << 2*std::atan2(x[6],x[3])
                  << ',' << x[7] << ',' << x[8] << ',' << 2*std::atan2(x[13],x[10]);
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << v[j];
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << a[j];
        for (int j=0;j<10;j++) std::cout << ',' << l[j];
        std::cout << '\n';
        ++index;
    }
}

template <class Model>
void dynamics(int kind, int method, bool relaxing=false) {
    Model model;
    auto [support,spring,removed]=prepare(model,.025,true);
    auto system=model.GetSystem();
    assembly_solver(system,0);
    std::shared_ptr<Probe> hht;
    if (method==14) {
        hht=std::make_shared<Probe>(system.get());
        system->SetTimestepper(hht);
        hht->SetAlpha(-.2);
        hht->SetRelTolerance(1e-5);
        hht->SetAbsTolerances(1e-8);
        hht->SetMaxIters(6);
        hht->SetStepControl(true);
        hht->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_STEP);
    } else if (method<6) {
        system->SetTimestepper(explicit_stepper(method,system.get()));
    } else if (method<12) {
        std::shared_ptr<ChTimestepperImplicit> stepper;
        switch(method) {
            case 6: stepper=std::make_shared<ChTimestepperEulerImplicit>(system.get()); break;
            case 7: stepper=std::make_shared<ChTimestepperEulerImplicitLinearized>(system.get()); break;
            case 8: stepper=std::make_shared<ChTimestepperEulerImplicitProjected>(system.get()); break;
            case 9: stepper=std::make_shared<ChTimestepperTrapezoidal>(system.get()); break;
            case 10: stepper=std::make_shared<ChTimestepperTrapezoidalLinearized>(system.get()); break;
            default: {
                auto nm=std::make_shared<ChTimestepperNewmark>(system.get());
                nm->SetGammaBeta(.55,.275);
                stepper=nm;
                break;
            }
        }
        stepper->SetMaxIters(8);
        stepper->SetAbsTolerances(1e-8,2e-8);
        stepper->SetRelTolerance(1e-5);
        stepper->SetStepControl(false);
        system->SetTimestepper(stepper);
    } else if (method==12) {
        auto heun=explicit_stepper(4,system.get());
        heun->SetConstraintsAsPenaltyON(1000.,3.5);
        system->SetSolver(std::make_shared<ChSolverLumped>());
        system->SetTimestepper(heun);
    } else {
        auto solver=std::make_shared<ChSolverLumpedPSOR>();
        solver->SetMaxIterations(6);
        solver->SetTolerance(0.);
        solver->EnableWarmStart(false);
        system->SetSolver(solver);
        auto rk=explicit_stepper(3,system.get());
        auto projected=std::make_shared<ChTimestepperExplicitProjected>(system.get(),rk);
        projected->SetStabilizationFactor(.75);
        projected->SetMaxPenetrationRecoverySpeed(.5);
        system->SetTimestepper(projected);
    }
    if (system->GetNumSteps()!=0 || system->GetStep()!=.04) throw std::runtime_error("Initial counters");
    int index=0;
    const std::vector<double> requests = relaxing ?
        std::vector<double>{-1.,1.,-1.,4.,-1.,10.,3.,-1.,0.,-1.} :
        std::vector<double>{1.,3.25,.5,1.25,1.5,2.5,0.,-.25,1e-12,1.,4.25};
    for (double factor : requests) {
        const double dt=index>=5 ? 1./256 : 1./128;
        const double target=system->GetChTime()+factor*dt;
        const bool frame=index!=0 && index!=9;
        const double k=index>=3 && index<=5 ? 400 : 10;
        if (!relaxing && index==4) system->ResetNumSteps();
        spring->SetSpringCoefficient(k);
        system->Update(UpdateFlags::UPDATE_ALL);
        bool success;
        if (relaxing)
            success=factor<0 ? system->DoStepDynamics(dt) : system->DoStaticRelaxing(dt,int(factor));
        else
            success=frame ? system->DoFrameDynamics(target,dt) : system->DoStepDynamics(dt);
        if (!success) throw std::runtime_error("Dynamics request failed");
        ChState x(14,system.get());
        ChStateDelta v(12,system.get()), a(12,system.get());
        ChVectorDynamic<> l(10);
        double t;
        system->StateGather(x,v,t);
        system->StateGatherAcceleration(a);
        system->StateGatherReactions(l);
        if (!x.allFinite() || !v.allFinite() || !a.allFinite() || !l.allFinite())
            throw std::runtime_error("Nonfinite dynamics state");
        std::cout << kind << ',' << method << ',' << index;
        if (relaxing) std::cout << ',' << factor;
        else std::cout << ',' << frame << ',' << target;
        std::cout << ',' << dt << ',' << k << ',' << t << ',' << system->GetStep()
                  << ',' << system->GetNumSteps() << ',' << system->GetSolverSolveCount()
                  << ',' << system->GetSolverSetupCount();
        if (relaxing) std::cout << ',' << (hht?hht->step():0.) << ',' << (hht?hht->streak():0);
        std::cout << ',' << x[0] << ',' << x[1] << ',' << 2*std::atan2(x[6],x[3])
                  << ',' << x[7] << ',' << x[8] << ',' << 2*std::atan2(x[13],x[10]);
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << v[j];
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << a[j];
        for (int j=0;j<10;j++) std::cout << ',' << l[j];
        std::cout << '\n';
        ++index;
    }
}

template <class Model>
void kinematics(int kind,int scenario) {
    Model model;
    auto system=assembly_predictor(model,2);
    int limit=scenario==2 ? 2 : scenario==3 ? 7 : 0;
    assembly_solver(system,limit);
    auto record=[&](int index,int op,double target,double step,int status) {
        ChState x(14,system.get());
        ChStateDelta v(12,system.get()), a(12,system.get());
        ChVectorDynamic<> l(10);
        double t;
        system->StateGather(x,v,t);
        system->StateGatherAcceleration(a);
        system->StateGatherReactions(l);
        if (!x.allFinite() || !v.allFinite() || !a.allFinite() || !l.allFinite())
            throw std::runtime_error("Unexpected kinematic result");
        std::cout << kind << ',' << scenario << ',' << index << ',' << op << ',' << limit
                  << ',' << target << ',' << step << ',' << status << ',' << t << ',' << system->GetStep()
                  << ',' << system->GetSolverSolveCount() << ',' << system->GetAssemblyAccelerationError()
                  << ',' << x[0] << ',' << x[1] << ',' << 2*std::atan2(x[6],x[3])
                  << ',' << x[7] << ',' << x[8] << ',' << 2*std::atan2(x[13],x[10]);
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << v[j];
        for (int j : {0,1,5,6,7,11}) std::cout << ',' << a[j];
        for (int j=0;j<10;j++) std::cout << ',' << l[j];
        std::cout << '\n';
    };
    int index=0;
    if (scenario==0) {
        for (double dt : {1./128,1./64,1./32,-1./64,1./128}) {
            double target=system->GetChTime()+dt;
            auto status=system->DoStepKinematics(dt);
            record(index++,0,target,dt,int(status));
        }
    } else {
        const double step=1./64;
        for (double factor : {3.25,0.5,1.,1.25,1.5,2.5,5.25,0.,-0.25,1e-12}) {
            double target=system->GetChTime()+factor*step;
            auto status=system->DoFrameKinematics(target,step);
            record(index++,1,target,step,int(status));
        }
    }
    // A regular dynamics step integrates the assembled state. It must
    // not inherit a kinematics bias interval or the previous frame step.
    assembly_solver(system,0);
    system->SetTimestepper(explicit_stepper(1,system.get()));
    double dt=1./128;
    double target=system->GetChTime()+dt;
    if (!system->DoStepDynamics(dt)) throw std::runtime_error("Dynamics restart failed");
    record(index,2,target,dt,-1);
}

template <class Model>
void system_assembly(int kind, int scenario, int action) {
    Model model;
    auto system=assembly_predictor(model,scenario);
    int limit=scenario>=3 ? (scenario==3 ? 2 : 7) : 0;
    assembly_solver(system,limit);
    if (scenario==4) system->SetAssemblyAccelerationTolerance(.01);
    double saved=system->GetStep();
    auto status=scenario==2 ? system->DoAssembly(action,1,1e-11,0.,0.) : system->DoAssembly(action);
    if (system->GetStep()!=saved) throw std::runtime_error("Lost timestep");
    ChState x(14,system.get());
    ChStateDelta v(12,system.get()), a(12,system.get());
    ChVectorDynamic<> l(10);
    double t;
    system->StateGather(x,v,t);
    system->StateGatherAcceleration(a);
    system->StateGatherReactions(l);
    ChAABB box;
    for (const auto& body : system->GetBodies())
        if (!body->IsFixed()) box+=body->GetPos();
    for (const auto& link : system->GetLinks()) {
        box+=link->GetFrame1Abs().GetPos();
        box+=link->GetFrame2Abs().GetPos();
    }
    if (!x.allFinite() || !v.allFinite() || !a.allFinite() || !l.allFinite())
        throw std::runtime_error("Unexpected assembly result");
    std::cout << kind << ',' << scenario << ',' << action << ',' << limit
              << ',' << system->GetAssemblyAccelerationTolerance() << ',' << int(status) << ',' << t
              << ',' << system->GetSolverSolveCount() << ',' << system->GetSolverSetupCount()
              << ',' << box.Size().Length() << ',' << system->GetAssemblyPositionResidual()
              << ',' << system->GetAssemblyVelocityResidual() << ',' << system->GetAssemblyAccelerationError()
              << ',' << x[0] << ',' << x[1] << ',' << 2*std::atan2(x[6],x[3])
              << ',' << x[7] << ',' << x[8] << ',' << 2*std::atan2(x[13],x[10]);
    for (int j : {0,1,5,6,7,11}) std::cout << ',' << v[j];
    for (int j : {0,1,5,6,7,11}) std::cout << ',' << a[j];
    for (int j=0;j<10;j++) std::cout << ',' << l[j];
    ChSparseMatrix J;
    system->GetConstraintJacobianMatrix(J);
    double planar=0.;
    for (int i : {1,2,5,6}) {
        double residual=0., scale=0.;
        for (int j : {0,1,5,6,7,11}) {
            double term=J.coeff(i,j)*v[j];
            residual+=term;
            scale+=std::abs(term);
        }
        if (scale>0.) planar=std::max(planar,std::abs(residual)/scale);
    }
    std::cout << ',' << planar;
    std::cout << '\n';
}

template <class Model>
void assemble(int kind, int scenario, int action) {
    Model model;
    auto system=assembly_predictor(model,scenario);
    system->SetSolver(std::make_shared<ChSolverSparseLU>());
    system->Setup();
    system->Update(UpdateFlags::UPDATE_ALL);
    system->DescriptorPrepareInject();
    auto solves=system->GetSolverSolveCount();
    auto setups=system->GetSolverSetupCount();
    ChAssemblyAnalysis analysis(*system);
    if (scenario>=2) {
        analysis.SetMaxAssemblyIters(scenario==2 ? 1 : 8);
        analysis.SetBiasInterval(1./4096);
        analysis.SetAbsToleranceResidual(1e-11);
        analysis.SetAbsToleranceUpdate(scenario==4 ? .1 : 0);
        analysis.SetRelToleranceUpdate(0);
    }
    double dt=scenario==0 ? 1e-7 : 1./1024;
    auto status=scenario==0 ? analysis.AssemblyAnalysis(action) : analysis.AssemblyAnalysis(action,dt);
    ChState x(14,system.get());
    ChStateDelta v(12,system.get()), a(12,system.get());
    ChVectorDynamic<> l(10);
    double t;
    system->StateGather(x,v,t);
    system->StateGatherAcceleration(a);
    system->StateGatherReactions(l);
    if (analysis.GetIntegrable()!=system.get() || !x.allFinite() || !v.allFinite() ||
        !a.allFinite() || !l.allFinite() || !analysis.GetLagrangeMultipliers().allFinite() ||
        !analysis.GetStatePos().isApprox(x) || !analysis.GetStateVel().isApprox(v) ||
        ((action&4) && !analysis.GetStateAcc().isApprox(a)))
        throw std::runtime_error("Unexpected assembly result");
    std::cout << kind << ',' << scenario << ',' << action << ',' << dt
              << ',' << analysis.GetMaxAssemblyIters() << ',' << analysis.GetBiasInterval()
              << ',' << analysis.GetAbsToleranceResidual() << ',' << analysis.GetAbsToleranceUpdate()
              << ',' << analysis.GetRelToleranceUpdate() << ',' << int(status) << ',' << t
              << ',' << analysis.GetLastIters() << ',' << analysis.GetLastResidualNorm()
              << ',' << analysis.GetLastUpdateNorm() << ',' << system->GetSolverSolveCount()-solves
              << ',' << system->GetSolverSetupCount()-setups
              << ',' << x[0] << ',' << x[1] << ',' << 2*std::atan2(x[6],x[3])
              << ',' << x[7] << ',' << x[8] << ',' << 2*std::atan2(x[13],x[10]);
    for (int j : {0,1,5,6,7,11}) std::cout << ',' << v[j];
    for (int j : {0,1,5,6,7,11}) std::cout << ',' << a[j];
    for (int j=0;j<10;j++) std::cout << ',' << l[j];
    for (int j=0;j<10;j++) std::cout << ',' << analysis.GetLagrangeMultipliers()[j];
    std::cout << '\n';
}

template <class Model>
void run(int kind, int frequency, double amplitude, bool redundant, bool reuse, bool policy = false,
         int restart = -1, const std::string& out = "", const std::string& input = "", int diagnostics = 0, int strategy = 0) {
    Model model;
    auto [support,spring,removed] = prepare(model, amplitude, redundant);
    auto system = model.GetSystem();
    system->SetSolver(std::make_shared<ChSolverSparseLU>());
    auto hht = std::make_shared<Probe>(system.get());
    system->SetTimestepper(hht);
    hht->SetAlpha(-0.2);
    hht->SetStepControl(true);
    if (!reuse)
        hht->SetJacobianUpdateMethod(ChTimestepperImplicit::JacobianUpdate::EVERY_ITERATION);
    if (hht->GetJacobianUpdateMethodAsString(hht->GetJacobianUpdateMethod()) !=
        (reuse ? "EVERY_STEP" : "EVERY_ITERATION"))
        throw std::runtime_error("Unexpected Jacobian policy");
    hht->SetMaxIters(6);
    hht->SetRelTolerance(1e-5);
    hht->SetAbsTolerances(1e-8);
    support->hht = hht.get();
    if (diagnostics) {
        hht->SetStepControl(false);
        hht->SetMaxIters(diagnostics);
        system->Update(UpdateFlags::UPDATE_ALL);
        if (!system->DoStepDynamics(1./frequency)) throw std::runtime_error("HHT step failed");
        hht->report(kind, 1./frequency);
        return;
    }
    if (policy) {
        hht->SetMaxItersSuccess(5);
        hht->SetRequiredSuccessfulSteps(2);
        hht->SetStepIncreaseFactor(1.5);
        hht->SetStepDecreaseFactor(0.375);
    }
    auto path = [&](const std::string& dir, int frame) {
        return dir + "/hht-" + std::to_string(kind) + "-" + std::to_string(frame) + ".txt";
    };
    auto save = [&](int frame) {
        ChCheckpointASCII writer(ChCheckpoint::Type::SYSTEM);
        writer.Save(system.get());
        writer.WriteFile(path(out, frame));
    };
    if (restart == -2) {
        system->Setup();
        system->Update(UpdateFlags::UPDATE_ALL);
        save(0);
    } else if (restart >= 0) {
        ChCheckpointASCII reader(ChCheckpoint::Type::SYSTEM);
        reader.ReadFile(path(input, restart));
        reader.Load(system.get());
        support->previous = system->GetChTime();
        save(restart);
    }
    const int last = strategy ? 16 : restart == -2 ? 13 : restart >= 0 ? restart + 4 : policy ? 18 : frequency;
    for (int i = std::max(0, restart) + 1; i <= last; ++i) {
        if (policy) {
            hht->SetStepControl(i > 4);
            hht->SetMaxIters(i > 4 ? 6 : 2);
        }
        double k = i > 6*frequency/32 && i <= 12*frequency/32 ? 8000 : 10;
        const bool adaptive = strategy == 3 || strategy == 4;
        const bool modified = (strategy == 2 && i == 5) || (strategy == 5 && i == 13);
        if (strategy) {
            using Mode = ChTimestepperImplicit::JacobianUpdate;
            auto mode = (strategy == 2 || strategy == 4) ? Mode::NEVER : Mode::AUTOMATIC;
            if (strategy == 5)
                mode = i <= 2 ? Mode::EVERY_ITERATION : i <= 6 ? Mode::AUTOMATIC :
                       i <= 10 ? Mode::NEVER : i <= 14 ? Mode::AUTOMATIC : Mode::EVERY_STEP;
            hht->SetJacobianUpdateMethod(mode);
            hht->SetStepControl(adaptive);
            hht->SetMaxIters(adaptive ? 6 : strategy == 5 ? 7 : 4);
            k = i >= 7 && i <= 11 ? (adaptive ? 8000 : 400) : 10;
        }
        spring->SetSpringCoefficient(k);
        system->Update(UpdateFlags::UPDATE_ALL);
        if (modified) system->ForceUpdate();
        support->accepted.clear();
        support->attempts = 0;
        if (!system->DoStepDynamics(1./frequency))
            throw std::runtime_error("HHT step failed");
        support->record();
        if (restart == -2) {
            if (i == 8 || i == 13) save(i);
            continue;
        }
        int count = static_cast<int>(support->accepted.size());
        if ((!policy && hht->time() != double(i)/frequency) || count == 0 || support->attempts < count)
            throw std::runtime_error("Missing endpoints");
        for (const auto& s : support->accepted) {
            if (s.x.size() != 14 || s.v.size() != 12 || s.a.size() != 12 || s.multipliers.size() != 10)
                throw std::runtime_error("Unexpected assembly layout");
            if (restart >= 0) std::cout << restart << ',';
            std::cout << kind << ',' << frequency << ',' << amplitude << ',' << removed << ',' << i << ',' << k
                      << ',' << hht->step() << ',' << hht->streak() << ',' << count << ',' << support->attempts-count
                      << ',' << hht->GetNumStepIterations() << ',' << s.time;
            for (int body : {0, 7}) {
                for (int j = 0; j < 3; ++j) std::cout << ',' << s.x[body+j];
                auto r = ChQuaterniond(s.x[body+3], s.x[body+4], s.x[body+5], s.x[body+6]).GetRotVec();
                std::cout << ',' << r.x() << ',' << r.y() << ',' << r.z();
            }
            for (const auto* values : {&s.v, &s.a, &s.multipliers})
                for (int j = 0; j < values->size(); ++j) std::cout << ',' << (*values)[j];
            if (reuse) {
                std::cout << ',' << hht->GetNumStepSetupCalls() << ',' << hht->GetNumStepSolveCalls()
                          << ',' << hht->GetNumIterations() << ',' << hht->GetNumSetupCalls()
                          << ',' << hht->GetNumSolveCalls();
            }
            if (strategy)
                std::cout << ',' << strategy << ',' << static_cast<int>(hht->GetJacobianUpdateMethod())
                          << ',' << adaptive << ',' << hht->GetMaxIters() << ',' << modified
                          << ',' << hht->GetNumTerminated();
            if (policy) std::cout << ',' << hht->GetNumTerminated();
            std::cout << '\n';
        }
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc > 1 && std::string(argv[1]) == "--relaxing") {
        for (int method=0;method<15;method++) {
            dynamics<ChronoModelL>(0,method,true);
            dynamics<ChronoModelM>(1,method,true);
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--hht-frames") {
        for (int scenario=0;scenario<4;scenario++) {
            hht_frames<ChronoModelL>(0,scenario);
            hht_frames<ChronoModelM>(1,scenario);
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--dynamics") {
        for (int method=0;method<14;method++) {
            dynamics<ChronoModelL>(0,method);
            dynamics<ChronoModelM>(1,method);
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--kinematics") {
        for (int scenario=0;scenario<4;scenario++) {
            kinematics<ChronoModelL>(0,scenario);
            kinematics<ChronoModelM>(1,scenario);
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--system-assembly") {
        for (int scenario=0;scenario<5;scenario++) {
            for (int action : {1,2,3,4,5,6,65535}) {
                system_assembly<ChronoModelL>(0,scenario,action);
                system_assembly<ChronoModelM>(1,scenario,action);
            }
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--assembly") {
        for (int scenario=0;scenario<5;scenario++) {
            for (int action : {1,2,3,4,5,6,65535}) {
                assemble<ChronoModelL>(0,scenario,action);
                assemble<ChronoModelM>(1,scenario,action);
            }
        }
        return 0;
    }
    if (argc > 2 && std::string(argv[1]) == "--projected") {
        std::ostringstream unused;
        std::string input=argc>3 ? argv[3] : "";
        for (bool penalty : {false,true}) {
            for (int method=0;method<6;method++) {
                explicit_run<ChronoModelL>(0,method,penalty,unused,argv[2],input);
                explicit_run<ChronoModelM>(1,method,penalty,unused,argv[2],input);
            }
        }
        return 0;
    }
    if (argc > 2 && std::string(argv[1]) == "--explicit") {
        std::ofstream bias(argv[2]);
        bias << std::setprecision(17);
        for (bool penalty : {false,true}) {
            for (int method=0;method<6;method++) {
                explicit_run<ChronoModelL>(0,method,penalty,bias);
                explicit_run<ChronoModelM>(1,method,penalty,bias);
            }
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--jacobian") {
        for (int strategy = 1; strategy <= 5; strategy++) {
            run<ChronoModelL>(0, 64, .025, true, true, false, -1, "", "", 0, strategy);
            run<ChronoModelM>(1, 64, .025, true, true, false, -1, "", "", 0, strategy);
        }
        return 0;
    }
    if (argc > 1 && std::string(argv[1]) == "--convergence") {
        for (int limit : {1, 2, 3, 4}) {
            run<ChronoModelL>(0, 8, .025, true, true, false, -1, "", "", limit);
            run<ChronoModelM>(1, 8, .025, true, true, false, -1, "", "", limit);
        }
        return 0;
    }
    if (argc >= 3 && std::string(argv[1]) == "--checkpoint") {
        if (argc == 3) {
            run<ChronoModelL>(0, 32, .025, true, true, false, -2, argv[2]);
            run<ChronoModelM>(1, 32, .025, true, true, false, -2, argv[2]);
        } else {
            for (int frame : {0, 8, 13}) {
                run<ChronoModelL>(0, 32, .025, true, true, false, frame, argv[2], argv[3]);
                run<ChronoModelM>(1, 32, .025, true, true, false, frame, argv[2], argv[3]);
            }
        }
        return 0;
    }
    const bool reuse = argc > 1 && std::string(argv[1]) == "--every-step";
    if (argc > 1 && std::string(argv[1]) == "--policy") {
        run<ChronoModelL>(0, 32, .025, true, true, true);
        run<ChronoModelM>(1, 32, .025, true, true, true);
        return 0;
    }
    for (int hz : {32,64}) {
        run<ChronoModelL>(0, hz, 0, false, reuse);
        run<ChronoModelM>(1, hz, 0, false, reuse);
        run<ChronoModelL>(0, hz, .025, true, reuse);
        run<ChronoModelM>(1, hz, .025, true, reuse);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
if [[ ${3:-} == --relaxing ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --relaxing > "$out/static-relaxing.csv"
elif [[ ${3:-} == --hht-frames ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --hht-frames > "$out/hht-frames.csv"
elif [[ ${3:-} == --dynamics ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --dynamics > "$out/system-dynamics.csv"
elif [[ ${3:-} == --kinematics ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --kinematics > "$out/system-kinematics.csv"
elif [[ ${3:-} == --system-assembly ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --system-assembly > "$out/system-assembly.csv"
elif [[ ${3:-} == --assembly ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --assembly > "$out/assembly-analysis.csv"
elif [[ ${3:-} == --projected ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --projected "$out" "${4:-}" > "$out/projected-slider.csv"
    if [[ -z ${4:-} ]]; then
        sed -i 's/[[:blank:]]*$//' "$out"/projected-archive-*.json
    fi
elif [[ ${3:-} == --explicit ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --explicit "$out/explicit-slider-bias.csv" > "$out/explicit-slider.csv"
elif [[ ${3:-} == --jacobian ]]; then
    OMP_NUM_THREADS=${OMP_NUM_THREADS:-1} "$tmp/reference" --jacobian > "$out/slider-assembly-jacobian.csv"
elif [[ ${3:-} == --convergence ]]; then
    "$tmp/reference" --convergence > "$out/slider-assembly-convergence.txt"
elif [[ ${3:-} == --checkpoint ]]; then
    if [[ -z ${4:-} ]]; then
        "$tmp/reference" --checkpoint "$out"
        sed -i 's/ *$//' "$out"/hht-{0,1}-{0,8,13}.txt
    fi
    mkdir -p "$tmp/reloaded"
    "$tmp/reference" --checkpoint "$tmp/reloaded" "${4:-$out}" | sed -n '/^[0-9]/p' > "$out/hht-checkpoint.csv"
elif [[ ${3:-} == --policy ]]; then
    "$tmp/reference" --policy > "$out/slider-assembly-policy.csv"
else
    "$tmp/reference" > "$out/slider-assembly.csv"
    "$tmp/reference" --every-step > "$out/slider-assembly-step.csv"
fi
