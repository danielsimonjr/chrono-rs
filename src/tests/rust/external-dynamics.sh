#!/usr/bin/env bash
# Usage: bash src/tests/rust/external-dynamics.sh BUILD OUT (shared Chrono_core)
# Compiles ChExternalDynamicsODE and ChExternalDynamicsDAE from Chrono_core with eight models, each in a
# ChSystemSMC with ChSolverSparseLU next to one free body (mass 2 kg, gravity -9.81 m/s^2 along z, vz0 1.5 m/s).
# Writes OUT/cpp.csv, headerless, 17 significant digits:
#   1,0,MODEL,n,stiff,y0...                            info of an ODE: GetNumStates, IsStiff, GetInitialStates
#   1,1,MODEL,ny,nyd,nc,explicit,stiff,rheo,y0...,yd0...  info of a DAE
#   2,MODEL,HOOK,values...                             protected hooks of the item after Initialize, at the
#                                                      initial state and time 0.25 (see the code); HOOK: 0 F,
#                                                      1 Mv, 2 Md, 3 A, 4 X, 5 C, 6 Ct, 7 CqL, 8 N, 9 Inc
#   0,MODEL,STEPPER,k,t,values...,body z,body vz       after step k (k = 0: after Initialize); values: the ODE
#                                                      states and their right side, or the DAE states, state
#                                                      derivatives, force and multipliers
# Models (ODE): 0 Van der Pol mu 1.5 forced 0.8 sin 1.3t; 1 the same with mu 6, stiff, finite-difference
# Jacobian; 2 mu 6, stiff, analytic Jacobian; 3 linear three-state system, stiff, analytic Jacobian.
# Models (DAE): 4 pendulum in explicit form; 5 pendulum with a full mass matrix, stiff with finite
# differences and a length L0 + a sin wt with finite-difference Ct; 6 the same with analytic Jacobians, Ct
# and mass-times-vector; 7 rotor with the states (cos, sin) and one speed, stiff, analytic Jacobian.
# Steppers: 0 EULER_IMPLICIT_LINEARIZED, 1 EULER_EXPLICIT_II, 2 RUNGE_KUTTA, 3 HEUN, 4 LEAPFROG; 80 steps
# of 0.0125 s each.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/external.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChExternalDynamicsODE.h"
#include "chrono/physics/ChExternalDynamicsDAE.h"
#include "chrono/solver/ChDirectSolverLS.h"

using namespace chrono;

static void Row(const ChVectorDynamic<>& v) {
    for (int i = 0; i < v.size(); i++)
        std::cout << ',' << v(i);
}

// ---------------------------------------------------------------- ODE models
struct Vdp : public ChExternalDynamicsODE {
    Vdp(double mu, bool stiff, bool analytic) : mu(mu), stiff(stiff), analytic(analytic) {}
    double mu;
    bool stiff, analytic;
    virtual Vdp* Clone() const override { return new Vdp(*this); }
    virtual unsigned int GetNumStates() const override { return 2; }
    virtual bool IsStiff() const override { return stiff; }
    virtual void SetInitialConditions(ChVectorDynamic<>& y0) override {
        y0(0) = mu > 2 ? 1.5 : 2.0;
        y0(1) = mu > 2 ? -0.5 : 0.0;
    }
    virtual void CalculateRHS(double t, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs) override {
        rhs(0) = y(1);
        rhs(1) = mu * (1 - y(0) * y(0)) * y(1) - y(0) + 0.8 * std::sin(1.3 * t);
    }
    virtual bool CalculateJac(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& rhs,
                              ChMatrixDynamic<>& J) override {
        if (!analytic)
            return false;
        J(0, 1) = 1;
        J(1, 0) = -2 * mu * y(0) * y(1) - 1;
        J(1, 1) = mu * (1 - y(0) * y(0));
        return true;
    }
    using ChExternalDynamicsODE::IntLoadResidual_F;
    using ChExternalDynamicsODE::IntLoadResidual_Mv;
    using ChExternalDynamicsODE::IntLoadLumpedMass_Md;
    using ChExternalDynamicsODE::IntStateGather;
    using ChExternalDynamicsODE::IntStateGatherAcceleration;
    using ChExternalDynamicsODE::IntStateScatter;
    using ChExternalDynamicsODE::GetNumCoordsPosLevel;
};

struct Linear : public ChExternalDynamicsODE {
    virtual Linear* Clone() const override { return new Linear(*this); }
    virtual unsigned int GetNumStates() const override { return 3; }
    virtual bool IsStiff() const override { return true; }
    virtual void SetInitialConditions(ChVectorDynamic<>& y0) override {
        y0(0) = 1;
        y0(1) = -1;
        y0(2) = 0.5;
    }
    double A[3][3] = {{-40, 2, 0}, {1, -3, 1.5}, {0, 0.5, -1}};
    double b[3] = {1, 0, -0.5};
    double c[3] = {0, 2, 0};
    virtual void CalculateRHS(double t, const ChVectorDynamic<>& y, ChVectorDynamic<>& rhs) override {
        for (int i = 0; i < 3; i++) {
            rhs(i) = b[i] + c[i] * std::sin(2 * t);
            for (int j = 0; j < 3; j++)
                rhs(i) += A[i][j] * y(j);
        }
    }
    virtual bool CalculateJac(double, const ChVectorDynamic<>&, const ChVectorDynamic<>&, ChMatrixDynamic<>& J) override {
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                J(i, j) = A[i][j];
        return true;
    }
};

// ---------------------------------------------------------------- DAE models
// Pendulum of mass m on a rod of length L(t) = L0 + a sin(w t), damping c, in the x-z plane.
struct Pendulum : public ChExternalDynamicsDAE {
    Pendulum(bool full, bool stiff, bool rheo, bool analytic)
        : full(full), stiff(stiff), rheo(rheo), analytic(analytic) {}
    bool full, stiff, rheo, analytic;
    double m() const { return full ? 2.0 : 1.0; }
    double L(double t) const { return 1.2 + (rheo ? 0.1 * std::sin(3 * t) : 0.0); }
    virtual Pendulum* Clone() const override { return new Pendulum(*this); }
    virtual bool InExplicitForm() const override { return !full; }
    virtual bool IsStiff() const override { return stiff; }
    virtual bool IsRheonomous() const override { return rheo; }
    virtual unsigned int GetNumStates() const override { return 2; }
    virtual unsigned int GetNumAlgebraicConstraints() const override { return 1; }
    virtual void SetInitialConditions(ChVectorDynamic<>& y0, ChVectorDynamic<>& yd0) override {
        const double th = 0.6, w0 = 0.5, l = L(0);
        y0(0) = l * std::sin(th);
        y0(1) = -l * std::cos(th);
        yd0(0) = w0 * l * std::cos(th);
        yd0(1) = w0 * l * std::sin(th);
    }
    virtual void CalculateMassMatrix(ChMatrixDynamic<>& M) override {
        M(0, 0) = 2;
        M(0, 1) = 0.3;
        M(1, 0) = 0.3;
        M(1, 1) = 2;
    }
    virtual bool CalculateMassTimesVector(const ChVectorDynamic<>& v, ChVectorDynamic<>& Mv) override {
        if (!analytic)
            return false;
        Mv(0) = 2 * v(0) + 0.3 * v(1);
        Mv(1) = 0.3 * v(0) + 2 * v(1);
        return true;
    }
    // Damping 0.3 and a quadratic drag 0.05 |v| v make dF/dyd depend on the state; a spring 4 pulls toward x = 0.
    virtual void CalculateForce(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& yd,
                                ChVectorDynamic<>& F) override {
        F(0) = -0.3 * yd(0) - 0.05 * std::abs(yd(0)) * yd(0) - 4 * y(0) * y(0) * y(0);
        F(1) = -9.81 * m() - 0.3 * yd(1) - 0.05 * std::abs(yd(1)) * yd(1);
    }
    virtual bool CalculateForceJacobians(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& yd,
                                         const ChVectorDynamic<>& F, double alpha, double beta,
                                         ChMatrixDynamic<>& J) override {
        if (!analytic)
            return false;
        J(0, 0) = alpha * (-12 * y(0) * y(0)) + beta * (-0.3 - 0.1 * std::abs(yd(0)));
        J(1, 1) = beta * (-0.3 - 0.1 * std::abs(yd(1)));
        return true;
    }
    virtual void CalculateConstraintViolation(double t, const ChVectorDynamic<>& y, ChVectorDynamic<>& c) override {
        c(0) = y(0) * y(0) + y(1) * y(1) - L(t) * L(t);
    }
    virtual bool CalculateConstraintDerivative(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& c,
                                               ChVectorDynamic<>& ct) override {
        if (!analytic)
            return false;
        ct(0) = -2 * L(t) * 0.3 * std::cos(3 * t);
        return true;
    }
    virtual void CalculateConstraintJacobian(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& c,
                                             ChMatrixDynamic<>& J) override {
        J(0, 0) = 2 * y(0);
        J(0, 1) = 2 * y(1);
    }
    using ChExternalDynamicsDAE::IntLoadResidual_F;
    using ChExternalDynamicsDAE::IntLoadResidual_Mv;
    using ChExternalDynamicsDAE::IntLoadLumpedMass_Md;
    using ChExternalDynamicsDAE::IntLoadConstraint_C;
    using ChExternalDynamicsDAE::IntLoadConstraint_Ct;
    using ChExternalDynamicsDAE::IntLoadResidual_CqL;
    using ChExternalDynamicsDAE::IntStateScatter;
    using ChExternalDynamicsDAE::IntStateGatherReactions;
    using ChExternalDynamicsDAE::GetNumCoordsPosLevel;
    using ChExternalDynamicsDAE::GetNumCoordsVelLevel;
    using ChExternalDynamicsDAE::GetNumConstraints;
    using ChExternalDynamicsDAE::GetNumConstraintsBilateral;
    using ChExternalDynamicsDAE::LoadConstraintJacobians;
};

// Rotor: states (cos th, sin th), one speed w; torque -k sin th - c w + 0.4 sin t.
struct Rotor : public ChExternalDynamicsDAE {
    virtual Rotor* Clone() const override { return new Rotor(*this); }
    virtual bool InExplicitForm() const override { return true; }
    virtual bool IsStiff() const override { return true; }
    virtual unsigned int GetNumStates() const override { return 2; }
    virtual unsigned int GetNumStateDerivatives() const override { return 1; }
    virtual void SetInitialConditions(ChVectorDynamic<>& y0, ChVectorDynamic<>& yd0) override {
        y0(0) = std::cos(1.1);
        y0(1) = std::sin(1.1);
        yd0(0) = -0.7;
    }
    virtual void CalculateForce(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& yd,
                                ChVectorDynamic<>& F) override {
        F(0) = -25 * y(1) - 0.8 * yd(0) + 0.4 * std::sin(t);
    }
    virtual bool CalculateForceJacobians(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& yd,
                                         const ChVectorDynamic<>& F, double alpha, double beta,
                                         ChMatrixDynamic<>& J) override {
        J(0, 0) = alpha * (-25 * y(0)) + beta * (-0.8);
        return true;
    }
    virtual void IncrementState(const ChVectorDynamic<>& x, const ChVectorDynamic<>& Dv,
                                ChVectorDynamic<>& x_new) override {
        const double c = std::cos(Dv(0)), s = std::sin(Dv(0));
        x_new(0) = x(0) * c - x(1) * s;
        x_new(1) = x(1) * c + x(0) * s;
    }
    virtual void CalculateStateIncrement(const ChVectorDynamic<>& x, const ChVectorDynamic<>& x_new,
                                         ChVectorDynamic<>& Dv) override {
        Dv(0) = std::atan2(x(0) * x_new(1) - x(1) * x_new(0), x(0) * x_new(0) + x(1) * x_new(1));
    }
    using ChExternalDynamicsDAE::IntStateIncrement;
    using ChExternalDynamicsDAE::IntStateGetIncrement;
};

static std::shared_ptr<ChPhysicsItem> Make(int model) {
    switch (model) {
        case 0: return std::make_shared<Vdp>(1.5, false, false);
        case 1: return std::make_shared<Vdp>(6, true, false);
        case 2: return std::make_shared<Vdp>(6, true, true);
        case 3: return std::make_shared<Linear>();
        case 4: return std::make_shared<Pendulum>(false, false, false, false);
        case 5: return std::make_shared<Pendulum>(true, true, true, false);
        case 6: return std::make_shared<Pendulum>(true, true, true, true);
        default: return std::make_shared<Rotor>();
    }
}

static void RowOrZero(const ChVectorDynamic<>& v, bool zero) {
    for (int i = 0; i < v.size(); i++)
        std::cout << ',' << (zero ? 0.0 : v(i));
}

static void Print(int model, int stepper, int k, ChSystem& sys, ChPhysicsItem* item, ChBody* body) {
    std::cout << "0," << model << ',' << stepper << ',' << k << ',' << sys.GetChTime();
    if (auto ode = dynamic_cast<ChExternalDynamicsODE*>(item)) {
        Row(ode->GetStates());
        RowOrZero(ode->GetRHS(), k == 0);
    } else {
        auto dae = dynamic_cast<ChExternalDynamicsDAE*>(item);
        Row(dae->GetStates());
        Row(dae->GetStateDerivatives());
        RowOrZero(dae->GetForce(), k == 0);
        if (auto p = dynamic_cast<Pendulum*>(item)) {
            ChVectorDynamic<> L(1);
            p->IntStateGatherReactions(0, L);
            Row(L);
        }
    }
    std::cout << ',' << body->GetPos().z() << ',' << body->GetPosDt().z() << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    const ChTimestepper::Type types[] = {ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED, ChTimestepper::Type::EULER_EXPLICIT_II,
                                         ChTimestepper::Type::RUNGE_KUTTA, ChTimestepper::Type::HEUN,
                                         ChTimestepper::Type::LEAPFROG};
    // Static information.
    for (int model = 0; model < 8; model++) {
        auto item = Make(model);
        if (auto ode = std::dynamic_pointer_cast<ChExternalDynamicsODE>(item)) {
            auto y0 = ode->GetInitialStates();
            std::cout << "1,0," << model << ',' << ode->GetNumStates() << ',' << ode->IsStiff();
            Row(y0);
        } else {
            auto dae = std::dynamic_pointer_cast<ChExternalDynamicsDAE>(item);
            auto y0 = dae->GetInitialStates();
            auto yd0 = dae->GetInitialStateDerivatives();
            std::cout << "1,1," << model << ',' << dae->GetNumStates() << ',' << dae->GetNumStateDerivatives()
                      << ',' << dae->GetNumAlgebraicConstraints() << ',' << dae->InExplicitForm() << ','
                      << dae->IsStiff() << ',' << dae->IsRheonomous();
            Row(y0);
            Row(yd0);
        }
        std::cout << '\n';
    }
    // Hooks of the ODE (model 1) at its initial state, updated at t = 0.25.
    {
        auto v = std::make_shared<Vdp>(6, true, false);
        v->Initialize();
        ChState x(2, nullptr);
        ChStateDelta w(2, nullptr);
        double T = 0;
        v->IntStateGather(0, x, 0, w, T);
        v->IntStateScatter(0, x, 0, w, 0.25, UpdateFlags::UPDATE_ALL);
        ChVectorDynamic<> R(2), Md(2);
        ChStateDelta a(2, nullptr);
        R.setConstant(0.5);
        v->IntLoadResidual_F(0, R, 2.0);
        std::cout << "2,1,0"; Row(R); std::cout << '\n';
        ChVectorDynamic<> u(2);
        u << 3, -2;
        R.setConstant(0.5);
        v->IntLoadResidual_Mv(0, R, u, -1.5);
        std::cout << "2,1,1"; Row(R); std::cout << '\n';
        double err = 0;
        Md.setConstant(0.25);
        v->IntLoadLumpedMass_Md(0, Md, err, 3.0);
        std::cout << "2,1,2"; Row(Md); std::cout << ',' << err << '\n';
        v->IntStateGatherAcceleration(0, a);
        std::cout << "2,1,3"; Row(a); std::cout << '\n';
        std::cout << "2,1,4"; Row(x); Row(w); std::cout << ',' << v->GetNumCoordsPosLevel() << '\n';
    }
    // Hooks of the DAE (model 6) at its initial state, updated at t = 0.25.
    {
        auto p = std::make_shared<Pendulum>(true, true, true, true);
        p->Initialize();
        ChState y0(p->GetInitialStates(), nullptr);
        ChStateDelta yd0(p->GetInitialStateDerivatives(), nullptr);
        p->IntStateScatter(0, y0, 0, yd0, 0.25, UpdateFlags::UPDATE_ALL);
        ChVectorDynamic<> R(2), Md(2), Qc(1), L(1);
        R.setConstant(0.5);
        p->IntLoadResidual_F(0, R, 2.0);
        std::cout << "2,6,0"; Row(R); std::cout << '\n';
        ChVectorDynamic<> u(2);
        u << 3, -2;
        R.setConstant(0.5);
        p->IntLoadResidual_Mv(0, R, u, -1.5);
        std::cout << "2,6,1"; Row(R); std::cout << '\n';
        double err = 0;
        Md.setConstant(0.25);
        p->IntLoadLumpedMass_Md(0, Md, err, 3.0);
        std::cout << "2,6,2"; Row(Md); std::cout << ',' << err << '\n';
        Qc.setConstant(0.125);
        p->IntLoadConstraint_C(0, Qc, 4.0, 7.0, true, 1e-9);
        std::cout << "2,6,5"; Row(Qc); std::cout << '\n';
        Qc.setConstant(0.125);
        p->IntLoadConstraint_Ct(0, Qc, 4.0, 7.0);
        std::cout << "2,6,6"; Row(Qc); std::cout << '\n';
        R.setConstant(0.5);
        L(0) = 1.75;
        p->LoadConstraintJacobians();
        p->IntLoadResidual_CqL(0, R, L, -2.0);
        std::cout << "2,6,7"; Row(R); std::cout << '\n';
        std::cout << "2,6,8," << p->GetNumCoordsPosLevel() << ',' << p->GetNumCoordsVelLevel() << ','
                  << p->GetNumConstraints() << ',' << p->GetNumConstraintsBilateral() << '\n';
    }
    // Increments of the rotor (model 7).
    {
        auto r = std::make_shared<Rotor>();
        r->Initialize();
        ChState x(2, nullptr), xn(2, nullptr);
        x(0) = std::cos(1.1);
        x(1) = std::sin(1.1);
        ChStateDelta d(1, nullptr), back(1, nullptr);
        d(0) = 0.35;
        r->IntStateIncrement(0, xn, x, 0, d);
        r->IntStateGetIncrement(0, xn, x, 0, back);
        std::cout << "2,7,9"; Row(xn); Row(back); std::cout << '\n';
    }
    // Steps.
    for (int model = 0; model < 8; model++) {
        for (int s = 0; s < 5; s++) {
            ChSystemSMC sys;
            sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
            sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
            sys.SetTimestepperType(types[s]);
            auto body = chrono_types::make_shared<ChBody>();
            body->SetMass(2);
            body->SetPosDt(ChVector3d(0, 0, 1.5));
            sys.AddBody(body);
            auto item = Make(model);
            sys.Add(item);
            // Initialize the item (GetInitialStates runs both phases); its right side and force are not
            // computed before the first step, so the row of k = 0 prints them as 0.
            if (auto ode = std::dynamic_pointer_cast<ChExternalDynamicsODE>(item))
                ode->GetInitialStates();
            else
                std::dynamic_pointer_cast<ChExternalDynamicsDAE>(item)->GetInitialStates();
            Print(model, s, 0, sys, item.get(), body.get());
            for (int k = 1; k <= 80; k++) {
                sys.DoStepDynamics(0.0125);
                Print(model, s, k, sys, item.get(), body.get());
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$out/external.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/external"
"$out/external" > "$out/cpp.csv"
