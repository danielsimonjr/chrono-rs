#!/usr/bin/env bash
# bash link-tsda.sh BUILD OUT
# ChLinkTSDA between two moving bodies: the linear law, a force functor and internal states with an ODE, stiff and
# not, points in body and world axes, points that coincide, a fixed body, a disabled link and a link that is no longer
# stiff. Headerless cpp.csv; each case has these rows (the first two fields are the row kind and the case):
# 0: law (0 linear, 1 cubic functor, 2 functor of the states), ODE (0 none, 1 without and 2 with CalculateJac), stiff,
#    local, rest length given, rest length, k, r, f, disabled, body 1 fixed, unstiff after the update, time, both points
#    (6), then the position, rotation, velocity and local angular velocity (13) of each body at Initialize and at Update
# 1: GetRestLength, GetLength, GetDeformation, GetVelocity, GetForce, GetPoint1Rel, GetPoint2Rel, GetPoint1Abs,
#    GetPoint2Abs, the origins of GetFrame1Rel and GetFrame2Rel, GetReaction2 force, GetNumCoordsPosLevel, IsActive,
#    the generalized force, IntStateGather, IntStateGatherAcceleration, IntLoadResidual_F (c = 1.5),
#    IntLoadResidual_Mv (c = 2, v = 1, 2) and IntLoadLumpedMass_Md (c = 3)
# 2: dQ/dx, 3: dQ/dv, 4: LoadKRMMatrices(0.7, 0.3), row by row (only with Jacobians)
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-tsda.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#define protected public
#define private public
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#undef private
#undef protected

using namespace chrono;

struct Cubic : ChLinkTSDA::ForceFunctor {
    double evaluate(double t, double rest, double length, double vel, const ChLinkTSDA&) override {
        double x = length - rest;
        return 5 * t - 40 * x * x * x - 3 * vel * std::abs(vel);
    }
};

struct OfStates : ChLinkTSDA::ForceFunctor {
    double evaluate(double, double, double, double vel, const ChLinkTSDA& link) override {
        return 100 * link.GetStates()(0) - 20 * vel;
    }
};

struct Coupled : ChLinkTSDA::ODE {
    bool jac;
    Coupled(bool j) : jac(j) {}
    unsigned int GetNumStates() const override { return 2; }
    void SetInitialConditions(ChVectorDynamic<>& y, const ChLinkTSDA&) override { y(0) = 0.3, y(1) = -0.2; }
    void CalculateRHS(double t, const ChVectorDynamic<>& y, ChVectorDynamic<>& f, const ChLinkTSDA& link) override {
        f(0) = -3 * y(0) + y(1) * t + y(0) * y(1);
        f(1) = 2 * y(0) * y(0) - y(1) + link.GetLength() * link.GetVelocity();
    }
    bool CalculateJac(double t, const ChVectorDynamic<>& y, const ChVectorDynamic<>& f, ChMatrixDynamic<>& J,
                      const ChLinkTSDA&) override {
        if (!jac) return false;
        J(0, 0) = -3 + y(1), J(0, 1) = t + y(0);
        // The first entry of the right-hand side is in the matrix, so that a wrong argument shows.
        J(1, 0) = 4 * y(0) + 1000 * f(0), J(1, 1) = -1;
        return true;
    }
};

struct State {
    ChVector3d p;
    ChQuaterniond q;
    ChVector3d v, w;
};

static std::ostringstream line;
static void put(double x) { line << ',' << x; }
static void put(const ChVector3d& v) { put(v.x()), put(v.y()), put(v.z()); }
static void put(const ChQuaterniond& q) { put(q.e0()), put(q.e1()), put(q.e2()), put(q.e3()); }
static void put(const State& s) { put(s.p), put(s.q), put(s.v), put(s.w); }
template <class M>
static void all(const M& m) {
    for (int i = 0; i < m.rows(); i++)
        for (int j = 0; j < m.cols(); j++) put(m(i, j));
}
static void start(int kind, int c) {
    line.str("");
    line << std::setprecision(17) << kind << ',' << c;
}
static void end() { std::cout << line.str() << '\n'; }

static void set(ChBody& b, const State& s) {
    b.SetPos(s.p);
    b.SetRot(s.q);
    b.SetPosDt(s.v);
    b.SetAngVelLocal(s.w);
}

int main() {
    // law, ODE, stiff, local, rest given, disabled, fixed, unstiff afterwards
    int cases[][8] = {{0, 0, 0, 1, 0, 0, 0, 0}, {0, 0, 1, 0, 1, 0, 0, 0}, {1, 0, 1, 1, 0, 0, 0, 0},
                      {1, 0, 0, 0, 1, 0, 0, 0}, {2, 1, 0, 1, 0, 0, 0, 0}, {2, 1, 1, 1, 1, 0, 0, 0},
                      {2, 2, 1, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 1, 0, 0, 0}, {0, 0, 1, 1, 1, 0, 1, 1},
                      {2, 2, 1, 1, 0, 1, 0, 0}, {0, 1, 1, 1, 0, 0, 0, 0}};
    int n = sizeof(cases) / sizeof(cases[0]);
    for (int c = 0; c < n; c++) {
        auto [law, ode, stiff, local, given, disabled, fixed, unstiff] = cases[c];
        State a1{{0.3, -0.2, 0.5}, QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()), {0.4, -0.1, 0.25}, {0.3, -0.5, 0.8}};
        State a2{{1.1, 0.4, -0.3}, QuatFromAngleAxis(1.1, ChVector3d(-2, 1, 0.5).GetNormalized()), {-0.2, 0.3, 0.1}, {-0.6, 0.2, 0.4}};
        State b1{{0.35, -0.15, 0.42}, QuatFromAngleAxis(0.75, ChVector3d(1, 2.2, 3).GetNormalized()), {0.5, -0.3, 0.2}, {0.2, -0.4, 0.9}};
        State b2{{1.4, 0.45, -0.2}, QuatFromAngleAxis(1.3, ChVector3d(-2, 1.1, 0.4).GetNormalized()), {-0.1, 0.35, 0.3}, {-0.5, 0.1, 0.6}};
        ChVector3d p1(0.1, 0.2, -0.15), p2(-0.25, 0.05, 0.3);
        if (c == 7) {
            // Both points at one place, with the bodies where they were at Initialize.
            p1 = p2 = ChVector3d(0.6, 0.1, 0.2);
            b1 = a1, b2 = a2;
            b1.q = b2.q = a1.q = a2.q = QUNIT;
            b1.p = a1.p = ChVector3d(0.5, 0, 0);
            b2.p = a2.p = ChVector3d(1, 0.5, 0.25);
        }
        double rest = 0.4, k = 120, r = 7, f = 2.5, t = 0.37;
        start(0, c);
        for (double x : {law * 1., ode * 1., stiff * 1., local * 1., given * 1., rest, k, r, f, disabled * 1., fixed * 1., unstiff * 1., t}) put(x);
        put(p1), put(p2), put(a1), put(a2), put(b1), put(b2);
        end();

        ChSystemNSC sys;
        auto body1 = chrono_types::make_shared<ChBody>(), body2 = chrono_types::make_shared<ChBody>();
        sys.AddBody(body1), sys.AddBody(body2);
        set(*body1, a1), set(*body2, a2);
        auto link = chrono_types::make_shared<ChLinkTSDA>();
        Coupled states(ode == 2);
        if (given) link->SetRestLength(rest);
        link->SetSpringCoefficient(k), link->SetDampingCoefficient(r), link->SetActuatorForce(f);
        link->IsStiff(stiff);
        if (law == 1) link->RegisterForceFunctor(chrono_types::make_shared<Cubic>());
        if (law == 2) link->RegisterForceFunctor(chrono_types::make_shared<OfStates>());
        if (ode) link->RegisterODE(&states);
        link->Initialize(body1, body2, local, p1, p2);
        body1->SetFixed(fixed);
        set(*body1, b1), set(*body2, b2);
        body1->Variables().SetOffset(0), body2->Variables().SetOffset(6);
        body1->Variables().SetDisabled(fixed);
        link->SetDisabled(disabled);
        link->Update(t, UpdateFlags::UPDATE_ALL);
        if (unstiff) {
            link->IsStiff(false);
            link->Update(t, UpdateFlags::UPDATE_ALL);
        }
        int m = link->GetNumCoordsPosLevel(), size = 12 + m;
        start(1, c);
        put(link->GetRestLength()), put(link->GetLength()), put(link->GetDeformation()), put(link->GetVelocity()), put(link->GetForce());
        put(link->GetPoint1Rel()), put(link->GetPoint2Rel()), put(link->GetPoint1Abs()), put(link->GetPoint2Abs());
        put(link->GetFrame1Rel().GetPos()), put(link->GetFrame2Rel().GetPos());
        put(link->react_force);
        put(m), put(link->IsActive());
        all(link->m_Qforce);
        ChState x(m + 1, nullptr);
        ChStateDelta v(m + 1, nullptr), a(m + 1, nullptr);
        x.setZero(m + 1, nullptr), v.setZero(m + 1, nullptr), a.setZero(m + 1, nullptr);
        double T;
        link->IntStateGather(0, x, 0, v, T);
        link->IntStateGatherAcceleration(0, a);
        for (int i = 0; i < m; i++) put(v(i));
        for (int i = 0; i < m; i++) put(a(i));
        ChVectorDynamic<> R(size), Mv(size), w(size), Md(size);
        R.setZero(), Mv.setZero(), Md.setZero(), w.setZero();
        for (int i = 0; i < m; i++) w(12 + i) = i + 1;
        link->IntLoadResidual_F(12, R, 1.5);
        all(R);
        link->IntLoadResidual_Mv(12, Mv, w, 2);
        double err = 0;
        link->IntLoadLumpedMass_Md(12, Md, err, 3);
        for (int i = 0; i < m; i++) put(Mv(12 + i));
        for (int i = 0; i < m; i++) put(Md(12 + i));
        end();
        if (link->m_jacobians) {
            start(2, c), all(link->m_jacobians->m_K), end();
            start(3, c), all(link->m_jacobians->m_R), end();
            link->LoadKRMMatrices(0.7, 0.3, 0);
            start(4, c), all(link->m_jacobians->m_KRM.GetMatrix()), end();
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
