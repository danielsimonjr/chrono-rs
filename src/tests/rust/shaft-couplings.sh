#!/usr/bin/env bash
# bash shaft-couplings.sh BUILD OUT
# Shaft couplings outside a step of the system. Headerless cpp.csv with these row kinds:
# Kind 0: 0, coupling (0 gearbox, 1 angled gearbox, 2 planetary, 3 position motor, 4 speed motor, 5 torque converter),
#   GetNumAffectedCoords (-1 when the class has none), GetNumConstraintsBilateral, GetNumCoordsPosLevel.
# Kind 1: ChShaftsFreewheel, one row for each step of a case: 1, case, free forward, angle between teeth (0 when jamming),
#   phase, solver (0 PSOR, 1 MINRES, 2 sparse QR), inertias of shaft 1 and 2, 1 when shaft 2 is fixed, time, step size, angles of
#   shaft 1 and 2, speeds of shaft 1 and 2, then after Setup: IsEngaged, IsFree, the largest rotation reached, the reaction, the
#   Jacobian (2), the compliance, IntLoadConstraint_C with c = 2 at shaft 1 turned 0.01 rad further back, the same within 0.05;
#   the multiplier given to IntStateScatterReactions and the reaction that it leaves.
# Kind 2: ChShaftsLoad with the torque -5 r + 0.7 r^3 - 0.3 w |w|: 2, case, angles (2), speeds (2), GetTorque, load (2), K (4), R (4).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/shaft-couplings.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <cmath>
#define protected public
#define private public
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChShaftsFreewheel.h"
#include "chrono/physics/ChShaftsGearbox.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftsMotorPosition.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/physics/ChShaftsTorqueConverter.h"
#include "chrono/physics/ChShaftsLoads.h"
#undef private
#undef protected
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/solver/ChSolverPSOR.h"

using namespace chrono;

static void put(double v) { std::cout << ',' << v; }

class Law : public ChShaftsLoad {
  public:
    using ChShaftsLoad::ChShaftsLoad;
    Law* Clone() const override { return new Law(*this); }
    bool IsStiff() override { return true; }
    void ComputeShaftShaftTorque(const double r, const double w, double& t) override { t = -5 * r + 0.7 * r * r * r - 0.3 * w * std::abs(w); }
};

template <class T> static void counts(int k, bool affected) {
    T c;
    std::cout << "0," << k;
    if constexpr (requires { c.GetNumAffectedCoords(); }) put(affected ? c.GetNumAffectedCoords() : -1); else put(-1);
    put(c.GetNumConstraintsBilateral());
    put(c.GetNumCoordsPosLevel());
    std::cout << '\n';
}

struct Case { bool forward; double pitch, phase; int solver; bool fixed; };
struct Step { double time, dt, a1, a2, w1, w2, l; };

int main() {
    std::cout << std::setprecision(17);
    counts<ChShaftsGearbox>(0, true);
    counts<ChShaftsGearboxAngled>(1, true);
    counts<ChShaftsPlanetary>(2, true);
    counts<ChShaftsMotorPosition>(3, true);
    counts<ChShaftsMotorSpeed>(4, true);
    counts<ChShaftsTorqueConverter>(5, false);
    const Case cases[] = {
        {true, 0.25, 0.1, 1, false}, {true, 0.25, 0.1, 2, false},  {false, 0.25, -0.05, 2, true}, {true, 0, 0, 2, false},
        {false, 0, 0, 1, false},     {true, 0.25, 0.1, 0, false}, {false, 0, 0, 0, false},       {true, 0.4, 0, 3, false},
    };
    // Free, turning back, engaged, pushed, pulled once, pushed, pulled twice, free, at a tooth again, the same time again.
    const Step steps[] = {
        {0, 0.01, 0.2, 0, 1, 0, 3},        {0.01, 0.01, 0.42, 0, 2, 0, 3},     {0.02, 0.01, 0.38, 0, -1, 0, -4},
        {0.03, 0.01, 0.355, 0, -1, 0.2, 5}, {0.04, 0.01, 0.351, 0, 0, 0, 6},   {0.05, 0.01, 0.349, 0, 0.1, 0, -2},
        {0.06, 0.01, 0.352, 0, 0, 0, 1},   {0.07, 0.01, 0.35, 0, 0, 0, -3},   {0.08, 0.01, 0.35, 0, 0.5, 0, -1},
        {0.09, 0.01, 0.36, 0, 1, 0, 2},    {0.1, 0.01, 0.9, 0.05, 4, 1, 2},   {0.11, 0.05, 0.89, 0.05, -3, 1, 7},
        {0.11, 0.05, 1.3, 0.05, 1, 0, 8},  {0.12, 0.01, 1.2, 0.05, -40, 0, 9},
    };
    int n = 0;
    for (auto& c : cases) {
        ChSystemNSC sys;
        auto s1 = chrono_types::make_shared<ChShaft>();
        auto s2 = chrono_types::make_shared<ChShaft>();
        s1->SetInertia(0.7);
        s2->SetInertia(2.5);
        s2->SetFixed(c.fixed);
        sys.AddShaft(s1);
        sys.AddShaft(s2);
        auto wheel = chrono_types::make_shared<ChShaftsFreewheel>();
        wheel->Initialize(s1, s2);
        if (c.pitch == 0) wheel->SetJammingMode(); else wheel->SetRatchetingModeStep(c.pitch);
        wheel->SetPhase(c.phase);
        if (!c.forward) wheel->SetFreeBackward();
        sys.Add(wheel);
        double dir = c.forward ? 1 : -1;
        int k = 0;
        for (auto& s : steps) {
            // Case 7 changes its solver from step to step.
            int solver = c.solver < 3 ? c.solver : (k / 3) % 3;
            if (solver == 0) sys.SetSolver(chrono_types::make_shared<ChSolverPSOR>());
            if (solver == 1) sys.SetSolver(chrono_types::make_shared<ChSolverMINRES>());
            if (solver == 2) sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
            sys.SetChTime(s.time);
            sys.step = s.dt;
            s1->SetPos(dir * s.a1);
            s2->SetPos(dir * s.a2);
            s1->SetPosDt(dir * s.w1);
            s2->SetPosDt(dir * s.w2);
            wheel->Setup();
            wheel->LoadConstraintJacobians();
            std::cout << "1," << n;
            for (double v : {double(c.forward), c.pitch, c.phase, double(solver), s1->GetInertia(), s2->GetInertia(), double(c.fixed), s.time, s.dt,
                             s1->GetPos(), s2->GetPos(), s1->GetPosDt(), s2->GetPosDt()})
                put(v);
            put(wheel->IsEngaged());
            put(wheel->IsFree());
            put(wheel->alpha_max);
            put(wheel->GetReaction1());
            put(wheel->constraint.Get_Cq_a()(0));
            put(wheel->constraint.Get_Cq_b()(0));
            put(wheel->constraint.GetComplianceTerm());
            s1->SetPos(dir * (s.a1 - 0.01));
            ChVectorDynamic<> Q(1), L(1);
            Q(0) = 0;
            wheel->IntLoadConstraint_C(0, Q, 2, 0, false, 0);
            put(Q(0));
            Q(0) = 0;
            wheel->IntLoadConstraint_C(0, Q, 2, 0, true, 0.05);
            put(Q(0));
            L(0) = dir * s.l;
            wheel->IntStateScatterReactions(0, L);
            put(L(0));
            put(wheel->GetReaction1());
            std::cout << '\n';
            k++;
        }
        n++;
    }
    const double states[][4] = {{0.3, -0.2, 1.5, 0.4}, {2.8, 0.1, -3, 0.2}, {-7, 1, 0.5, 0.5}, {0, 0, 0, 0}};
    n = 0;
    for (auto& s : states) {
        ChSystemNSC sys;
        auto s1 = chrono_types::make_shared<ChShaft>();
        auto s2 = chrono_types::make_shared<ChShaft>();
        sys.AddShaft(s1);
        sys.AddShaft(s2);
        s1->SetPos(s[0]);
        s2->SetPos(s[1]);
        s1->SetPosDt(s[2]);
        s2->SetPosDt(s[3]);
        Law load(s1, s2);
        load.Update(0, UpdateFlags::UPDATE_ALL);
        std::cout << "2," << n++;
        for (double v : s) put(v);
        put(load.GetTorque());
        put(load.load_Q(0));
        put(load.load_Q(1));
        for (auto* m : {&load.m_jacobians->K, &load.m_jacobians->R})
            for (int i = 0; i < 2; i++)
                for (int j = 0; j < 2; j++) put((*m)(i, j));
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++20 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
