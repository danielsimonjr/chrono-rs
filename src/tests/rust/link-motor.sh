#!/usr/bin/env bash
# bash link-motor.sh BUILD OUT
# ChLinkMotorRotationAngle, -Speed, -Torque and ChLinkMotorLinearPosition, -Speed, -Force between two moving bodies.
# Headerless cpp.csv with these row kinds:
# Kind 0: 0, case, motor (0 to 5 in the order above), the five flags of SetSpindleConstraint (x, y, z, rx, ry) or
#   SetGuideConstraint (x, y, rx, ry, rz), offset, drift avoidance, the law (0 constant, 1 ramp, 2 sine; four parameters), then frame 1
#   and 2 on their bodies (7 each).
# Kind 1: 1, case, time, 1 when disabled, the hidden variable, then position, rotation, velocity, angular velocity in body
#   axes, acceleration and angular acceleration in body axes of body 1 and 2 (19 each), then the results: the angle or
#   position and its two derivatives, the motor torque or force, GetMotorAngleWrapped and GetMotorNumTurns (zero for a
#   linear motor), GetNumCoordsPosLevel, the reactions on body 1 and 2 (6 each), IntLoadResidual_F with c = 2 on the bodies
#   (12) and on the hidden variable, the count of rows and for each row the violation, IntLoadConstraint_C with c = 2, the
#   same within 0.1, IntLoadConstraint_Ct with c = 2 and the Jacobian (12); then, unless disabled, the 12 x 12 matrix of
#   LoadKRMMatrices with Kfactor 1.5. The multipliers are 20 (j + 0.5), negated at every third step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-motor.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#define protected public
#define private public
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorLinearForce.h"
#undef private
#include "chrono/physics/ChBody.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChSystemNSC.h"
#undef protected

using namespace chrono;

static void put(double v) { std::cout << ',' << v; }
static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
static void put(const ChFramed& f) { put(f.GetPos()); put(f.GetRot()); }
static void put(const ChWrenchd& w) { put(w.force); put(w.torque); }

struct Law { int kind; double p[4]; };
static std::shared_ptr<ChFunction> function(const Law& l) {
    if (l.kind == 0) return chrono_types::make_shared<ChFunctionConst>(l.p[0]);
    if (l.kind == 1) return chrono_types::make_shared<ChFunctionRamp>(l.p[0], l.p[1]);
    return chrono_types::make_shared<ChFunctionSine>(l.p[0], l.p[1], l.p[2], l.p[3]);
}

struct Case { int cls; bool c[5]; double offset; bool avoid; Law law; };

template <class M> static void constrain(M& m, const bool* c, bool named);
template <> void constrain(ChLinkMotorRotation& m, const bool* c, bool named) {
    if (named) m.SetSpindleConstraint(ChLinkMotorRotation::SpindleConstraint::OLDHAM);
    else m.SetSpindleConstraint(c[0], c[1], c[2], c[3], c[4]);
}
template <> void constrain(ChLinkMotorLinear& m, const bool* c, bool named) {
    if (named) m.SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::SPHERICAL);
    else m.SetGuideConstraint(c[0], c[1], c[2], c[3], c[4]);
}

static void run(int n, const Case& s) {
    ChSystemNSC sys;
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    ChFramed f1({0.3, 0.1, -0.2}, QuatFromAngleAxis(0.9, ChVector3d(2, -1, 1).GetNormalized()));
    ChFramed f2({-0.2, 0.25, 0.15}, QuatFromAngleAxis(1.1, ChVector3d(1, 1, 3).GetNormalized()));
    // Frame 1 turns by 1.3 rad a step about Z of frame 2, with a small tilt and a small gap.
    auto pose = [&](int k) {
        b2->SetPos({0.9, 0.4 - 0.1 * k, 0.3});
        b2->SetRot(QuatFromAngleAxis(-0.8 + 0.3 * k, ChVector3d(-1, 1, 2).GetNormalized()));
        b2->SetPosDt({-0.1, 0.2, 0.05 * k});
        b2->SetAngVelLocal({0.1 * k, 0.3, -0.2});
        b2->SetPosDt2({0.4, -0.1 * k, 0.2});
        b2->SetAngAccLocal({0.3, 0.1, -0.2 * k});
        ChFramed gap({0.05, -0.03, 0.1 + 0.07 * k}, QuatFromAngleAxis(0.1, ChVector3d(1, -1, 0.5).GetNormalized()) * QuatFromAngleZ((k < 5 ? 1.3 : -0.9) * k));
        ChFramed b = f1.GetInverse() >> (gap >> (f2 >> *b2));
        b1->SetPos(b.GetPos());
        b1->SetRot(b.GetRot());
        b1->SetPosDt({0.3, 0.1 * k, -0.2});
        b1->SetAngVelLocal({0.2, -0.4, 0.1 * k});
        b1->SetPosDt2({0.1 * k, 0.5, -0.3});
        b1->SetAngAccLocal({-0.2, 0.1 * k, 0.6});
        b1->Update(0, UpdateFlags::UPDATE_ALL);
        b2->Update(0, UpdateFlags::UPDATE_ALL);
    };
    pose(0);
    std::shared_ptr<ChLinkMotor> link;
    std::shared_ptr<ChLinkMotorRotation> turn;
    std::shared_ptr<ChLinkMotorLinear> slide;
    if (s.cls == 0) {
        auto m = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        m->SetAngleOffset(s.offset);
        link = turn = m;
    } else if (s.cls == 1) {
        auto m = chrono_types::make_shared<ChLinkMotorRotationSpeed>();
        m->SetAngleOffset(s.offset);
        m->AvoidAngleDrift(s.avoid);
        link = turn = m;
    } else if (s.cls == 2) {
        link = turn = chrono_types::make_shared<ChLinkMotorRotationTorque>();
    } else if (s.cls == 3) {
        auto m = chrono_types::make_shared<ChLinkMotorLinearPosition>();
        m->SetMotionOffset(s.offset);
        link = slide = m;
    } else if (s.cls == 4) {
        auto m = chrono_types::make_shared<ChLinkMotorLinearSpeed>();
        m->SetMotionOffset(s.offset);
        m->SetAvoidPositionDrift(s.avoid);
        link = slide = m;
    } else {
        link = slide = chrono_types::make_shared<ChLinkMotorLinearForce>();
    }
    if (link->GetMotorFunction()->GetVal(3) != 0) throw std::runtime_error("default law");
    link->SetMotorFunction(function(s.law));
    // The masks of cases 4 (spindle) and 12 (guide) come from the named constraint.
    bool named = n == 4 || n == 12;
    if (turn) constrain<ChLinkMotorRotation>(*turn, s.c, named);
    else constrain<ChLinkMotorLinear>(*slide, s.c, named);
    link->Initialize(b1, b2, true, f1, f2);
    link->SetUseTangentStiffness(true);
    sys.AddLink(link);
    sys.Setup();
    b1->Variables().SetOffset(0);
    b2->Variables().SetOffset(6);
    ChPhysicsItem& item = *link;
    std::cout << "0," << n;
    put(s.cls);
    for (bool c : s.c) put(c);
    put(s.offset);
    put(s.avoid);
    put(s.law.kind);
    for (double p : s.law.p) put(p);
    put(f1);
    put(f2);
    std::cout << '\n';
    for (int k = 0; k < 9; k++) {
        pose(k);
        bool off = k == 8;
        double time = 0.13 * k, hidden = 0.4 * k - 0.3;
        link->SetDisabled(off);
        int states = item.GetNumCoordsPosLevel();
        if (states) {
            ChState x(1, nullptr);
            ChStateDelta v(1, nullptr), a(1, nullptr);
            x(0) = 0;
            v(0) = hidden;
            item.IntStateScatter(0, x, 0, v, time, UpdateFlags::UPDATE_ALL);
            v(0) = 0;
            double T;
            item.IntStateGather(0, x, 0, v, T);
            if (v(0) != hidden || T != time) throw std::runtime_error("hidden state");
        } else {
            hidden = 0;
            link->Update(time, UpdateFlags::UPDATE_ALL);
        }
        int m = link->GetNumConstraints();
        ChVectorDynamic<> L(m), C(m), D(m), T(m), F(13);
        C.setZero();
        D.setZero();
        T.setZero();
        F.setZero();
        for (int j = 0; j < m; j++) L(j) = 20 * (j + 0.5) * (k % 3 == 0 ? -1 : 1);
        link->IntStateScatterReactions(0, L);
        link->IntLoadConstraint_C(0, C, 2, 0, false, 0);
        link->IntLoadConstraint_C(0, D, 2, 0, true, 0.1);
        if (!off) item.IntLoadConstraint_Ct(0, T, 2, 0);
        item.IntLoadResidual_F(states ? 12 : 0, F, 2);
        std::cout << "1," << n;
        put(time);
        put(off);
        put(hidden);
        for (auto& b : {b1, b2}) {
            put(b->GetPos());
            put(b->GetRot());
            put(b->GetPosDt());
            put(b->GetAngVelLocal());
            put(b->GetPosDt2());
            put(b->GetAngAccLocal());
        }
        put(turn ? turn->GetMotorAngle() : slide->GetMotorPos());
        put(turn ? turn->GetMotorAngleDt() : slide->GetMotorPosDt());
        put(turn ? turn->GetMotorAngleDt2() : slide->GetMotorPosDt2());
        put(turn ? turn->GetMotorTorque() : slide->GetMotorForce());
        put(turn ? turn->GetMotorAngleWrapped() : 0);
        put(turn ? turn->GetMotorNumTurns() : 0);
        put(states);
        put(link->GetReaction1());
        put(link->GetReaction2());
        for (int i = 0; i < 13; i++) put(F(i));
        put(m);
        auto violation = link->GetConstraintViolation();
        for (int j = 0; j < m; j++) {
            ChVectorDynamic<> R(12), E(m);
            R.setZero();
            E.setZero();
            E(j) = 1;
            link->IntLoadResidual_CqL(0, R, E, 1);
            put(violation(j));
            put(C(j));
            put(D(j));
            put(T(j));
            for (int i = 0; i < 12; i++) put(R(i));
        }
        if (!off) {
            link->LoadKRMMatrices(1.5, 7, 9);
            auto K = link->Kmatr->GetMatrix();
            for (int i = 0; i < 12; i++)
                for (int j = 0; j < 12; j++) put(K(i, j));
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    const Law ramp = {1, {0.2, 0.7}}, sine = {2, {0.6, 1.5, 0.2, 0.05}}, still = {0, {0.8}};
    const Case cases[] = {
        {0, {1, 1, 1, 1, 1}, 0, 1, ramp},     {0, {1, 0, 1, 0, 1}, 0.3, 1, sine},
        {0, {0, 0, 0, 0, 0}, -0.2, 1, still}, {1, {1, 1, 1, 1, 1}, 0.25, 1, sine},
        {1, {0, 0, 0, 1, 1}, 0.1, 0, ramp},   {1, {0, 1, 1, 1, 0}, -0.4, 1, still},
        {2, {1, 1, 1, 1, 1}, 0, 1, sine},     {2, {1, 1, 0, 1, 1}, 0, 1, ramp},
        {3, {1, 1, 1, 1, 1}, 0.15, 1, sine},  {3, {0, 1, 0, 1, 1}, -0.3, 1, ramp},
        {3, {0, 0, 0, 0, 0}, 0, 1, still},    {4, {1, 1, 1, 1, 1}, 0.2, 1, ramp},
        {4, {1, 1, 0, 0, 0}, 0.1, 0, sine},   {4, {1, 0, 1, 0, 1}, -0.1, 1, still},
        {5, {1, 1, 1, 1, 1}, 0, 1, sine},     {5, {0, 1, 1, 0, 0}, 0, 1, ramp},
    };
    int n = 0;
    for (auto& c : cases) run(n++, c);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
