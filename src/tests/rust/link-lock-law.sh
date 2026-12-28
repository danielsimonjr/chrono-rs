#!/usr/bin/env bash
# bash link-lock-law.sh BUILD OUT
# Use this generator against C++ at 47d2a9b0d1 for the historical compiled_quirks rows.
# Case 2 is the corrected HeldPulley control. Its subclass also refreshes geometry on a nonvisual step.
# The lock joints with a law, each evaluated by its Update on two moving bodies over 20 steps: ChLinkLockPulley,
# ChLinkLockGear, ChLinkLockClearance and ChLinkLockBrake. Headerless cpp.csv with these row kinds:
# Kind 0: 0, case, class (0 pulley, 1 gear, 2 clearance, 3 brake), 1 when a subclass keeps the imposed belt length, the
#   eight settings of the class (see `run`), then the frames of the two shafts in their bodies (pulley and gear) or
#   the two world frames of Initialize (7 each).
# Kind 1: 1, case, step, time, 1 with the flag VISUAL_ASSETS, 1 when disabled, body 1 and body 2 (position,
#   rotation, velocity, local angular velocity, acceleration, local angular acceleration: 19 each), then the results:
#   the constraint count, GetRelCoordsys and its derivative (positions), C, C_dt, Cqw1 (6) and Cqw2 (6) of the first active
#   row (zeros without one), the accumulated force and torque, markers 1 and 2 in their bodies (7 each), the imposed
#   position and the X component of its second derivative, IntLoadResidual_F with c = 1.5 (12), IntLoadResidual_CqL
#   with c = 0.5 for the multipliers 20 (j + 0.5), negated at every third step (12), IntLoadConstraint_C with c = 2 of the
#   first row, GetReaction2 after IntStateScatterReactions (6), then for each class:
#   pulley: ratio, distance, belt points (upper 1 and 2, lower 1 and 2), shaft directions and positions, internal state (32).
#   gear: ratio, contact force, compliance after LoadKRMMatrices(0.7, 0.3, 0), stiffness, damping, shaft directions
#     and positions, internal state (33).
#   clearance: eccentricity, angular location, rotation angle, contact position, normal and force, normal and tangential
#     force, tangential speed.
#   brake: last_dir, must_stick.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-lock-law.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#define protected public
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkLockBrake.h"
#include "chrono/physics/ChLinkLockClearance.h"
#include "chrono/physics/ChLinkLockGear.h"
#include "chrono/physics/ChLinkLockPulley.h"
#include "chrono/physics/ChSystemNSC.h"
#undef protected
#include "chrono/input_output/ChCheckpointBlock.h"

using namespace chrono;

static void put(double v) { std::cout << ',' << v; }
static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
static void put(const ChFramed& f) { put(f.GetPos()); put(f.GetRot()); }
static void put(ChBody& b) {
    put(b.GetPos()); put(b.GetRot()); put(b.GetPosDt()); put(b.GetAngVelLocal()); put(b.GetPosDt2()); put(b.GetAngAccLocal());
}
static void put_state(const ChLinkBase& link) {
    ChCheckpointWriter w;
    link.SaveInternalState(w);
    for (auto& e : w.GetEntries()) put(e.value);
}

// ChLinkLockPulley without the reset of deltaC in ChLinkLockLock::UpdateTime: the belt length that Update imposes stays.
class HeldPulley : public ChLinkLockPulley {
  public:
    void UpdateTime(double time) override { ChLinkLock::UpdateTime(time); }
    // Retain the input flag in the trace. Before #507 the base class skipped the physical
    // belt update on a nonvisual step, even when UpdateTime kept the imposed length.
    void Update(double time, UpdateFlags flags) override {
        ChLinkLockPulley::Update(time, flags | UpdateFlags::VISUAL_ASSETS);
    }
};

static void run(int c) {
    ChSystemNSC sys;
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    int kind = c < 4 ? 0 : c < 8 ? 1 : c < 10 ? 2 : 3;
    std::vector<double> s(8, 0.0);
    // Pulley: radius 1, radius 2, phase, enforce phase, limit on Y active.
    if (c == 0) s = {0.3, 0.2, 0, 0, 0, 0, 0, 0};
    if (c == 1) s = {0.25, 0.4, 0.4, 1, 0, 0, 0, 0};
    if (c == 2) s = {0.3, 0.2, -0.7, 1, 0, 0, 0, 0};
    if (c == 3) s = {0.2, 0.2, 0.1, 1, 1, 0, 0, 0};
    // Gear: ratio, pressure angle, helix angle, epicyclic, phase mode (0 free, 1 enforced, 2 automatic), phase,
    // teeth (0 rigid, 1 normal stiffness, 2 tangential stiffness) with their stiffness (the damping is 30).
    if (c == 4) s = {0.5, 0.35, 0.2, 0, 2, 0, 0, 0};
    if (c == 5) s = {0.4, 0.3, 0.1, 1, 1, 0.2, 1, 2000};
    if (c == 6) s = {0.7, 0.25, -0.15, 0, 1, -0.3, 2, 5000};
    if (c == 7) s = {1.5, 0, 0, 0, 0, 0, 0, 0};
    // Clearance: clearance, friction, restitution, diameter, X row locked.
    if (c == 8) s = {0.05, 0.3, 0.4, 0.6, 0, 0, 0, 0};
    if (c == 9) s = {0.08, 0.3, 0.4, 0.5, 1, 0, 0, 0};
    // Brake: torque, sticking coefficient, mode, spring of the same degree of freedom, disabled from step 12 to 15.
    if (c == 10) s = {4, 1.1, 0, 0, 0, 0, 0, 0};
    if (c == 11) s = {4, 1.5, 1, 7, 0, 0, 0, 0};
    if (c == 12) s = {-3, 0.9, 0, 5, 1, 0, 0, 0};
    bool bevel = c == 6;
    ChQuaterniond q0 = QuatFromAngleAxis(0.6, ChVector3d(1, -2, 2).GetNormalized());
    ChFramed f1({0.02, 0, 0.1}, QUNIT), f2({0, -0.03, 0.1}, bevel ? QuatFromAngleY(-1.2) : QUNIT);
    if (c == 4 || c == 0)
        f2.SetPos({0, -0.03, 0.25});  // the wheels are not in one plane
    if (kind == 2) {
        // The pin starts off the hole center, where the axes of marker 2 are defined.
        f1 = ChFramed(q0.Rotate({0.92, 0.21, 0.05}), q0);
        f2 = ChFramed(q0.Rotate({0.9, 0.2, 0.05}), q0);
    }
    if (kind == 3) {
        f1 = ChFramed(q0.Rotate({0.4, 0.2, 0.05}), q0);
        f2 = ChFramed(q0.Rotate({0.5, 0.1, 0.0}), q0 * QuatFromAngleZ(0.2));
    }
    auto pose = [&](int k, bool update) {
        double t = 0.1 * k, a1 = 8 * std::sin(0.15 * k), ratio = kind == 0 ? s[0] / s[1] : kind == 1 ? s[0] : 0.3;
        if (kind == 1) ratio = s[3] ? ratio : -ratio;
        double a2 = ratio * a1 + (kind == 1 && c != 7 ? 0.03 * k : 0.11 * k);
        double w1 = 12 * std::cos(0.15 * k), w2 = ratio * w1 + 1.1;
        ChVector3d c1(0.01 * k, 0.2 - 0.02 * k, 0), c2(1.1, 0.3 + 0.01 * k, 0);
        if (bevel) c2 = ChVector3d(0.9 + 0.005 * k, 0.1, -0.7);
        ChQuaterniond tilt = QUNIT;
        if (kind == 2) {
            c2 = ChVector3d(0.9, 0.2, 0);
            c1 = c2 + ChVector3d(std::cos(0.4 * k), std::sin(0.4 * k), 0.1) * (0.03 + 0.003 * k);
            tilt = QuatFromAngleX(0.02 * k);
        }
        b1->SetPos(q0.Rotate(c1));
        b1->SetRot(q0 * tilt * QuatFromAngleZ(a1));
        b2->SetPos(q0.Rotate(c2));
        b2->SetRot(bevel ? q0 * QuatFromAngleY(-1.2) * QuatFromAngleZ(a2) * QuatFromAngleY(1.2) : q0 * QuatFromAngleZ(a2));
        b1->SetPosDt(q0.Rotate(ChVector3d(0.1 + (kind == 3 ? std::cos(0.7 * k) : 0), -0.2, 0.03)));
        b2->SetPosDt(q0.Rotate(ChVector3d(-0.05, 0.1, 0.02)));
        b1->SetAngVelLocal({0.1, -0.05, w1});
        b2->SetAngVelLocal({-0.02, 0.04, w2});
        b1->SetPosDt2(q0.Rotate(ChVector3d(0.3, 0.1, -0.2)));
        b2->SetPosDt2(q0.Rotate(ChVector3d(-0.1, 0.2, 0.05)));
        b1->SetAngAccLocal({0.2, 0.1, -1.8 * std::sin(0.15 * k)});
        b2->SetAngAccLocal({0.1, -0.3, 0.7});
        if (update) {
            b1->Update(t, UpdateFlags::UPDATE_ALL);
            b2->Update(t, UpdateFlags::UPDATE_ALL);
        }
        return t;
    };
    pose(0, true);

    std::shared_ptr<ChLinkLock> link;
    std::shared_ptr<ChLinkLockPulley> pulley;
    std::shared_ptr<ChLinkLockGear> gear;
    std::shared_ptr<ChLinkLockClearance> clear;
    std::shared_ptr<ChLinkLockBrake> brake;
    if (kind == 0) {
        link = pulley = c == 2 ? chrono_types::make_shared<HeldPulley>() : chrono_types::make_shared<ChLinkLockPulley>();
        pulley->SetRadius1(s[0]);
        pulley->SetRadius2(s[1]);
        pulley->SetPhase(s[2]);
        pulley->SetEnforcePhase(s[3] == 1);
        pulley->SetFrameShaft1(f1);
        pulley->SetFrameShaft2(f2);
        pulley->Initialize(b1, b2, ChFramed());
        if (s[4] == 1) {
            pulley->LimitY().SetActive(true);
            pulley->LimitY().SetMax(0.4);
            pulley->LimitY().SetMin(-0.3);
        }
    } else if (kind == 1) {
        link = gear = chrono_types::make_shared<ChLinkLockGear>();
        if (c == 7) gear->SetTransmissionRatio(30, 20); else gear->SetTransmissionRatio(s[0]);
        gear->SetPressureAngle(s[1]);
        gear->SetPitchAngle(s[2]);
        gear->SetEpicyclic(s[3] == 1);
        gear->SetEnforcePhase(s[4] != 0);
        gear->SetPhase(s[5]);
        if (s[4] == 2) gear->SetPhaseAutomatically();
        if (s[6] == 1) gear->SetTeethCompliant(true, s[7], 30);
        if (s[6] == 2) { gear->SetTeethDamping(30); gear->SetTeethStiffnessTangential(s[7]); }
        gear->SetFrameShaft1(f1);
        gear->SetFrameShaft2(f2);
        gear->Initialize(b1, b2, ChFramed());
    } else if (kind == 2) {
        link = clear = chrono_types::make_shared<ChLinkLockClearance>();
        clear->SetClearance(s[0]);
        clear->SetFriction(s[1]);
        clear->SetRestitution(s[2]);
        clear->SetDiameter(s[3]);
        if (s[4] == 1) clear->BuildLink(true, false, false, false, true, true, false);
        clear->Initialize(b1, b2, false, f1, f2);
    } else {
        link = brake = chrono_types::make_shared<ChLinkLockBrake>();
        brake->SetBrakeTorque(s[0]);
        brake->SetStickingCoeff(s[1]);
        brake->SetBrakeMode(s[2] == 1 ? ChLinkLockBrake::Mode::TRANSLATEX : ChLinkLockBrake::Mode::ROTATION);
        if (s[3] != 0) {
            auto& f = s[2] == 1 ? brake->ForceX() : brake->ForceRz();
            f.SetActive(true);
            f.SetSpringCoefficient(s[3]);
        }
        brake->Initialize(b1, b2, false, f1, f2);
    }
    sys.AddLink(link);
    sys.Setup();
    b1->Variables().SetOffset(0);
    b2->Variables().SetOffset(6);
    std::cout << "0," << c << ',' << kind << ',' << (c == 2);
    for (double v : s) put(v);
    put(f1);
    put(f2);
    std::cout << '\n';

    for (int k = 0; k < 20; k++) {
        double t = pose(k, true);
        bool visual = k % 4 != 3, off = kind == 3 && s[4] == 1 && k >= 12 && k < 16;
        if (kind == 3 && s[4] == 1 && (k == 12 || k == 16)) brake->SetDisabled(off);
        link->Update(t, visual ? UpdateFlags::UPDATE_ALL : (UpdateFlags::UPDATE_ALL & ~UpdateFlags::VISUAL_ASSETS));
        ChSystemDescriptor descriptor;
        link->InjectConstraints(descriptor);
        link->LoadConstraintJacobians();
        int m = link->GetNumConstraints(), n = link->GetNumConstraintsBilateral();
        ChVectorDynamic<> L(m), Qc(m), F(12), R(12);
        for (int j = 0; j < m; j++) L(j) = 20 * (j + 0.5) * (k % 3 == 0 ? -1 : 1);
        Qc.setZero();
        F.setZero();
        R.setZero();
        link->IntLoadResidual_F(0, F, 1.5);
        link->IntLoadResidual_CqL(0, R, L, 0.5);
        link->IntLoadConstraint_C(0, Qc, 2, 1, false, 0);
        link->IntStateScatterReactions(0, L);
        std::cout << "1," << c << ',' << k << ',' << t << ',' << visual << ',' << off;
        put(*b1);
        put(*b2);
        put(m);
        put(link->relM.pos);
        put(link->relM_dt.pos);
        put(n ? link->C(0) : 0);
        put(n ? link->C_dt(0) : 0);
        for (int j = 0; j < 6; j++) put(n ? link->Cqw1(0, j) : 0);
        for (int j = 0; j < 6; j++) put(n ? link->Cqw2(0, j) : 0);
        put(link->C_force);
        put(link->C_torque);
        put(link->marker1->GetPos()); put(link->marker1->GetRot());
        put(link->marker2->GetPos()); put(link->marker2->GetRot());
        auto lock = std::dynamic_pointer_cast<ChLinkLockLock>(link);
        put(lock ? lock->deltaC.pos : VNULL);
        put(lock ? lock->deltaC_dtdt.pos.x() : 0);
        for (int j = 0; j < 12; j++) put(F(j));
        for (int j = 0; j < 12; j++) put(R(j));
        put(m ? Qc(0) : 0);
        put(link->react_force);
        put(link->react_torque);
        if (pulley) {
            put(pulley->GetTransmissionRatio());
            put(pulley->GetShaftsDistance());
            put(pulley->GetBeltUpPos1()); put(pulley->GetBeltUpPos2());
            put(pulley->GetBeltBottomPos1()); put(pulley->GetBeltBottomPos2());
            put(pulley->GetDirShaft1()); put(pulley->GetDirShaft2());
            put(pulley->GetPosShaft1()); put(pulley->GetPosShaft2());
            put_state(*pulley);
        }
        if (gear) {
            put(gear->GetTransmissionRatio());
            put(gear->GetContactForce());
            gear->LoadKRMMatrices(0.7, 0.3, 0);
            put(gear->GetMask().GetConstraint(0).GetComplianceTerm());
            put(gear->GetTeethStiffness());
            put(gear->GetTeethDamping());
            put(gear->GetDirShaft1()); put(gear->GetDirShaft2());
            put(gear->GetPosShaft1()); put(gear->GetPosShaft2());
            put_state(*gear);
        }
        if (clear) {
            put(clear->GetEccentricity());
            put(clear->GetAxisAngularLocation());
            put(clear->GetRotationAngle());
            put(clear->GetContactPosAbs());
            put(clear->GetContactNormalAbs());
            put(clear->GetContactForceAbs());
            put(clear->GetContactForceNormal());
            put(clear->GetContactForceTangential());
            put(clear->GetContactSpeedTangential());
        }
        if (brake) {
            put(brake->last_dir);
            put(brake->must_stick);
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int c = 0; c < 13; c++) run(c);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
