#!/usr/bin/env bash
# bash link-lock.sh BUILD OUT
# ChLinkLock, ChLinkMarkers and ChLinkLockLock evaluated by ChLinkLock::Update on two moving bodies:
# every lock type, the motion functions of ChLinkLockLock, the force and limit terms of each degree of
# freedom, Lock(), SetDisabled and ChangeType. Headerless cpp.csv with these row kinds:
# Kind 0: 0, case, constraints, bilateral, unilateral, relM (7), relM_dt (7), relM_dtdt (7), angle,
#   axis (3), angle-axis (3), relative angular speed (3), acceleration (3), distance, distance rate,
#   accumulated force (3), torque (3), marker 2 in body 2 (position 3, rotation 4).
# Kind 1, one row for each active row of the mask: 1, case, row, C, C_dt, C_dtdt, Ct, Qc, Cq1 (7),
#   Cq2 (7), Cqw1 (6), Cqw2 (6).
# Kind 2, one row for each constraint: 2, case, row, multiplier, IntLoadConstraint_C with c = 2
#   unclamped, with c = 30 clamped at 0.1, IntLoadConstraint_Ct with c = 3 (0 for a limit row).
# Kind 3: 3, case, GetReaction2 force (3) and torque (3) after IntStateScatterReactions, then
#   IntLoadResidual_CqL with c = 0.5 (body 1: 6, body 2: 6), then IntLoadResidual_F with c = 1.5 (12).
# Kind 4 (ChLinkLockLock only): 4, case, relC (7), relC_dt (7), relC_dtdt (7).
# Kind 5, one row for each subclass with Lock(): 5, type, lock, the seven active rows, marker 2 in body 2 (7).
# Cases 23 to 26 hold the eight limits below the lower bound, in the lower cushion, in the upper cushion and
# above the upper bound. Cases 27 and 28 lock E0 too, without and with the six limits that have rows. Case 29 is
# a FREE joint with limits. Cases 30 to 33 set the angle set of the motion functions in place of
# SetRotationRepresentation, which throws. Cases 34 and 35 have markers at one pose, moving and at rest.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-lock.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <vector>
#define protected public
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#undef protected
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionSineStep.h"

using namespace chrono;

static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
static void put(const ChCoordsysd& c) { put(c.pos); put(c.rot); }

static void state(ChBody& b, ChVector3d p, ChQuaterniond q, ChVector3d v, ChVector3d w, ChVector3d a, ChVector3d al) {
    b.SetPos(p);
    b.SetRot(q);
    b.SetPosDt(v);
    b.SetAngVelLocal(w);
    b.SetPosDt2(a);
    b.SetAngAccLocal(al);
}

static std::shared_ptr<ChLinkLock> make(int type) {
    switch (type) {
        case 0: return chrono_types::make_shared<ChLinkLockLock>();
        case 1: return chrono_types::make_shared<ChLinkLockSpherical>();
        case 2: return chrono_types::make_shared<ChLinkLockPointPlane>();
        case 3: return chrono_types::make_shared<ChLinkLockPointLine>();
        case 4: return chrono_types::make_shared<ChLinkLockCylindrical>();
        case 5: return chrono_types::make_shared<ChLinkLockPrismatic>();
        case 6: return chrono_types::make_shared<ChLinkLockPlanar>();
        case 7: return chrono_types::make_shared<ChLinkLockOldham>();
        case 8: return chrono_types::make_shared<ChLinkLockRevolute>();
        case 9: return chrono_types::make_shared<ChLinkLockFree>();
        case 10: return chrono_types::make_shared<ChLinkLockAlign>();
        case 11: return chrono_types::make_shared<ChLinkLockParallel>();
        case 12: return chrono_types::make_shared<ChLinkLockPerpend>();
        default: return chrono_types::make_shared<ChLinkLockRevolutePrismatic>();
    }
}

// Activate the eight limits, each placed around the present relative coordinate: side 0 below the lower bound,
// 1 in the lower cushion, 2 in the upper cushion, 3 above the upper bound.
static void place_limits(ChLinkLock& link, int side) {
    const double low[4] = {0.05, -0.04, -0.3, -0.35}, high[4] = {0.35, 0.3, 0.04, -0.05};
    ChVector3d p = link.relM.pos, r = link.relRotaxis;
    ChLinkLimit* limits[7] = {&link.LimitX(),  &link.LimitY(),  &link.LimitZ(), &link.LimitRx(),
                              &link.LimitRy(), &link.LimitRz(), &link.LimitD()};
    double at[7] = {p.x(), p.y(), p.z(), r.x(), r.y(), r.z(), link.dist};
    for (int i = 0; i < 7; i++) {
        auto& l = *limits[i];
        l.SetActive(true);
        l.SetPenalty(i == 0 || i == 4 || i == 6);
        l.SetMax(at[i] + high[side]);
        l.SetMin(at[i] + low[side]);
        l.SetMaxCushion(0.1);
        l.SetMinCushion(0.1);
        l.SetSpringCoefficientMax(1000 + 100 * i);
        l.SetSpringCoefficientMin(900 + 100 * i);
        l.SetDampingCoefficientMax(i == 5 ? 500 : 5 + i);
        l.SetDampingCoefficientMin(i == 5 ? 500 : 4 + i);
    }
    link.LimitX().SetSpringModulationMax(chrono_types::make_shared<ChFunctionRamp>(0.5, 1));
    link.LimitX().SetSpringModulationMin(chrono_types::make_shared<ChFunctionRamp>(0.4, 1));
    link.LimitY().SetDamperModulationMax(chrono_types::make_shared<ChFunctionRamp>(0.3, 1));
    link.LimitY().SetDamperModulationMin(chrono_types::make_shared<ChFunctionRamp>(0.2, 1));
    auto& rp = link.LimitRp();
    ChVector3d arm = VaxisXfromQuat(link.relM.rot);
    const double polar[4] = {0.5, 0.05, 0.04, -0.05};
    rp.SetActive(true);
    rp.SetMax(3);
    rp.SetMaxCushion(0.1);
    rp.SetDampingCoefficientMax(7);
    rp.SetPolarAngleModulationMax(
        chrono_types::make_shared<ChFunctionRamp>(VangleYZplaneNorm(arm) + polar[side] - 0.1 * VangleRX(arm), 0.1));
}

// Case c: type, then the edits of the case (see the Rust replay for the same table).
static void run(int c) {
    ChSystemNSC sys;
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    bool rest = c == 21 || c == 35;
    if (c == 34) {
        state(*b1, {0.5, 0, 0}, QUNIT, {0.4, -0.1, 0.25}, {0.3, -0.5, 0.8}, {0.2, 0.1, -0.3}, {-0.4, 0.6, 0.2});
        state(*b2, {0.5, 0, 0}, QUNIT, {-0.2, 0.3, 0.1}, {-0.6, 0.2, 0.4}, {0.05, -0.2, 0.15}, {0.3, -0.1, 0.5});
    } else if (rest) {
        state(*b1, {0.5, 0, 0}, QUNIT, VNULL, VNULL, VNULL, VNULL);
        state(*b2, {0.5, 0, 0}, QUNIT, VNULL, VNULL, VNULL, VNULL);
    } else {
        state(*b1, {0.3, -0.2, 0.5}, QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()), {0.4, -0.1, 0.25},
              {0.3, -0.5, 0.8}, {0.2, 0.1, -0.3}, {-0.4, 0.6, 0.2});
        state(*b2, {1.1, 0.4, -0.3}, QuatFromAngleAxis(1.1, ChVector3d(-2, 1, 0.5).GetNormalized()), {-0.2, 0.3, 0.1},
              {-0.6, 0.2, 0.4}, {0.05, -0.2, 0.15}, {0.3, -0.1, 0.5});
    }
    int type = c < 14 ? c : (c == 16 || c == 18 || c == 19 || c == 20) ? 8 : (c == 22 || c == 34 || c == 35) ? 1 : (c >= 23 && c <= 26) ? 2 : c == 29 ? 9 : 0;
    auto link = make(type);
    ChFrame<> f1({0.7, 0.1, 0.2}, QuatFromAngleAxis(0.4, ChVector3d(0, 0.6, 0.8)));
    ChFrame<> f2({0.75, 0.05, 0.1}, QuatFromAngleAxis(-0.3, ChVector3d(0.8, 0, 0.6)));
    if (rest || c == 34)
        f1 = f2 = ChFrame<>({0.5, 0, 0}, QUNIT);
    link->Initialize(b1, b2, false, f1, f2);
    sys.AddLink(link);
    sys.Setup();
    // The offsets of the body variables in the residual vectors of the replay: body 1 first.
    b1->Variables().SetOffset(0);
    b2->Variables().SetOffset(6);
    double t = 0.37;
    auto lock = std::dynamic_pointer_cast<ChLinkLockLock>(link);
    if (c == 14 || c == 17) {
        lock->SetMotionX(chrono_types::make_shared<ChFunctionRamp>(0.1, 0.5));
        lock->SetMotionY(chrono_types::make_shared<ChFunctionSine>(0.2, 1.5, 0.3));
        lock->SetMotionZ(chrono_types::make_shared<ChFunctionSineStep>(ChVector2d(0.1, -0.05), ChVector2d(0.6, 0.15)));
        lock->SetMotionAng1(chrono_types::make_shared<ChFunctionSine>(0.6, 0.8, 0.2));
        lock->SetMotionAxis(ChVector3d(0.48, 0.6, 0.64));
    }
    if (c == 15) {
        auto set = [](ChLinkForce& f, double k, double r, double a) {
            f.SetActive(true);
            f.SetSpringCoefficient(k);
            f.SetDampingCoefficient(r);
            f.SetActuatorForceTorque(a);
        };
        set(link->ForceX(), 100, 3, 0.5);
        set(link->ForceY(), 200, 4, -0.25);
        set(link->ForceZ(), 300, 5, 0.75);
        set(link->ForceRx(), 10, 0.3, 0.05);
        set(link->ForceRy(), 20, 0.4, -0.02);
        set(link->ForceRz(), 30, 0.5, 0.01);
        set(link->ForceD(), 50, 2, 0.1);
        set(link->ForceRp(), 15, 0.6, 0.03);
        link->d_restlength = 0.2;
    }
    if (c == 16 || c == 17) {
        auto& z = link->LimitZ();
        z.SetActive(true);
        z.SetMin(-0.4);
        z.SetMax(-0.05);
        z.SetMaxCushion(0.1);
        auto& x = link->LimitX();
        x.SetActive(true);
        x.SetMin(-0.3);
        x.SetMax(0.6);
        x.SetMinCushion(0.2);
        x.SetMaxCushion(0.5);
        auto& rz = link->LimitRz();
        rz.SetActive(true);
        rz.SetMin(-0.2);
        rz.SetMax(0.3);
        rz.constr_upper.SetActive(false);
        auto& ry = link->LimitRy();
        ry.SetActive(true);
        ry.SetMin(-1.5);
        ry.SetMax(1.0);
        ry.SetMinCushion(0.4);
        auto& d = link->LimitD();
        d.SetActive(true);
        d.SetPenalty(true);
        d.SetMin(0.1);
        d.SetMax(0.12);
        d.SetMaxCushion(0.05);
        auto& rp = link->LimitRp();
        rp.SetActive(true);
        rp.SetMaxCushion(0.3);
        rp.SetPolarAngleModulationMax(chrono_types::make_shared<ChFunctionConst>(0.4));
    }
    if (c == 17) {
        // The limits stop the motion functions: the imposed coordinates of t = 0.1 stay.
        link->limit_Z->SetActive(false);
        link->limit_X->SetActive(false);
        link->limit_Rz->SetActive(false);
        link->limit_Ry->SetActive(false);
        b1->Update(0.1, UpdateFlags::UPDATE_ALL);
        b2->Update(0.1, UpdateFlags::UPDATE_ALL);
        link->Update(0.1, UpdateFlags::UPDATE_ALL);
        link->limit_Z->SetActive(true);
    }
    if (c == 18)
        std::dynamic_pointer_cast<ChLinkLockRevolute>(link)->Lock(true);
    if (c == 22)
        std::dynamic_pointer_cast<ChLinkLockSpherical>(link)->Lock(true);
    if (c == 18 || c == 22) {
        // Locked at this pose, evaluated after body 2 moved: the markers no longer coincide.
        b1->Update(t, UpdateFlags::UPDATE_ALL);
        b2->SetPos(b2->GetPos() + ChVector3d(0.05, -0.02, 0.03));
        b2->SetRot(QuatFromAngleAxis(0.1, ChVector3d(0, 0, 1)) * b2->GetRot());
        b2->SetPosDt(ChVector3d(-0.2, 0.3, 0.1));
        b2->SetAngVelLocal(ChVector3d(-0.6, 0.2, 0.4));
        b2->SetPosDt2(ChVector3d(0.05, -0.2, 0.15));
        b2->SetAngAccLocal(ChVector3d(0.3, -0.1, 0.5));
    }
    if (c == 19)
        link->SetDisabled(true);
    if (c == 20) {
        link->LimitX().SetActive(true);
        link->ChangeType(ChLinkLock::Type::PRISMATIC);
    }
    b1->Update(t, UpdateFlags::UPDATE_ALL);
    b2->Update(t, UpdateFlags::UPDATE_ALL);
    if (c >= 30 && c <= 33) {
        lock->SetMotionAng1(chrono_types::make_shared<ChFunctionSine>(0.6, 0.8, 0.2));
        lock->SetMotionAng2(chrono_types::make_shared<ChFunctionRamp>(0.1, 0.5));
        lock->SetMotionAng3(chrono_types::make_shared<ChFunctionSineStep>(ChVector2d(0.1, -0.05), ChVector2d(0.6, 0.15)));
        lock->angleset = c == 30   ? RotRepresentation::EULER_ANGLES_ZXZ
                         : c == 31 ? RotRepresentation::CARDAN_ANGLES_ZXY
                         : c == 32 ? RotRepresentation::CARDAN_ANGLES_ZYX
                                   : RotRepresentation::CARDAN_ANGLES_XYZ;
    }
    if (c == 27 || c == 28)
        link->BuildLink(true, true, true, true, true, true, true);
    if (c >= 23 && c <= 29 && c != 27) {
        link->Update(t, UpdateFlags::UPDATE_ALL);
        place_limits(*link, c <= 26 ? c - 23 : 1);
    }
    if (c == 34 || c == 35) {
        for (auto f : {&link->ForceD(), &link->ForceRp()}) {
            f->SetActive(true);
            f->SetSpringCoefficient(50);
            f->SetDampingCoefficient(2);
            f->SetActuatorForceTorque(0.1);
        }
        for (auto l : {&link->LimitD(), &link->LimitRp()}) {
            l->SetActive(true);
            l->SetMax(0.05);
            l->SetMin(-0.1);
            l->SetMaxCushion(0.08);
        }
        link->LimitRp().SetPolarAngleModulationMax(chrono_types::make_shared<ChFunctionConst>(0.05));
    }
    link->Update(t, UpdateFlags::UPDATE_ALL);
    ChSystemDescriptor descriptor;
    if (c == 29)
        link->InjectConstraints(descriptor);  // binds the limit rows to the bodies, as a system does
    link->LoadConstraintJacobians();

    std::cout << "0," << c << ',' << link->GetNumConstraints() << ',' << link->GetNumConstraintsBilateral() << ','
              << link->GetNumConstraintsUnilateral();
    put(link->relM);
    put(link->relM_dt);
    put(link->relM_dtdt);
    std::cout << ',' << link->relAngle;
    put(link->relAxis);
    put(link->relRotaxis);
    put(link->relWvel);
    put(link->relWacc);
    std::cout << ',' << link->dist << ',' << link->dist_dt;
    put(link->C_force);
    put(link->C_torque);
    put(link->marker2->GetCoordsys());
    std::cout << '\n';
    int n = link->GetNumConstraintsBilateral();
    for (int k = 0; k < n; k++) {
        std::cout << "1," << c << ',' << k << ',' << link->C(k) << ',' << link->C_dt(k) << ',' << link->C_dtdt(k) << ','
                  << link->Ct(k) << ',' << link->Q_c(k);
        for (int j = 0; j < 7; j++) std::cout << ',' << link->Cq1(k, j);
        for (int j = 0; j < 7; j++) std::cout << ',' << link->Cq2(k, j);
        for (int j = 0; j < 6; j++) std::cout << ',' << link->Cqw1(k, j);
        for (int j = 0; j < 6; j++) std::cout << ',' << link->Cqw2(k, j);
        std::cout << '\n';
    }
    int m = link->GetNumConstraints();
    ChVectorDynamic<> L(m), Q1(m), Q2(m), Q3(m);
    for (int j = 0; j < m; j++) L(j) = 0.3 + 0.7 * j - 0.15 * j * j;
    Q1.setZero();
    Q2.setZero();
    Q3.setZero();
    link->IntLoadConstraint_C(0, Q1, 2, 1, false, 0);
    link->IntLoadConstraint_C(0, Q2, 30, 1, true, 0.1);
    link->IntLoadConstraint_Ct(0, Q3, 3, 1);
    for (int j = 0; j < m; j++)
        std::cout << "2," << c << ',' << j << ',' << L(j) << ',' << Q1(j) << ',' << Q2(j) << ',' << Q3(j) << '\n';
    link->IntStateScatterReactions(0, L);
    ChVectorDynamic<> R(12), F(12);
    R.setZero();
    F.setZero();
    link->IntLoadResidual_CqL(0, R, L, 0.5);
    link->IntLoadResidual_F(0, F, 1.5);
    std::cout << "3," << c;
    put(link->react_force);
    put(link->react_torque);
    for (int j = 0; j < 12; j++) std::cout << ',' << R(j);
    for (int j = 0; j < 12; j++) std::cout << ',' << F(j);
    std::cout << '\n';
    if (lock) {
        std::cout << "4," << c;
        put(lock->GetRelCoordsysViolation());
        put(lock->GetRelCoordsysViolationDt());
        put(lock->GetRelCoordsysViolationDt2());
        std::cout << '\n';
    }
}

template <class T>
static void lock_rows(int type) {
    for (int lock = 0; lock < 2; lock++) {
        ChSystemNSC sys;
        auto b1 = chrono_types::make_shared<ChBody>();
        auto b2 = chrono_types::make_shared<ChBody>();
        sys.AddBody(b1);
        sys.AddBody(b2);
        state(*b1, {0.3, -0.2, 0.5}, QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()), VNULL, VNULL, VNULL, VNULL);
        state(*b2, {1.1, 0.4, -0.3}, QuatFromAngleAxis(1.1, ChVector3d(-2, 1, 0.5).GetNormalized()), VNULL, VNULL, VNULL, VNULL);
        auto link = chrono_types::make_shared<T>();
        link->Initialize(b1, b2, false, ChFrame<>({0.7, 0.1, 0.2}, QuatFromAngleAxis(0.4, ChVector3d(0, 0.6, 0.8))),
                         ChFrame<>({0.75, 0.05, 0.1}, QuatFromAngleAxis(-0.3, ChVector3d(0.8, 0, 0.6))));
        sys.AddLink(link);
        sys.Setup();
        link->Lock(lock == 1);
        std::cout << "5," << type << ',' << lock;
        for (int i = 0; i < 7; i++) std::cout << ',' << link->GetMask().GetConstraint(i).IsActive();
        put(link->marker2->GetCoordsys());
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int c = 0; c <= 35; c++) run(c);
    lock_rows<ChLinkLockSpherical>(1);
    lock_rows<ChLinkLockPointPlane>(2);
    lock_rows<ChLinkLockPointLine>(3);
    lock_rows<ChLinkLockCylindrical>(4);
    lock_rows<ChLinkLockPrismatic>(5);
    lock_rows<ChLinkLockPlanar>(6);
    lock_rows<ChLinkLockOldham>(7);
    lock_rows<ChLinkLockRevolute>(8);
    lock_rows<ChLinkLockFree>(9);
    lock_rows<ChLinkLockAlign>(10);
    lock_rows<ChLinkLockParallel>(11);
    lock_rows<ChLinkLockPerpend>(12);
    lock_rows<ChLinkLockRevolutePrismatic>(13);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
