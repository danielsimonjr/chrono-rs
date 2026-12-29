#!/usr/bin/env bash
# bash link-mate.sh BUILD OUT
# ChLinkMateGeneric, ChLinkMateRevolute and ChLinkMotionImposed, each evaluated by its Update between two moving bodies.
# Headerless cpp.csv with these row kinds:
# Kind 0: 0, case, class (0 generic, 1 revolute, 2 imposed motion), the constrained coordinates (6), form of Initialize (0 one world frame,
#   1 frames on the bodies, 2 frames in world axes, 3 points and directions on the bodies, 4 in world axes; the points are the origins and
#   the directions twice the Z axes of the frames), SetFlipped(true) (0 never, 1 before Initialize, 2 after it),
#   frame 1 and frame 2 (7 each), then the angle sequence (0 ZXZ, 1 ZXY, 2 ZYX, 3 XYZ) and the laws of the position
#   and of the angles (6 times: 0 constant, 1 ramp, 2 sine, then 4 parameters).
# Kind 1: 1, case, time, 1 when disabled, position and rotation of body 1 and body 2 (7 each), then the results:
#   GetNumConstraints, GetFrame1Rel, GetFrame2Rel, GetFrame1Abs, GetFrame2Abs, GetVisualModelFrame and GetFrameM2 (7
#   each, the last at the identity for a mate), GetReaction1 and GetReaction2 after IntStateScatterReactions of 20 (j + 0.5),
#   negated at every third step (6 each), then for each active row: GetConstraintViolation, IntLoadConstraint_C with c = 2, the
#   same clamped at 0.1, IntLoadConstraint_Ct with c = 2 and the Jacobian from IntLoadResidual_CqL (12), then unless
#   disabled the matrix of LoadKRMMatrices with Kfactor 1.5 (12 rows of 12).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-mate.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#define protected public
#define private public
#include "chrono/physics/ChLinkMotionImposed.h"
#undef private
#include "chrono/physics/ChBody.h"
#include "chrono/functions/ChFunctionPositionXYZFunctions.h"
#include "chrono/functions/ChFunctionRotationABCFunctions.h"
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

struct Case { int cls; bool c[6]; int form, flip, sequence; Law laws[6]; };

static void run(int n, const Case& s) {
    ChSystemNSC sys;
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    auto pose = [&](int k) {
        b1->SetPos({0.2 + 0.05 * k, -0.3, 0.1 * k});
        b1->SetRot(QuatFromAngleAxis(0.5 + 0.4 * k, ChVector3d(1, 2, -1).GetNormalized()));
        b2->SetPos({0.9, 0.4 - 0.1 * k, 0.3});
        b2->SetRot(QuatFromAngleAxis(-0.8 + 0.3 * k, ChVector3d(-1, 1, 2).GetNormalized()));
        b1->Update(0, UpdateFlags::UPDATE_ALL);
        b2->Update(0, UpdateFlags::UPDATE_ALL);
    };
    pose(0);
    ChFramed f1({0.3, 0.1, -0.2}, QuatFromAngleAxis(0.9, ChVector3d(2, -1, 1).GetNormalized()));
    ChFramed f2({-0.2, 0.25, 0.15}, QuatFromAngleAxis(1.1, ChVector3d(1, 1, 3).GetNormalized()));
    std::shared_ptr<ChLinkMateGeneric> link;
    std::shared_ptr<ChLinkMateRevolute> hinge;
    std::shared_ptr<ChLinkMotionImposed> imposed;
    if (s.cls == 0) {
        link = chrono_types::make_shared<ChLinkMateGeneric>(s.c[0], s.c[1], s.c[2], s.c[3], s.c[4], s.c[5]);
    } else if (s.cls == 1) {
        link = hinge = chrono_types::make_shared<ChLinkMateRevolute>();
    } else {
        link = imposed = chrono_types::make_shared<ChLinkMotionImposed>();
        const RotRepresentation sequences[4] = {RotRepresentation::EULER_ANGLES_ZXZ, RotRepresentation::CARDAN_ANGLES_ZXY,
                                                RotRepresentation::CARDAN_ANGLES_ZYX, RotRepresentation::CARDAN_ANGLES_XYZ};
        auto pos = chrono_types::make_shared<ChFunctionPositionXYZFunctions>();
        pos->SetFunctionX(function(s.laws[0]));
        pos->SetFunctionY(function(s.laws[1]));
        pos->SetFunctionZ(function(s.laws[2]));
        auto rot = chrono_types::make_shared<ChFunctionRotationABCFunctions>();
        rot->SetRotationRepresentation(sequences[s.sequence]);
        rot->SetFunctionAngleA(function(s.laws[3]));
        rot->SetFunctionAngleB(function(s.laws[4]));
        rot->SetFunctionAngleC(function(s.laws[5]));
        imposed->SetPositionFunction(pos);
        imposed->SetRotationFunction(rot);
        if (imposed->GetPositionFunction() != pos || imposed->GetRotationFunction() != rot) throw std::runtime_error("laws");
    }
    if (s.flip == 1) hinge->SetFlipped(true);
    ChVector3d d1 = f1.GetRotMat().GetAxisZ() * 2, d2 = f2.GetRotMat().GetAxisZ() * 2;
    if (s.form == 0) link->Initialize(b1, b2, f1);
    else if (s.form < 3) link->Initialize(b1, b2, s.form == 1, f1, f2);
    else link->Initialize(b1, b2, s.form == 3, f1.GetPos(), f2.GetPos(), d1, d2);
    if (s.flip == 2) hinge->SetFlipped(true);
    if (hinge && hinge->IsFlipped() != (s.flip != 0)) throw std::runtime_error("flipped");
    link->SetUseTangentStiffness(true);
    sys.AddLink(link);
    sys.Setup();
    b1->Variables().SetOffset(0);
    b2->Variables().SetOffset(6);
    std::cout << "0," << n << ',' << s.cls;
    for (bool c : s.c) put(c);
    put(s.form);
    put(s.flip);
    put(f1);
    put(f2);
    put(s.sequence);
    for (auto& l : s.laws) {
        put(l.kind);
        for (double p : l.p) put(p);
    }
    std::cout << '\n';
    for (int k = 0; k < 8; k++) {
        pose(k);
        bool off = k == 7;
        double time = 0.13 * k;
        link->SetDisabled(off);
        link->Update(time, UpdateFlags::UPDATE_ALL);
        int m = link->GetNumConstraints();
        ChVectorDynamic<> L(m), G(m), C(m), D(m), T(m);
        G.setZero();
        C.setZero();
        D.setZero();
        T.setZero();
        for (int j = 0; j < m; j++) L(j) = 20 * (j + 0.5) * (k % 3 == 0 ? -1 : 1);
        link->IntStateScatterReactions(0, L);
        link->IntStateGatherReactions(0, G);
        if (G != L) throw std::runtime_error("multipliers");
        link->IntLoadConstraint_C(0, C, 2, 0, false, 0);
        link->IntLoadConstraint_C(0, D, 2, 0, true, 0.1);
        if (!off) link->IntLoadConstraint_Ct(0, T, 2, 0);
        std::cout << "1," << n;
        put(time);
        put(off);
        put(b1->GetPos()); put(b1->GetRot());
        put(b2->GetPos()); put(b2->GetRot());
        put(m);
        put(link->GetFrame1Rel());
        put(link->GetFrame2Rel());
        put(link->GetFrame1Abs());
        put(link->GetFrame2Abs());
        put(link->GetVisualModelFrame());
        put(imposed ? imposed->GetFrameM2() : ChFrame<>());
        put(link->GetReaction1());
        put(link->GetReaction2());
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
    const Law o = {0, {0, 0, 0, 0}};
    const Case cases[] = {
        {0, {1, 1, 1, 1, 1, 1}, 0, 0, 3, {o, o, o, o, o, o}},
        {0, {1, 0, 1, 0, 1, 0}, 1, 0, 3, {o, o, o, o, o, o}},
        {0, {0, 1, 0, 1, 0, 1}, 4, 0, 3, {o, o, o, o, o, o}},
        {1, {1, 1, 1, 1, 1, 0}, 0, 0, 3, {o, o, o, o, o, o}},
        {1, {1, 1, 1, 1, 1, 0}, 2, 2, 3, {o, o, o, o, o, o}},
        {1, {1, 1, 1, 1, 1, 0}, 3, 1, 3, {o, o, o, o, o, o}},
        {1, {1, 1, 1, 1, 1, 0}, 4, 1, 3, {o, o, o, o, o, o}},
        {1, {1, 1, 1, 1, 1, 0}, 3, 0, 3, {o, o, o, o, o, o}},
        {2, {1, 1, 1, 1, 1, 1}, 0, 0, 3,
         {{1, {0.05, 0.5}}, {2, {0.1, 1.5, 0.2, 0.05}}, {0, {0.05}}, {1, {0.1, 0.4}}, {2, {0.1, 0.8, 0, 0.2}}, {0, {-0.3}}}},
        {2, {1, 1, 1, 1, 1, 1}, 1, 0, 0,
         {{0, {0.02}}, {1, {-0.1, 0.3}}, {2, {0.05, 2, 0, 0}}, {1, {0.3, 0.2}}, {0, {0.5}}, {1, {0, 0.3}}}},
        {2, {1, 1, 1, 1, 1, 1}, 2, 0, 1,
         {{2, {0.2, 1, 0.3, 0.1}}, {0, {-0.2}}, {1, {0.1, 0.2}}, {2, {0.3, 0.7, 0, 0.1}}, {1, {0.1, 0.2}}, {2, {0.2, 1.2, 0.4, 0}}}},
        {2, {1, 1, 1, 1, 1, 1}, 3, 0, 2,
         {{1, {0.1, -0.2}}, {1, {0.2, 0.1}}, {1, {0.3, 0.4}}, {1, {0.1, -0.5}}, {1, {0.2, 0.6}}, {1, {0.3, 0.7}}}},
    };
    int n = 0;
    for (auto& c : cases) run(n++, c);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
