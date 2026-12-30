#!/usr/bin/env bash
# The archived table records zero slider reactions before #729. Use a matching historical core to replay it.
# bash link-direct.sh BUILD OUT
# The joints with rows of their own (no ChLinkLock and no ChLinkMate), each evaluated by its Update between two moving bodies:
# ChLinkRevolute, ChLinkRevoluteSpherical, ChLinkRevoluteTranslational and ChLinkUniversal. Headerless cpp.csv with
# these row kinds:
# Kind 0: 0, case, class (0 to 3 in the order above), form of Initialize (0 one world frame, 1 frames or points on the
#   bodies, 2 in world axes), 1 for an automatic distance, the distance, then frame 1 and frame 2 (7 each). The forms with points take the
#   origins, twice the Z axis of frame 1 and twice the X and Y axes of frame 2.
# Kind 1: 1, case, step, 1 when disabled, position and rotation of body 1 and body 2 (7 each), then the results:
#   GetNumConstraintsBilateral, GetNumAffectedCoords, GetFrame1Rel, GetFrame2Rel, GetFrame1Abs, GetFrame2Abs and
#   GetVisualModelFrame (7 each), GetReaction1 and GetReaction2 after IntStateScatterReactions of 20 (j + 0.5), negated
#   at every third step (6 each), then the imposed and the current distance, the points 1 and 2 and the Z1 (or 1), X2 and Y2
#   directions in world axes (zeros where the class has none), then for each row: GetConstraintViolation,
#   IntLoadConstraint_C with c = 2, the same clamped at 0.1, and the Jacobian from IntLoadResidual_CqL (12).
# Kind 2: 2, then a ChLinkDistance() that was not initialized: GetTag, GetChTime, IsDisabled, IsValid, IsBroken,
#   GetEndPoint1Rel, GetEndPoint2Rel, GetImposedDistance, GetMode.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-direct.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#define protected public
#define private public
#include "chrono/physics/ChLinkBase.h"
#undef private
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkRevoluteTranslational.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"
#undef protected

using namespace chrono;

static void put(double v) { std::cout << ',' << v; }
static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
static void put(const ChFramed& f) { put(f.GetPos()); put(f.GetRot()); }
static void put(const ChWrenchd& w) { put(w.force); put(w.torque); }

static void run(int c) {
    ChSystemNSC sys;
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    int cls = c / 3, form = c % 3;
    bool automatic = c == 4 || c == 7;
    double distance = c == 6 ? -0.4 : 0.7;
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
    auto a1 = f1.GetRotMat(), a2 = f2.GetRotMat();
    bool local = form == 1;
    std::shared_ptr<ChLink> link;
    std::shared_ptr<ChLinkRevoluteSpherical> sph;
    std::shared_ptr<ChLinkRevoluteTranslational> trans;
    if (cls == 0) {
        auto l = chrono_types::make_shared<ChLinkRevolute>();
        if (form == 0) l->Initialize(b1, b2, f1); else l->Initialize(b1, b2, local, f1, f2);
        link = l;
    } else if (cls == 1) {
        sph = chrono_types::make_shared<ChLinkRevoluteSpherical>();
        if (form == 0) sph->Initialize(b1, b2, f1.GetCoordsys(), distance);
        else sph->Initialize(b1, b2, local, f1.GetPos(), a1.GetAxisZ() * 2, f2.GetPos(), automatic, distance);
        link = sph;
    } else if (cls == 2) {
        trans = chrono_types::make_shared<ChLinkRevoluteTranslational>();
        if (form == 0) trans->Initialize(b1, b2, f1.GetCoordsys(), distance);
        else trans->Initialize(b1, b2, local, f1.GetPos(), a1.GetAxisZ() * 2, f2.GetPos(), a2.GetAxisX() * 2, a2.GetAxisY() * 2, automatic, distance);
        link = trans;
    } else {
        auto l = chrono_types::make_shared<ChLinkUniversal>();
        if (form == 0) l->Initialize(b1, b2, f1); else l->Initialize(b1, b2, local, f1, f2);
        link = l;
    }
    sys.AddLink(link);
    sys.Setup();
    b1->Variables().SetOffset(0);
    b2->Variables().SetOffset(6);
    std::cout << "0," << c << ',' << cls << ',' << form << ',' << automatic << ',' << distance;
    put(f1);
    put(f2);
    std::cout << '\n';
    for (int k = 0; k < 8; k++) {
        pose(k);
        bool off = k == 7;
        link->SetDisabled(off);
        link->Update(0.1 * k, UpdateFlags::UPDATE_ALL);
        int m = cls == 0 ? 5 : cls == 1 ? 2 : 4;
        ChVectorDynamic<> L(m), C(m), D(m);
        for (int j = 0; j < m; j++) L(j) = 20 * (j + 0.5) * (k % 3 == 0 ? -1 : 1);
        C.setZero();
        D.setZero();
        link->IntLoadConstraint_C(0, C, 2, 1, false, 0);
        link->IntLoadConstraint_C(0, D, 2, 1, true, 0.1);
        link->IntStateScatterReactions(0, L);
        std::cout << "1," << c << ',' << k << ',' << off;
        put(b1->GetPos()); put(b1->GetRot());
        put(b2->GetPos()); put(b2->GetRot());
        put(link->GetNumConstraintsBilateral());
        put(link->GetNumAffectedCoords());
        put(link->GetFrame1Rel());
        put(link->GetFrame2Rel());
        put(link->GetFrame1Abs());
        put(link->GetFrame2Abs());
        put(link->GetVisualModelFrame());
        put(link->GetReaction1());
        put(link->GetReaction2());
        put(sph ? sph->GetImposedDistance() : trans ? trans->GetImposedDistance() : 0);
        put(sph ? sph->GetCurrentDistance() : trans ? trans->GetCurrentDistance() : 0);
        put(sph ? sph->GetPoint1Abs() : trans ? trans->GetPoint1Abs() : VNULL);
        put(sph ? sph->GetPoint2Abs() : trans ? trans->GetPoint2Abs() : VNULL);
        put(sph ? sph->GetDir1Abs() : trans ? trans->GetDirZ1Abs() : VNULL);
        put(trans ? trans->GetDirX2Abs() : VNULL);
        put(trans ? trans->GetDirY2Abs() : VNULL);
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
            for (int i = 0; i < 12; i++) put(R(i));
        }
        std::cout << '\n';
    }
}

int main() {
    std::cout << std::setprecision(17);
    for (int c = 0; c < 12; c++) run(c);
    ChLinkDistance blank;
    std::cout << 2;
    put(blank.GetTag());
    put(blank.GetChTime());
    put(blank.IsDisabled());
    put(blank.IsValid());
    put(blank.IsBroken());
    put(blank.GetEndPoint1Rel());
    put(blank.GetEndPoint2Rel());
    put(blank.GetImposedDistance());
    put(static_cast<int>(blank.GetMode()));
    std::cout << '\n';
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
