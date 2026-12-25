#!/usr/bin/env bash
# bash link-bushing.sh BUILD OUT
# ChLinkBushing evaluated by ChLinkLock::Update on two moving bodies: the Mount and Spherical types, a
# stiffness matrix with coupling terms (only the diagonal acts), and bodies at rest. Headerless cpp.csv,
# one row per case: case, type (0 Mount, 1 Spherical), GetForce (3), GetTorque (3), accumulated force (3)
# and torque (3) of the link, number of constraints, IntLoadResidual_F with c = 1.5 (body 1: 6, body 2: 6).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-bushing.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#define protected public
#include "chrono/physics/ChLinkBushing.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#undef protected

using namespace chrono;

static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

static void state(ChBody& b, ChVector3d p, ChQuaterniond q, ChVector3d v, ChVector3d w, ChVector3d a, ChVector3d al) {
    b.SetPos(p);
    b.SetRot(q);
    b.SetPosDt(v);
    b.SetAngVelLocal(w);
    b.SetPosDt2(a);
    b.SetAngAccLocal(al);
}

// Case c: 0 Mount, 1 Spherical, 2 Mount with coupling terms in K and R, 3 Mount at rest, 4 Spherical at rest.
static void run(int c) {
    ChSystemNSC sys;
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    bool rest = c >= 3;
    if (rest) {
        state(*b1, {0.5, 0, 0}, QUNIT, VNULL, VNULL, VNULL, VNULL);
        state(*b2, {0.5, 0, 0}, QUNIT, VNULL, VNULL, VNULL, VNULL);
    } else {
        state(*b1, {0.3, -0.2, 0.5}, QuatFromAngleAxis(0.7, ChVector3d(1, 2, 3).GetNormalized()), {0.4, -0.1, 0.25},
              {0.3, -0.5, 0.8}, {0.2, 0.1, -0.3}, {-0.4, 0.6, 0.2});
        state(*b2, {1.1, 0.4, -0.3}, QuatFromAngleAxis(1.1, ChVector3d(-2, 1, 0.5).GetNormalized()), {-0.2, 0.3, 0.1},
              {-0.6, 0.2, 0.4}, {0.05, -0.2, 0.15}, {0.3, -0.1, 0.5});
    }
    int type = (c == 1 || c == 4) ? 1 : 0;
    auto link = chrono_types::make_shared<ChLinkBushing>(type ? ChLinkBushing::Type::Spherical : ChLinkBushing::Type::Mount);
    ChMatrix66d K, R;
    K.setZero();
    R.setZero();
    double k[6] = {100, 200, 300, 10, 20, 30}, r[6] = {3, 4, 5, 0.3, 0.4, 0.5};
    for (int i = 0; i < 6; i++) {
        K(i, i) = k[i];
        R(i, i) = r[i];
    }
    if (c == 2) {
        K(0, 1) = 50;
        K(4, 2) = -7;
        R(5, 3) = 0.9;
    }
    ChFrame<> f({0.7, 0.1, 0.2}, QuatFromAngleAxis(0.4, ChVector3d(0, 0.6, 0.8)));
    if (rest)
        f = ChFrame<>({0.5, 0, 0}, QUNIT);
    link->Initialize(b1, b2, f, K, R);
    sys.AddLink(link);
    sys.Setup();
    b1->Variables().SetOffset(0);
    b2->Variables().SetOffset(6);
    // Move body 1 after Initialize so that the markers separate and turn.
    if (!rest)
        state(*b1, {0.35, -0.15, 0.42}, QuatFromAngleAxis(0.75, ChVector3d(1, 2.2, 3).GetNormalized()), {0.4, -0.1, 0.25},
              {0.3, -0.5, 0.8}, {0.2, 0.1, -0.3}, {-0.4, 0.6, 0.2});
    b1->Update(0.37, UpdateFlags::UPDATE_ALL);
    b2->Update(0.37, UpdateFlags::UPDATE_ALL);
    link->Update(0.37, UpdateFlags::UPDATE_ALL);
    std::cout << c << ',' << type;
    put(link->GetForce());
    put(link->GetTorque());
    put(link->C_force);
    put(link->C_torque);
    std::cout << ',' << link->GetNumConstraints();
    ChVectorDynamic<> F(12);
    F.setZero();
    link->IntLoadResidual_F(0, F, 1.5);
    for (int j = 0; j < 12; j++) std::cout << ',' << F(j);
    std::cout << '\n';
}

int main() {
    std::cout << std::setprecision(17);
    for (int c = 0; c <= 4; c++) run(c);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
