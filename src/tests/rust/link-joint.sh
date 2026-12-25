#!/usr/bin/env bash
# bash link-joint.sh BUILD OUT
# ChJoint: the eight kinematic joints and the four bushings that it makes, each updated between two moving bodies.
# Headerless cpp.csv with these row kinds:
# Kind 0: 0, case, ChJoint::Type, 1 for a bushing, K_lin, D_lin, K_rot, D_rot, K_lin_dof, D_lin_dof, K_rot_dof,
#   D_rot_dof, then the joint frame in world axes (7).
# Kind 1: 1, case, step, then position, rotation, velocity and angular velocity in body axes of body 1 and body 2 (13 each), then the results:
#   IsKinematic, GetPos (3), GetForce (3) and each value of GetConstraintViolation. The multipliers of a kinematic
#   joint are 20 (j + 0.5), negated at every third step.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/link-joint.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#define protected public
#define private public
#include "chrono/physics/ChJoint.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLoadsBody.h"
#undef private
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#undef protected

using namespace chrono;

static void put(double v) { std::cout << ',' << v; }
static void put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void put(const ChQuaterniond& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }
static void put(const ChFramed& f) { put(f.GetPos()); put(f.GetRot()); }
static void put(const ChWrenchd& w) { put(w.force); put(w.torque); }

using Type = ChJoint::Type;

static void run(int n, Type type, bool bushing) {
    ChSystemNSC sys;
    auto b1 = chrono_types::make_shared<ChBody>();
    auto b2 = chrono_types::make_shared<ChBody>();
    sys.AddBody(b1);
    sys.AddBody(b2);
    auto pose = [&](int k) {
        b1->SetPos({0.2 + 0.05 * k, -0.3, 0.1 * k});
        b1->SetRot(QuatFromAngleAxis(0.5 + 0.04 * k, ChVector3d(1, 2, -1).GetNormalized()));
        b1->SetPosDt({0.3, 0.1 * k, -0.2});
        b1->SetAngVelLocal({0.2, -0.4, 0.1 * k});
        b2->SetPos({0.9, 0.4 - 0.1 * k, 0.3});
        b2->SetRot(QuatFromAngleAxis(-0.8 + 0.03 * k, ChVector3d(-1, 1, 2).GetNormalized()));
        b2->SetPosDt({-0.1, 0.2, 0.05 * k});
        b2->SetAngVelLocal({0.1 * k, 0.3, -0.2});
        b1->Update(0, UpdateFlags::UPDATE_ALL);
        b2->Update(0, UpdateFlags::UPDATE_ALL);
    };
    pose(0);
    ChFramed frame({0.3, 0.1, -0.2}, QuatFromAngleAxis(0.9, ChVector3d(2, -1, 1).GetNormalized()));
    auto data = chrono_types::make_shared<ChJoint::BushingData>();
    for (double v : {data->K_lin, data->D_lin, data->K_rot, data->D_rot, data->K_lin_dof, data->D_lin_dof, data->K_rot_dof, data->D_rot_dof})
        if (v != 0) throw std::runtime_error("defaults");
    if (bushing) {
        data->K_lin = 700; data->D_lin = 11; data->K_rot = 90; data->D_rot = 3;
        data->K_lin_dof = 5; data->D_lin_dof = 6; data->K_rot_dof = 2; data->D_rot_dof = 0.5;
    }
    ChJoint joint(type, "joint", b1, b2, frame, bushing ? data : nullptr);
    joint.SetTag(7);
    std::cout << "0," << n;
    put(static_cast<int>(type));
    put(bushing);
    for (double v : {data->K_lin, data->D_lin, data->K_rot, data->D_rot, data->K_lin_dof, data->D_lin_dof, data->K_rot_dof, data->D_rot_dof})
        put(v);
    put(frame);
    std::cout << '\n';
    std::shared_ptr<ChLinkBase> link;
    if (!bushing) {
        auto l = joint.GetAsLink();
        if (l->GetTag() != 7 || l->GetName() != "joint") throw std::runtime_error("tag");
        sys.AddLink(l);
        sys.Setup();
        b1->Variables().SetOffset(0);
        b2->Variables().SetOffset(6);
        link = l;
    } else if (joint.GetAsBushing()->GetTag() != 7) {
        throw std::runtime_error("tag");
    }
    for (int k = 0; k < 6; k++) {
        pose(k);
        if (link) {
            link->Update(0.1 * k, UpdateFlags::UPDATE_ALL);
            int m = link->GetNumConstraintsBilateral();
            ChVectorDynamic<> L(m);
            for (int j = 0; j < m; j++) L(j) = 20 * (j + 0.5) * (k % 3 == 0 ? -1 : 1);
            link->IntStateScatterReactions(0, L);
        } else {
            joint.GetAsBushing()->ComputeQ(nullptr, nullptr);
        }
        std::cout << "1," << n;
        put(k);
        for (auto& b : {b1, b2}) {
            put(b->GetPos());
            put(b->GetRot());
            put(b->GetPosDt());
            put(b->GetAngVelLocal());
        }
        put(joint.IsKinematic());
        put(joint.GetPos());
        put(joint.GetForce());
        auto violation = joint.GetConstraintViolation();
        for (int j = 0; j < violation.size(); j++) put(violation(j));
        std::cout << '\n';
    }
    if (link) {
        ChJoint::Remove(std::shared_ptr<ChJoint>(&joint, [](ChJoint*) {}));
        if (!sys.GetLinks().empty()) throw std::runtime_error("removed");
    }
}

int main() {
    std::cout << std::setprecision(17);
    const Type types[] = {Type::LOCK, Type::SPHERICAL, Type::REVOLUTE, Type::PRISMATIC, Type::CYLINDRICAL,
                          Type::UNIVERSAL, Type::POINTLINE, Type::POINTPLANE};
    const char* names[] = {"lock", "spherical", "revolute", "prismatic", "cylindrical", "universal", "point-line", "point-plane"};
    int n = 0;
    for (Type t : types) {
        if (ChJoint::GetTypeString(t) != names[static_cast<int>(t)]) throw std::runtime_error("name");
        run(n++, t, false);
    }
    for (Type t : {Type::LOCK, Type::SPHERICAL, Type::REVOLUTE, Type::UNIVERSAL}) run(n++, t, true);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
