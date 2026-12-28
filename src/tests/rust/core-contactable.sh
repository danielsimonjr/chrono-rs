#!/usr/bin/env bash
# Usage: bash src/tests/rust/core-contactable.sh BUILD OUT (shared Chrono_core)
# The historical core-contactable.csv at 47d2a9b0d1 preserves pre-#502 velocities for compiled quirks.
# The ChContactable interface of ChBody (ChBody.h:493-573, ChBody.cpp:702-900) on the bodies of a ChSystemNSC, after
# Setup and Update: body 0 fixed with a stored speed (a conveyor surface), body 1 free and turned, body 2 a
# ChBodyAuxRef with an offset and turned reference frame, body 3 asleep, body 4 free. The states are those of BODIES in
# rust/tests/core_contactable.rs. Each row starts with the body and the query; inputs come before results:
#   0 type, position and speed coordinates, active, mass, collision model frame (x, y, z, w, i, j, k), state x (7), state w (6)
#   1 dw (6), ContactableIncrementState of the state x (7)
#   2 local point (3), x (7), w (6), GetContactPoint (3), GetContactPointSpeed as compiled (3), the speed of that local
#     point by ChFrameMoving::PointSpeedLocalToParent at the same states (3)
#   3 world point (3), GetContactPointSpeed (3)
#   4 force (3), torque (3), world point (3), ContactForceLoadResidual_F added to a residual of 0.5 (18); active bodies
#   5 force (3), torque (3), world point (3), x (7), ContactComputeQ at offset 2 of a vector of 7.5 (9)
#   6 second (0 or 1), world point (3), axes N, U, V (9), ComputeJacobianForContactPart (18)
#   7 second, axes N, U, V (9), ComputeJacobianForRollingContactPart (18)
# SI units, no header, 17 significant digits.
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
cat > "$tmp/contactable.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChConstraintTuple.h"
using namespace chrono;
using V = ChVector3d;

struct Row {
    Row(int body, int query) { std::cout << body << ',' << query; }
    ~Row() { std::cout << '\n'; }
    Row& operator<<(double x) { std::cout << ',' << x; return *this; }
    Row& operator<<(const V& v) { return *this << v.x() << v.y() << v.z(); }
    Row& operator<<(const ChQuaterniond& q) { return *this << q.e0() << q.e1() << q.e2() << q.e3(); }
    template <class T>
    Row& vector(const T& v) { for (int i = 0; i < v.size(); ++i) *this << v(i); return *this; }
};

struct Setup { V pos; double angle; V axis; V vel; V omega; double mass; };
const Setup bodies[5] = {
    {V(0.4, -1.1, 0.2), 0.7, V(1, 2, -1), V(0.3, 0, -0.1), V(0, 0.2, 0.4), 5},
    {V(-0.6, 0.9, 1.3), 2.1, V(-2, 1, 3), V(1.5, -0.7, 0.2), V(0.8, -1.9, 2.6), 2.5},
    {V(0.1, 0.2, -0.3), -1.3, V(0, 1, 1), V(-0.4, 0.6, 0.9), V(-3.1, 0.5, 1.2), 0.75},
    {V(2, -3, 4), 0.4, V(1, 0, 0), V(0, 0, 0), V(0, 0, 0), 1},
    {V(0, 0, 0), 0, V(0, 0, 1), V(0, 1, 0), V(1, 0, 0), 3}};

int main() {
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    sys.SetSleepingAllowed(true);
    std::vector<std::shared_ptr<ChBody>> list;
    for (int k = 0; k < 5; ++k) {
        const Setup& s = bodies[k];
        std::shared_ptr<ChBody> b;
        if (k == 2)
            b = chrono_types::make_shared<ChBodyAuxRef>();
        else
            b = chrono_types::make_shared<ChBody>();
        b->SetMass(s.mass);
        b->SetPos(s.pos);
        b->SetRot(QuatFromAngleAxis(s.angle, s.axis.GetNormalized()));
        b->SetPosDt(s.vel);
        b->SetAngVelLocal(s.omega);
        if (k == 0)
            b->SetFixed(true);
        if (k == 2) {
            // The center of mass in the reference frame; the reference frame moves, the center keeps its pose.
            auto aux = std::static_pointer_cast<ChBodyAuxRef>(b);
            const ChFrame<> com_to_ref(V(0.2, -0.1, 0.35), QuatFromAngleAxis(0.6, V(1, -1, 2).GetNormalized()));
            aux->SetFrameCOMToRef(com_to_ref);
            aux->SetFrameRefToAbs(ChFrame<>(s.pos, QuatFromAngleAxis(s.angle, s.axis.GetNormalized())) *
                                  com_to_ref.GetInverse());
            aux->SetPosDt(s.vel);
            aux->SetAngVelLocal(s.omega);
        }
        sys.AddBody(b);
        list.push_back(b);
    }
    list[3]->SetSleeping(true);
    sys.Setup();
    sys.Update(0.0, UpdateFlags::UPDATE_ALL);
    const V points[3] = {V(0.3, -0.2, 0.7), V(0, 0, 0), V(-1.4, 2.2, 0.05)};
    const V forces[3] = {V(12, -7, 30), V(0, 0, -4), V(-0.5, 0.25, 0.125)};
    const V torques[3] = {V(0, 0, 0), V(1.5, -2.5, 0.5), V(0, 3, 0)};
    const V normals[3] = {V(0, 0, 1), V(0, 1, 0), V(0.6, -0.3, 0.2)};
    for (int k = 0; k < 5; ++k) {
        ChBody* body = list[k].get();
        ChContactable* c = body;
        if (c->GetPhysicsItem() != body)
            throw std::runtime_error("physics item");
        const int nx = c->GetContactableNumCoordsPosLevel(), nw = c->GetContactableNumCoordsVelLevel();
        ChState x(nx, nullptr);
        ChStateDelta w(nw, nullptr);
        c->ContactableGetStateBlockPosLevel(x);
        c->ContactableGetStateBlockVelLevel(w);
        const ChFrame<> frame = c->GetCollisionModelFrame();
        (Row(k, 0) << double(int(c->GetContactableType())) << nx << nw << c->IsContactActive() << c->GetContactableMass()
                   << frame.GetPos() << frame.GetRot()).vector(x).vector(w);
        ChState other(nx, nullptr);
        for (int j = 0; j < 3; ++j) {
            const V dp = points[j] * 0.1, dr = j == 1 ? VNULL : points[(j + 2) % 3] * 0.8;
            ChStateDelta dw(nw, nullptr);
            dw.segment(0, 3) = dp.eigen();
            dw.segment(3, 3) = dr.eigen();
            ChState next(nx, nullptr);
            c->ContactableIncrementState(x, dw, next);
            Row(k, 1).vector(dw).vector(next);
            const ChState at = j == 0 ? x : next;
            ChStateDelta speed = w;
            if (j == 2)
                speed.segment(3, 3) = forces[0].eigen();
            const V point = c->GetContactPoint(points[j], at);
            const V compiled = c->GetContactPointSpeed(points[j], at, speed);
            ChFrameMoving<> moving(ChCoordsysd(at.segment(0, 7)));
            moving.SetPosDt(V(speed.segment(0, 3)));
            moving.SetAngVelLocal(V(speed.segment(3, 3)));
            const V reference = moving.PointSpeedLocalToParent(points[j]);
            if (!((compiled - reference).Length() <= 1e-11))
                throw std::runtime_error("trial point speed disagrees with ChFrameMoving");
            (Row(k, 2) << points[j]).vector(at).vector(speed) << point << compiled << reference;
            Row(k, 3) << points[j] << c->GetContactPointSpeed(points[j]);
            if (body->IsActive()) {
                ChVectorDynamic<> R(18);
                R.setConstant(0.5);
                c->ContactForceLoadResidual_F(forces[j], torques[j], points[j], R);
                (Row(k, 4) << forces[j] << torques[j] << points[j]).vector(R);
            }
            ChVectorDynamic<> Q(9);
            Q.setConstant(7.5);
            c->ContactComputeQ(forces[j], torques[j], points[j], at, Q, 2);
            (Row(k, 5) << forces[j] << torques[j] << points[j]).vector(at).vector(Q);
            ChMatrix33<> plane;
            plane.SetFromAxisX(normals[j].GetNormalized(), VECT_Y);
            for (int second = 0; second < 2; ++second) {
                using Tuple = ChConstraintTuple_1vars<6>;
                for (int rolling = 0; rolling < 2; ++rolling) {
                    std::unique_ptr<ChConstraintTuple> n(c->CreateConstraintTuple()), u(c->CreateConstraintTuple()),
                        v(c->CreateConstraintTuple());
                    if (rolling)
                        c->ComputeJacobianForRollingContactPart(points[j], plane, n.get(), u.get(), v.get(), second);
                    else
                        c->ComputeJacobianForContactPart(points[j], plane, n.get(), u.get(), v.get(), second);
                    Row row(k, 6 + rolling);
                    row << second;
                    if (!rolling)
                        row << points[j];
                    row << plane.GetAxisX() << plane.GetAxisY() << plane.GetAxisZ();
                    for (auto* t : {n.get(), u.get(), v.get()})
                        row.vector(static_cast<Tuple*>(t)->Cq1());
                }
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/contactable.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/contactable"
"$tmp/contactable" > "$out/core-contactable.csv"
