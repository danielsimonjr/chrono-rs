#!/usr/bin/env bash
# Usage: bash pjacobi-rigid.sh BUILD OUT [--resistance]
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ -n ${3:-} && $3 != --resistance ]]; then
    echo "Usage: $0 BUILD OUT [--resistance]" >&2
    exit 2
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pjacobi.cpp" <<'CPP'
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace chrono;
using V = ChVector3d;
void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

void state(const ChBody& body) {
    xyz(body.GetPos());
    const auto& q = body.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
    xyz(body.GetPosDt());
    xyz(body.GetAngVelParent());
}
constexpr double dt = 1. / 512., mu = .5, mass = 2., inertia = .05, radius = .25, sweep = 1. / 32.;
struct Report : ChContactContainer::ReportContactCallback {
    ChBody* sphere;
    V mesh, ball, normal, force, couple;
    double gap = 0;
    int count = 0;
    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane, double d, double,
                         const V& reaction, const V& moment, ChContactable* first, ChContactable* second, int) override {
        if (++count != 1 || (first != sphere && second != sphere))
            throw std::runtime_error("unexpected pair");
        bool forward = second == sphere;
        mesh = forward ? a : b;
        ball = forward ? b : a;
        gap = d;
        normal = (forward ? 1. : -1.) * plane.GetAxisX();
        force = (forward ? 1. : -1.) * (plane * reaction);
        couple = (forward ? 1. : -1.) * (plane * moment);
        if (!(d < 0 && normal.z() > .999 && reaction.x() >= 0 &&
              std::hypot(reaction.y(), reaction.z()) <= mu * reaction.x() + 1e-10))
            throw std::runtime_error("invalid witnesses or cone");
        return true;
    }
};

int main(int argc, char** argv) {
    const bool resistance = argc == 2 && std::string(argv[1]) == "--resistance";
    double max_excess = 0;
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    const V gravity(0,0,-10);
    sys.SetGravitationalAcceleration(gravity);
    sys.SetMaxPenetrationRecoverySpeed(0.);
    auto solver = std::make_shared<ChSolverPJacobi>();
    sys.SetSolver(solver);
    solver->SetOmega(.2);
    solver->SetSharpnessLambda(1.);
    solver->EnableWarmStart(false);
    solver->SetMaxIterations(50);
    solver->SetTolerance(0.);
    solver->SetRecordViolation(resistance);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(mu);
    material->SetRestitution(0.);
    material->SetRollingFriction(resistance ? 1./64. : 0.);
    material->SetSpinningFriction(resistance ? 1./128. : 0.);
    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{0,0,0},{2,0,0},{0,2,0}};
    mesh->GetIndicesVertices() = {{0,1,2}};
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material,mesh,true,false,sweep));
    floor->EnableCollision(true);
    sys.AddBody(floor);
    auto ball = std::make_shared<ChBody>();
    ball->SetMass(mass);
    ball->SetInertiaXX({inertia,inertia,inertia});
    ball->SetPos({.5,.5,radius+sweep-1./128.});
    ball->SetPosDt({.5,0.,0.});
    if (resistance)
        ball->SetAngVelParent({0.,1.,.5});
    ball->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material,radius));
    ball->EnableCollision(true);
    sys.AddBody(ball);
    std::cout << std::setprecision(17)
              << "step,count,iterations,error,gap,ax,ay,az,bx,by,bz,nx,ny,nz,x,y,z,qw,qx,qy,qz,"
                 "vx,vy,vz,wx,wy,wz,fx,fy,fz,tx,ty,tz" << (resistance ? ",maxDelta" : "") << '\n';
    for (int i = 0; i < 128; ++i) {
        auto report = std::make_shared<Report>();
        report->sphere = ball.get();
        const auto v = ball->GetPosDt();
        const auto w = ball->GetAngVelParent();
        const auto center = ball->GetPos();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        sys.GetContactContainer()->ReportAllContacts(report);
        if (report->count != 1 || solver->GetIterations()!=50 || !std::isfinite(solver->GetError()))
            throw std::runtime_error("contact or solver record missing at step " + std::to_string(i));
        const auto arm = report->ball - center;
        const auto torque = Vcross(arm, report->force) + report->couple;
        // ChSolverPJacobi stores the linear impulse deltas before projecting
        // the rotational triplet. This second projection can increase the
        // reported normal multiplier without changing the applied impulse.
        const auto applied = mass * (ball->GetPosDt() - v - dt * gravity);
        const auto difference = dt * report->force - applied;
        const double excess = Vdot(report->normal, difference);
        max_excess = std::max(max_excess, excess);
        if ((!resistance && difference.Length() > 1e-10) || excess < -1e-10 ||
            (difference - excess * report->normal).Length() > 1e-10 ||
            (inertia * (ball->GetAngVelParent() - w) - Vcross(arm, applied) - dt * report->couple).Length() > 1e-10)
            throw std::runtime_error("impulse mismatch at step " + std::to_string(i));
        std::cout << i << ',' << report->count << ',' << solver->GetIterations() << ','
                  << solver->GetError() << ',' << report->gap;
        xyz(report->mesh);
        xyz(report->ball);
        xyz(report->normal);
        state(*ball);
        xyz(report->force);
        xyz(torque);
        if (resistance)
            std::cout << ',' << solver->GetDeltalambdaHistory().back();
        std::cout << '\n';
    }
    if (resistance) {
        std::cerr << "Maximum excess reported normal impulse (N s): " << max_excess << '\n';
        if (!(max_excess > 1e-6 && ball->GetAngVelParent().z() < .5))
            throw std::runtime_error("missing resistance response");
    }
    if (!(ball->GetPosDt().x() < .45 && ball->GetAngVelParent().y() > .5))
        throw std::runtime_error("missing friction response");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pjacobi.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pjacobi"
"$out/pjacobi" "${3:-}" > "$out/cpp.csv"
