#!/usr/bin/env bash
# Usage: bash pjacobi-multiple.sh BUILD OUT [--custom|--early|--mixed|--mixed-wall|--apgd|--apgd-mixed|--apgd-mixed-wall|--apgd-first|--psor|--psor-mixed|--psor-mixed-wall]
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
usage() { echo "Usage: $0 BUILD OUT [--custom|--early|--mixed|--mixed-wall|--apgd|--apgd-mixed|--apgd-mixed-wall|--apgd-first|--psor|--psor-mixed|--psor-mixed-wall]" >&2; exit 2; }
(( $# <= 3 )) || usage
case ${3:-} in
    ''|--custom|--early|--mixed|--mixed-wall|--apgd|--apgd-mixed|--apgd-mixed-wall|--apgd-first|\
    --psor|--psor-mixed|--psor-mixed-wall) ;;
    *) usage ;;
esac
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pjacobi.cpp" <<'CPP'
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include <array>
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
    std::array<ChBody*,2> supports;
    std::array<V,2> normal, arm;
    std::array<V,3> force{VNULL,VNULL,VNULL}, torque{VNULL,VNULL,VNULL};
    V center;
    unsigned mask = 0;
    size_t sliding = 2;  // index of sliding-only support, or 2 if neither
    bool sphere_first = false;
    double couple = 0.;
    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane, double d, double,
                         const V& reaction, const V& moment, ChContactable* first, ChContactable* second, int offset) override {
        for (size_t i = 0; i < 2; ++i) {
            const bool forward = second == sphere && first == supports[i];
            if (!forward && !(first == sphere && second == supports[i]))
                continue;
            // Both resistance pairs follow the Bullet proxy order. Reversing
            // insertion also reverses the ordered bodies within each pair.
            const size_t first_support = sphere_first ? 0 : 1;
            if (forward == sphere_first || (sliding == 2 &&
                ((mask == 0) != (i == first_support) || offset != (mask == 0 ? 0 : 6))))
                throw std::runtime_error("unexpected body order");
            if (mask & (1u << i))
                throw std::runtime_error("duplicate support");
            if (sliding < 2) {
                // ChContactContainerNSC emits the three sliding rows first,
                // followed by the other support's six resistance rows.
                if ((mask == 0) != (i == sliding) || offset != (i == sliding ? 0 : 3))
                    throw std::runtime_error("unexpected constraint order");
                if (i == sliding && moment.Length() != 0.)
                    throw std::runtime_error("couple at sliding-only support");
                if (i != sliding)
                    couple = moment.Length();
            }
            mask |= 1u << i;
            const double sign = forward ? 1. : -1.;
            normal[i] = sign * plane.GetAxisX();
            arm[i] = (forward ? b : a) - center;
            const V f = sign * (plane * reaction);
            const V t = sign * (plane * moment);
            force[i] = -f;
            torque[i] = Vcross(forward ? a : b, -f) - t;
            force[2] += f;
            torque[2] += Vcross(arm[i], f) + t;
            if (!(d < 0 && Vdot(normal[i], i == 0 ? VECT_Z : VECT_Y) > .999 && reaction.x() >= 0 &&
                  std::hypot(reaction.y(), reaction.z()) <= mu * reaction.x() + 1e-10))
                throw std::runtime_error("invalid contact report");
            return true;
        }
        throw std::runtime_error("unexpected body pair");
    }
};

int main(int argc, char** argv) {
    const bool early = argc == 2 && std::string(argv[1]) == "--early";
    const bool custom = early || (argc == 2 && std::string(argv[1]) == "--custom");
    const std::string mode = argc == 2 ? argv[1] : "";
    const bool apgd = mode.find("--apgd") == 0;
    const bool psor = mode.find("--psor") == 0;
    const bool first = mode == "--apgd-first";
    const size_t sliding = (mode == "--mixed" || mode == "--apgd-mixed" || mode == "--psor-mixed") ? 0 :
                           (mode == "--mixed-wall" || mode == "--apgd-mixed-wall" || mode == "--psor-mixed-wall") ? 1 : 2;
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    ChCollisionModel::SetDefaultSuggestedEnvelope(0);
    const V gravity(0,-10,-10);
    sys.SetGravitationalAcceleration(gravity);
    sys.SetMaxPenetrationRecoverySpeed(0.);
    std::shared_ptr<ChIterativeSolverVI> solver;
    if (apgd) {
        solver = std::make_shared<ChSolverAPGD>();
    } else {
        if (psor) {
            solver = std::make_shared<ChSolverPSOR>();
            solver->SetOmega(1.);
        } else {
            solver = std::make_shared<ChSolverPJacobi>();
            solver->SetOmega(custom ? .4 : .2);
        }
        solver->SetSharpnessLambda(custom ? .75 : 1.);
        solver->SetRecordViolation(true);
    }
    sys.SetSolver(solver);
    solver->EnableWarmStart(false);
    solver->SetMaxIterations(custom ? 12 : 50);
    solver->SetTolerance(early ? .9 : (custom ? .001 : 0.));
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(mu);
    material->SetRestitution(0.);
    material->SetRollingFriction(1./64.);
    material->SetSpinningFriction(1./128.);
    auto plain = std::make_shared<ChContactMaterialNSC>(*material);
    plain->SetRollingFriction(0.);
    plain->SetSpinningFriction(0.);
    auto support = [&](size_t index, V a, V b) {
        auto surface = index == sliding ? plain : material;
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        mesh->GetCoordsVertices() = {VNULL, a, b};
        mesh->GetIndicesVertices() = {{0,1,2}};
        auto fixed = std::make_shared<ChBody>();
        fixed->SetFixed(true);
        fixed->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(surface,mesh,true,false,sweep));
        fixed->EnableCollision(true);
        return fixed;
    };
    auto floor = support(0, 2.*VECT_X, 2.*VECT_Y);
    auto wall = support(1, 2.*VECT_Z, 2.*VECT_X);
    auto ball = std::make_shared<ChBody>();
    ball->SetMass(mass);
    ball->SetInertiaXX({inertia,inertia,inertia});
    const double offset = radius + sweep - 1./128.;
    ball->SetPos({.5,offset,offset});
    ball->SetPosDt({.5,0.,0.});
    ball->SetAngVelParent({0.,1.,-1.});
    ball->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material,radius));
    ball->EnableCollision(true);
    if (first)
        sys.AddBody(ball);
    sys.AddBody(floor);
    sys.AddBody(wall);
    if (!first)
        sys.AddBody(ball);
    std::cout << std::setprecision(17)
              << "step,count,iterations,error" << (apgd ? "" : ",maxDelta")
              << ",x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz";
    for (auto name : {"floor","wall","ball"})
        for (auto field : {"fx","fy","fz","tx","ty","tz"})
            std::cout << ',' << name << '_' << field;
    std::cout << '\n';
    for (int i = 0; i < 128; ++i) {
        auto report = std::make_shared<Report>();
        report->sphere = ball.get();
        report->sliding = sliding;
        report->sphere_first = first;
        report->supports = {floor.get(), wall.get()};
        report->center = ball->GetPos();
        const auto v = ball->GetPosDt();
        const auto w = ball->GetAngVelParent();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        sys.GetContactContainer()->ReportAllContacts(report);
        const int iterations = solver->GetIterations();
        if (report->mask != 3 || sys.GetNumContacts()!=2 || iterations < 1 ||
            (custom ? iterations > 12 : iterations != 50) || !std::isfinite(solver->GetError()))
            throw std::runtime_error("invalid solver result at step " + std::to_string(i));

        const V excess = dt * report->force[2] - mass * (ball->GetPosDt() - v - dt * gravity);
        V angular = dt * report->torque[2];
        V mismatch = excess;
        if (!apgd) {
            // Both relaxation solvers apply linear deltas before rotational projection.
            // Remove any excess normal impulse and its moment. APGD instead
            // applies the final multipliers directly to both velocity blocks.
            const auto& n = report->normal;
            const double dot = Vdot(n[0], n[1]);
            const double a = (Vdot(n[0], excess) - dot * Vdot(n[1], excess)) / (1. - dot*dot);
            const double b = Vdot(n[1], excess) - a * dot;
            if (a < -1e-10 || b < -1e-10 || (sliding == 0 && std::abs(a) > 1e-10) ||
                (sliding == 1 && std::abs(b) > 1e-10))
                throw std::runtime_error("unexpected normal impulse");
            mismatch -= a*n[0] + b*n[1];
            angular -= Vcross(report->arm[0], a*n[0]) + Vcross(report->arm[1], b*n[1]);
        }
        if (sliding < 2 && i == 0 && !(report->couple > 0.))
            throw std::runtime_error("missing mixed resistance response");
        if (!((report->force[0] + report->force[1] + report->force[2]).Length() < 1e-12 &&
              mismatch.Length() < 1e-10 && (inertia * (ball->GetAngVelParent() - w) - angular).Length() < 1e-10))
            throw std::runtime_error("momentum mismatch at step " + std::to_string(i));
        std::cout << i << ',' << sys.GetNumContacts() << ',' << iterations << ','
                  << solver->GetError();
        if (!apgd)
            std::cout << ',' << solver->GetDeltalambdaHistory().at(iterations-1);
        state(*ball);
        for (int j = 0; j < 3; ++j) {
            xyz(report->force[j]);
            xyz(report->torque[j]);
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pjacobi.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pjacobi"
"$out/pjacobi" "${3:-}" > "$out/cpp.csv"
