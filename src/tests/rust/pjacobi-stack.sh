#!/usr/bin/env bash
# Usage: bash pjacobi-stack.sh BUILD OUT [--apgd|--apgd-custom|--psor|--psor-custom]
set -euo pipefail
build=$(realpath "${1:?Chrono_core build directory}")
mkdir -p "${2:?output directory}"
out=$(realpath "$2")
if (( $# > 3 )) || [[ -n ${3:-} && $3 != --apgd && $3 != --apgd-custom && $3 != --psor && $3 != --psor-custom ]]; then
    echo "Usage: $0 BUILD OUT [--apgd|--apgd-custom|--psor|--psor-custom]" >&2
    exit 2
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/pjacobi.cpp" <<'CPP'
#include "chrono/solver/ChSolverPJacobi.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverPSOR.h"
#include <string>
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
#include <memory>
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
constexpr double dt = 1. / 256., mu = .5, sweep = 1. / 32.;
using Stack = std::array<std::shared_ptr<ChBody>, 3>;

// Sum reactions about each body's center at the instant of collision.
struct Report : ChContactContainer::ReportContactCallback {
    Stack layers;
    std::array<V, 3> centers;
    std::array<V, 3> force{VNULL, VNULL, VNULL}, torque{VNULL, VNULL, VNULL};
    int count = 0;
    unsigned mask = 0;

    explicit Report(const Stack& bodies) : layers(bodies) {
        for (size_t i = 0; i < layers.size(); ++i)
            centers[i] = layers[i]->GetPos();
    }

    size_t index(ChContactable* body) const {
        for (size_t i = 0; i < layers.size(); ++i)
            if (layers[i].get() == body)
                return i;
        throw std::runtime_error("unknown body");
    }

    bool OnReportContact(const V& a, const V& b, const ChMatrix33<>& plane, double gap, double,
                         const V& reaction, const V&, ChContactable* first, ChContactable* second, int) override {
        const auto i = index(first);
        const auto j = index(second);
        if (!(i + 1 == j || j + 1 == i) || ++count > 8)
            throw std::runtime_error("unexpected contact");
        if (!(reaction.x() >= -1e-9 && std::hypot(reaction.y(), reaction.z()) <= mu * reaction.x() + 1e-9))
            throw std::runtime_error("friction cone violation");
        mask |= 1u << (i < j ? i : j);
        const V f = plane * reaction;
        force[i] -= f;
        force[j] += f;
        torque[i] -= Vcross(a - centers[i], f);
        torque[j] += Vcross(b - centers[j], f);
        return true;
    }
};

// APGD returns zero before resetting its iteration counter on an empty system.
// GetError() then holds the initial residual sentinel. Record Solve() directly.
struct RecordedAPGD : ChSolverAPGD {
    double error = 0;
    double Solve(ChSystemDescriptor& descriptor) override {
        error = ChSolverAPGD::Solve(descriptor);
        return error;
    }
};

int main(int argc, char** argv) {
    const std::string mode = argc == 2 ? argv[1] : "";
    const bool apgd = mode == "--apgd" || mode == "--apgd-custom";
    const bool psor = mode == "--psor" || mode == "--psor-custom";
    const bool custom = mode == "--apgd-custom" || mode == "--psor-custom";
    const int budget = custom ? 20 : 50;
    const double tolerance = custom ? (apgd ? 1.5 : .01) : 0.;
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetNumThreads(1, 1, 1);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(8.);
    auto accelerated = std::make_shared<RecordedAPGD>();
    std::shared_ptr<ChIterativeSolverVI> solver = accelerated;
    if (!apgd) {
        if (psor) {
            solver = std::make_shared<ChSolverPSOR>();
            solver->SetOmega(custom ? .875 : 1.);
            solver->SetSharpnessLambda(custom ? .75 : 1.);
        } else {
            solver = std::make_shared<ChSolverPJacobi>();
            solver->SetOmega(.2);
            solver->SetSharpnessLambda(1.);
        }
        solver->SetRecordViolation(true);
    }
    sys.SetSolver(solver);
    solver->EnableWarmStart(false);
    solver->SetMaxIterations(budget);
    solver->SetTolerance(tolerance);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(mu);
    material->SetRestitution(0.);

    // mesh-drop.sh --stack-spin, bottom first.
    auto triangle = [&](V a, V b, V c, int layer, double spin) {
        auto mesh = std::make_shared<ChTriangleMeshConnected>();
        mesh->AddTriangle(a, b, c);
        auto body = std::make_shared<ChBody>();
        const bool fixed = layer == 0;
        body->SetFixed(fixed);
        body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, fixed, false, sweep));
        body->GetCollisionModel()->SetEnvelope(0.);
        body->EnableCollision(true);
        if (!fixed) {
            body->SetMass(2.);
            body->SetInertiaXX({1., 1., 1.});
            body->SetPos({0., 0., .09375 * layer});
            body->SetPosDt({0., 0., -.375 * layer});
            body->SetAngVelParent({0., 0., spin});
        }
        sys.AddBody(body);
        return body;
    };
    Stack layers = {
        triangle({-1., -.5, 0.}, {1., -.5, 0.}, {0., 1., 0.}, 0, 0.),
        triangle({-.5, -.25, 0.}, {.5, -.25, 0.}, {0., .5, 0.}, 1, .5),
        triangle({-.25, -.125, 0.}, {0., .25, 0.}, {.25, -.125, 0.}, 2, -.5),
    };
    std::cout << std::setprecision(17) << "step,count,iterations,error";
    if (!apgd)
        std::cout << ",maxDelta";
    for (auto name : {"middle","top"})
        for (auto field : {"x","y","z","qw","qx","qy","qz","vx","vy","vz","wx","wy","wz"})
            std::cout << ',' << name << '_' << field;
    for (auto name : {"floor","middle","top"})
        for (auto field : {"fx","fy","fz","tx","ty","tz"})
            std::cout << ',' << name << '_' << field;
    std::cout << '\n';
    bool simultaneous = false, early = false;
    for (int step = 0; step < 64; ++step) {
        auto report = std::make_shared<Report>(layers);
        std::array<V, 3> v, w;
        for (size_t j : {1, 2}) {
            v[j] = layers[j]->GetPosDt();
            w[j] = layers[j]->GetAngVelParent();
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("step failed");
        sys.GetContactContainer()->ReportAllContacts(report);
        simultaneous |= report->mask == 3;
        const bool empty = apgd && report->count == 0;
        const int iterations = empty ? 0 : solver->GetIterations();
        const double error = apgd ? accelerated->error : solver->GetError();
        // APGD reports a zero-based index on early exit. PSOR and Jacobi
        // count completed sweeps, including a possible exit on the last one.
        const bool valid = empty ? error == 0. :
            (iterations >= (apgd ? 0 : 1) && iterations <= budget && error == solver->GetError() &&
             (iterations < budget ? error < tolerance : (!apgd || error >= tolerance)));
        if (sys.GetNumContacts() != report->count || !std::isfinite(error) || !valid)
            throw std::runtime_error("unexpected contact or iteration count");
        early |= report->count && iterations < budget;
        for (size_t j : {1, 2}) {
            const auto dv = layers[j]->GetPosDt() - v[j];
            const auto dw = layers[j]->GetAngVelParent() - w[j];
            if (!((2. * dv - dt * report->force[j]).Length() < 1e-9 &&
                  (dw - dt * report->torque[j]).Length() < 1e-9))
                throw std::runtime_error("momentum mismatch");
        }
        std::cout << step << ',' << report->count << ',' << iterations << ',' << error;
        if (!apgd)
            std::cout << ',' << solver->GetDeltalambdaHistory().at(iterations - 1);
        state(*layers[1]);
        state(*layers[2]);
        for (size_t j = 0; j < layers.size(); ++j) {
            xyz(report->force[j]);
            xyz(report->torque[j]);
        }
        std::cout << '\n';
    }
    if (custom && !early)
        throw std::runtime_error("missing early exit");
    if (!simultaneous)
        throw std::runtime_error("no simultaneous contacts");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$out/pjacobi.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/pjacobi"
"$out/pjacobi" "${3:-}" > "$out/cpp.csv"
