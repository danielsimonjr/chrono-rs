#!/usr/bin/env bash
# Check repeated triangle contacts against an unmodified Linux shared
# Chrono_core with single-precision Bullet. See mesh-box.sh for CMake flags.
#   bash src/tests/rust/mesh-repeated.sh build out/mesh-repeated dist-runtime
# Use --checkout instead of the runtime directory for a local release build.
#
# Each trial prescribes the starting pose and velocity before each step.
# Reusing one system catches any carryover between consecutive manifolds.
set -euo pipefail
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
runtime=${3:?Provide a Wasm runtime directory or --checkout}
cache=$build/CMakeCache.txt
if [[ ! -r "$build/lib/libChrono_core.so" || ! -r "$cache" ]]; then
    echo "Expected a shared Chrono_core build with CMakeCache.txt under $build" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$cache"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    for inc in /usr/include/eigen3 /usr/local/include/eigen3; do
        if [[ -r "$inc/Eigen/Core" ]]; then eigen=$inc; break; fi
    done
fi
if [[ ! -r "$eigen/Eigen/Core" ]]; then
    echo "Set EIGEN3_INCLUDE_DIR to the Eigen include directory used by Chrono_core" >&2
    exit 1
fi
if [[ "$runtime" == --checkout ]]; then
    js=$root/rust/web/chrono.mjs
    wasm=$root/target/wasm32-unknown-unknown/release/chrono_rs.wasm
else
    js=$runtime/chrono.mjs
    wasm=$runtime/chrono_rs.wasm
fi

cat > "$out/mesh-repeated.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1. / 256.;
static_assert(sizeof(cbtScalar) == 4, "This test requires single-precision Bullet");

struct Events {
    int starts = 0, cleared = 0, dropped = 0, processed = 0, age = 0;
    double threshold = -1;
};

static Events events;
static const cbtPersistentManifold* manifold = nullptr;

void started(cbtPersistentManifold* const& m) {
    if (m->getNumContacts() != 1 || events.starts || (manifold && manifold != m))
        throw std::runtime_error("Unexpected contact or changed manifold");
    ++events.starts;
    events.threshold = m->getContactBreakingThreshold();
    manifold = m;
}

void ended(cbtPersistentManifold* const& m) {
    if (m != manifold)
        throw std::runtime_error("Unexpected manifold");
    // clearManifold calls this before zeroing its count. removeContactPoint
    // calls it after removing the final point during refresh.
    if (m->getNumContacts()) {
        if (events.starts || m->getNumContacts() != 1)
            throw std::runtime_error("Previous point was not cleared before insertion");
        ++events.cleared;
    } else {
        ++events.dropped;
    }
}

bool processed(cbtManifoldPoint& p, void*, void*) {
    ++events.processed;
    events.age = p.getLifeTime();
    if (events.age != events.processed)
        throw std::runtime_error("Contact lifetime carried over between steps");
    return true;
}

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* body;
    int count = 0;
    V a, b, normal;
    double gap = 0;

    explicit Report(ChBody* p) : body(p) {}

    bool OnReportContact(const V& p, const V& q, const ChMatrix33<>& plane,
                         double d, double, const V&, const V&,
                         ChContactable* A, ChContactable* B, int) override {
        if ((A != body && B != body) || ++count > 1)
            throw std::runtime_error("Unexpected contact pair or count");
        normal = (B == body ? 1. : -1.) * plane.GetAxisX();
        a = B == body ? p : q;
        b = B == body ? q : p;
        gap = d;
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

void run(bool cylinder, bool reverse, double envelope, double gap) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetMaxPenetrationRecoverySpeed(8.);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(0);
    material->SetRestitution(0);

    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}};
    mesh->GetIndicesVertices() = {{0, 1, 2}};
    auto floor = std::make_shared<ChBody>();
    floor->SetFixed(true);
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, true, false, 1. / 32.));
    floor->GetCollisionModel()->SetEnvelope(0);
    floor->EnableCollision(true);

    auto body = std::make_shared<ChBody>();
    body->SetMass(2.);
    body->SetInertiaXX({1, 1, 1});
    if (cylinder)
        body->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(material, 0.1875, 0.5));
    else
        body->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(material, V(0.5, 0.25, 0.375)));
    body->GetCollisionModel()->SetSafeMargin(0);
    body->GetCollisionModel()->SetEnvelope(envelope);
    body->EnableCollision(true);

    sys.AddBody(reverse ? body : floor);
    sys.AddBody(reverse ? floor : body);
    manifold = nullptr;
    if (gContactStartedCallback || gContactProcessedCallback || gContactEndedCallback)
        throw std::runtime_error("Expected unused global Bullet contact callbacks");
    gContactStartedCallback = started;
    gContactEndedCallback = ended;
    gContactProcessedCallback = processed;

    int previous = 0;
    for (int step = 0; step < 80; ++step) {
        // 16 identical poses, then 32 steps each way, returning to the start.
        const int dx = step < 16 ? 0 : (step < 48 ? step - 15 : 79 - step);
        const double speed = step < 16 ? 0 : (step < 48 ? 0.5 : -0.5);
        const V p(0.5 + dx / 512., 0.5, (cylinder ? 0.25 : 0.1875) + gap);
        body->SetPos(p);
        body->SetRot(QUNIT);
        body->SetPosDt({speed, 0, 0});
        body->SetAngVelParent(VNULL);
        events = {};
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Integration failed");
        auto report = std::make_shared<Report>(body.get());
        sys.GetContactContainer()->ReportAllContacts(report);

        // Each survivor refreshes in convex collision and in ReportContacts.
        if (events.starts != 1 || events.cleared != previous || events.dropped + report->count != 1 ||
            events.processed != 2 * report->count || events.age != events.processed)
            throw std::runtime_error("Unexpected triangle contact persistence");
        previous = report->count;
        std::cout << cylinder << ',' << reverse << ',' << envelope << ',' << gap << ',' << step << ',' << speed;
        xyz(p);
        std::cout << ',' << events.threshold << ',' << events.starts << ',' << events.cleared << ','
                  << events.dropped << ',' << events.processed << ',' << events.age << ','
                  << report->count << ',' << report->gap;
        xyz(report->a);
        xyz(report->b);
        xyz(report->normal);
        std::cout << ',' << dt * body->GetContactForce().z() << '\n';
    }
    // Ignore the final clear on system teardown.
    gContactStartedCallback = nullptr;
    gContactEndedCallback = nullptr;
    gContactProcessedCallback = nullptr;
}

int main() {
    std::cout << std::setprecision(17)
              << "cylinder,reverse,envelope,bare,step,speed,x,y,z,threshold,starts,cleared,dropped,"
                 "processed,age,count,depth,ax,ay,az,bx,by,bz,nx,ny,nz,J\n";
    for (bool cylinder : {false, true})
        for (bool reverse : {false, true})
            for (double envelope : {0., 1. / 64})
                for (double gap : {-1. / 64, 1. / 64})
                    run(cylinder, reverse, envelope, gap);
}
CPP

"${CXX:-$compiler}" -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-repeated.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-repeated"
"$out/mesh-repeated" > "$out/steps.csv"
node "$(dirname "$0")/mesh-repeated-wasm.mjs" "$out/steps.csv" "$js" "$wasm"
