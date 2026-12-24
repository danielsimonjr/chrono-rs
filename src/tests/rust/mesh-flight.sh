#!/usr/bin/env bash
# One second of free motion in each of eight triangle mesh scenes.
# Use the shared, single-precision Chrono_core build described by mesh-box.sh.
#   bash src/tests/rust/mesh-flight.sh BUILD OUT [runtime|-] [mode]
# With a packaged Wasm runtime, also run mesh-flight-wasm.mjs in the output directory.
# Use - to skip Wasm. Choose separate output directories for each variant.
# Single triangle: no mode (mu=0), --slide (mu=1/32), --friction (mu=0.5).
# Two triangles: --seam, --seam-slide and --seam-friction use the same values.
#
# flight.csv records both ends of each 1/256 s step. Quaternions use wxyz,
# velocities and contact points use world coordinates. A is the mesh, B the
# primitive. J projects the impulse on the contact normal, Jz on world +Z.
# In seam mode the two contact groups follow Chrono's reporting order and
# J is the magnitude of the net impulse. Unused contact groups contain zeros.
set -euo pipefail
if (( $# > 4 )) || [[ "${3:-}" == --* || ! "${4:-}" =~ ^(--friction|--slide|--seam(-friction|-slide)?)?$ ]]; then
    echo "Usage: bash mesh-flight.sh BUILD OUT [RUNTIME|-] [--friction|--slide|--seam|--seam-slide|--seam-friction]" >&2
    exit 2
fi
options=()
if [[ -n "${4:-}" ]]; then options+=("$4"); fi
build=$(realpath "${1:?Provide a configured Chrono_core build directory}")
mkdir -p "${2:?Provide a scratch output directory}"
out=$(realpath "$2")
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
cat > "$out/mesh-flight.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

using namespace chrono;
using V = ChVector3d;
constexpr double dt = 1. / 256.;
static_assert(sizeof(cbtScalar) == 4, "This test requires single-precision Bullet");

struct Hit {
    V a = VNULL, b = VNULL, normal = VNULL;
    double gap = 0;
};

struct Report : ChContactContainer::ReportContactCallback {
    ChBody* body;
    double friction;
    int count = 0;
    Hit hits[2];

    Report(ChBody* p, double mu) : body(p), friction(mu) {}

    bool OnReportContact(const V& p, const V& q, const ChMatrix33<>& plane,
                         double d, double, const V& reaction, const V&,
                         ChContactable* A, ChContactable* B, int) override {
        if ((A != body && B != body) || count >= 2)
            throw std::runtime_error("Unexpected contact pair or count");
        // Chrono reports force in each contact frame, with X along the normal.
        // Check each impulse individually even when the two normals differ.
        const double normal = dt * reaction.x();
        const double tangent = dt * std::hypot(reaction.y(), reaction.z());
        if (!(normal >= -1e-9 && tangent <= friction * normal + 1e-9))
            throw std::runtime_error("Contact impulse outside friction cone");
        auto& hit = hits[count++];
        hit.normal = (B == body ? 1. : -1.) * plane.GetAxisX();
        hit.a = B == body ? p : q;
        hit.b = B == body ? q : p;
        hit.gap = d;
        return true;
    }
};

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

void run(bool cylinder, bool reverse, double envelope, double friction, bool seam) {
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    const V gravity(0, 0, -9.81);
    sys.SetGravitationalAcceleration(gravity);
    sys.SetMaxPenetrationRecoverySpeed(8.);
    sys.SetSolverType(ChSolver::Type::BARZILAIBORWEIN);
    auto solver = sys.GetSolver()->AsIterative();
    solver->EnableDiagonalPreconditioner(false);
    solver->SetMaxIterations(300);
    solver->SetTolerance(1e-11);
    auto material = std::make_shared<ChContactMaterialNSC>();
    material->SetFriction(friction);
    material->SetRestitution(0);

    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}};
    mesh->GetIndicesVertices() = {{0, 1, 2}};
    if (seam) {
        mesh->GetCoordsVertices().push_back({2, 2, 0});
        mesh->GetIndicesVertices().push_back({1, 3, 2});
    }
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

    // The initial gap is measured above the swept physical surface.
    const double start = seam ? 1. : 0.5;
    body->SetPos({start, start, (cylinder ? 0.25 : 0.1875) + 1. / 32. + 0.0625});
    body->SetPosDt({0.25, seam ? -0.25 : 0., 0});
    sys.AddBody(reverse ? body : floor);
    sys.AddBody(reverse ? floor : body);

    int at_limit = 0;
    for (int step = 0; step < 256; ++step) {
        std::cout << cylinder << ',' << reverse << ',' << envelope << ',' << step;
        state(*body);
        const auto velocity = body->GetPosDt();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Integration failed");
        if (solver->GetIterations() == 300)
            ++at_limit;
        state(*body);
        auto report = std::make_shared<Report>(body.get(), friction);
        sys.GetContactContainer()->ReportAllContacts(report);
        const int groups = seam ? 2 : 1;
        if (report->count > groups)
            throw std::runtime_error("More contacts than triangles");
        std::cout << ',' << report->count;
        for (int i = 0; i < groups; ++i) {
            const auto& hit = report->hits[i];
            std::cout << ',' << hit.gap;
            xyz(hit.a);
            xyz(hit.b);
            xyz(hit.normal);
        }
        const V impulse = dt * body->GetContactForce();
        const V momentum = body->GetMass() * (body->GetPosDt() - velocity - dt * gravity);
        if (!((momentum - impulse).Length() < 1e-9))
            throw std::runtime_error("Contact impulse failed momentum check");
        const double j = seam ? impulse.Length() : impulse.Dot(report->hits[0].normal);
        std::cout << ',' << j << ',' << impulse.z() << '\n';
    }
    if (seam && friction > 0)
        std::cerr << "C++ cylinder=" << cylinder << " reverse=" << reverse << " envelope=" << envelope
                  << " steps at iteration limit=" << at_limit << '\n';
}

int main(int argc, char** argv) {
    const std::string_view mode = argc == 2 ? argv[1] : "";
    const bool seam = mode == "--seam" || mode == "--seam-slide" || mode == "--seam-friction";
    const bool slide = mode == "--slide" || mode == "--seam-slide";
    const bool grip = mode == "--friction" || mode == "--seam-friction";
    if (argc > 2 || (!mode.empty() && !slide && !grip && !seam))
        throw std::runtime_error("Unknown mesh flight mode");
    const double friction = slide ? 1. / 32 : grip ? 0.5 : 0.;
    std::cout << std::setprecision(17) << "cylinder,reverse,envelope,step";
    for (auto phase : {"pre", "post"})
        for (auto field : {"x", "y", "z", "qw", "qx", "qy", "qz", "vx", "vy", "vz", "wx", "wy", "wz"})
            std::cout << ',' << phase << '_' << field;
    std::cout << ",count,depth,ax,ay,az,bx,by,bz,nx,ny,nz";
    if (seam)
        std::cout << ",depth2,ax2,ay2,az2,bx2,by2,bz2,nx2,ny2,nz2";
    std::cout << ",J,Jz\n";
    for (bool cylinder : {false, true})
        for (bool reverse : {false, true})
            for (double envelope : {0., 1. / 64})
                run(cylinder, reverse, envelope, friction, seam);
}
CPP

"${CXX:-$compiler}" -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-flight.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-flight"
"$out/mesh-flight" "${options[@]}" > "$out/flight.csv"
if [[ "${3:--}" != - ]]; then
    runtime=$(realpath "$3")
    script=$(realpath "$(dirname "$0")/mesh-flight-wasm.mjs")
    (cd "$out" && node "$script" "$runtime" flight.csv "${options[@]}")
fi
