#!/usr/bin/env bash
# Drop two moving primitives onto a four-face fan and each other.
#   bash src/tests/rust/mesh-rounded-drop.sh BUILD OUT [--resistance|--mixed-resistance|--compliant|--cohesive|--mobile|--filtered]
# --resistance sets rolling and spinning friction to 1/128 m and 1/256 m
# respectively on both moving bodies and the floor.
# --mixed-resistance applies those coefficients to the floor and A only.
# --compliant adds damped linear and angular compliance to --resistance.
# --cohesive uses a tensile impulse of 1/256 N s per contact without angular resistance.
# --filtered puts both probes on the free mesh and excludes mutual contact.
# --mobile frees the floor with the same resistance as --resistance.
# Both free-floor modes add a third state after B and a third impulse after B's impulse.
# Same single-precision Bullet build as mesh-drop.sh. OUT/cpp.csv has
# no header. Each row records pair, friction, variant, zero-based
# step, post-step states of A then B (position, quaternion wxyz, velocity,
# world spin), total contact impulse on A and on B (xyz each), hit count
# and raw BB iterations for this solve (including empty steps).
# Each hit adds 12 fields in Chrono's reporting order. They are the lower
# and upper IDs, signed gap, lower point, upper point and normal from lower
# to upper, all from the beginning of the step. IDs always count from the
# floor (0) to the middle sphere or capsule (1) and the top primitive (2).
# Variants 0 and 1 insert layers 012 and 210. Filtered sphere-capsule
# adds 021, 102, 120, 201 then repeats all six with positive envelopes.
set -euo pipefail
if (( $# > 3 )) || [[ $# == 3 && $3 != --resistance && $3 != --mixed-resistance && $3 != --compliant && $3 != --cohesive && $3 != --mobile && $3 != --filtered ]]; then
    echo "Usage: bash mesh-rounded-drop.sh BUILD OUT [--resistance|--mixed-resistance|--compliant|--cohesive|--mobile|--filtered]" >&2
    exit 2
fi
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

cat > "$out/mesh-rounded-drop.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace chrono;
using V = ChVector3d;
static_assert(sizeof(cbtScalar) == 4, "This test requires single-precision Bullet");

constexpr double dt = 1. / 256.;
constexpr double rolling = 1. / 128.;
constexpr double spinning = 1. / 256.;
constexpr double cohesion = 1. / 256.;
enum class Mode { None, All, Mixed, Compliant, Cohesive, Mobile, Filtered };
using Stack = std::array<std::shared_ptr<ChBody>, 3>;

struct Hit {
    size_t lower, upper;
    double gap;
    V p, q, normal;
};

struct Report : ChContactContainer::ReportContactCallback {
    const Stack& stack;
    double friction;
    Mode mode;
    std::vector<Hit> hits;
    std::array<double, 2> impulses{};
    int rolls = 0, spins = 0;

    Report(const Stack& stack, double mu, Mode mode) : stack(stack), friction(mu), mode(mode) {}

    size_t index(ChContactable* body) const {
        for (size_t i = 0; i < stack.size(); ++i)
            if (stack[i].get() == body)
                return i;
        throw std::runtime_error("Unknown contact body");
    }

    bool OnReportContact(const V& p, const V& q, const ChMatrix33<>& plane, double gap, double,
                         const V& reaction, const V& torque, ChContactable* a, ChContactable* b, int) override {
        const size_t i = index(a), j = index(b);
        const bool floor = i == 0 || j == 0;
        const bool adjacent = i + 1 == j || j + 1 == i;
        if (i == j || !(mode == Mode::Filtered ? floor : adjacent))
            throw std::runtime_error("Unexpected contact pair");
        const double normal = dt * reaction.x();
        const double tangent = dt * std::hypot(reaction.y(), reaction.z());
        const double shifted = normal + (mode == Mode::Cohesive ? cohesion : 0.);
        if (!(shifted >= -1e-9 && tangent <= friction * shifted + 1e-9))
            throw std::runtime_error("Impulse outside friction cone");
        // The callback gives the direct couple in the contact frame,
        // before adding the moment of the force about either body.
        const bool resistance = mode == Mode::All || mode == Mode::Compliant || mode == Mode::Mobile ||
                                mode == Mode::Filtered || (mode == Mode::Mixed && floor);
        // Chrono reports ordinary NSC contacts before the rolling list.
        if (mode == Mode::Mixed && !floor && !hits.empty() && hits.back().lower == 0)
            throw std::runtime_error("Ordinary contact after rolling contact");
        const double roll = dt * std::hypot(torque.y(), torque.z());
        const double spin = dt * std::abs(torque.x());
        if (!(roll <= (resistance ? rolling * normal : 0.) + 1e-9 &&
              spin <= (resistance ? spinning * normal : 0.) + 1e-9))
            throw std::runtime_error("Contact couple outside rolling or spinning bound");
        rolls += roll > 1e-9;
        spins += spin > 1e-9;
        if (i < j)
            hits.push_back({i, j, gap, p, q, plane.GetAxisX()});
        else
            hits.push_back({j, i, gap, q, p, -plane.GetAxisX()});
        impulses[hits.back().upper - 1] += normal;
        return true;
    }
};

void xyz(const V& p) {
    std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z();
}

void run(const std::string& pair, double friction, int variant, Mode mode) {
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
    auto make_material = [friction, mode](bool resistance) {
        auto material = std::make_shared<ChContactMaterialNSC>();
        material->SetFriction(friction);
        material->SetRestitution(0);
        if (resistance) {
            material->SetRollingFriction(rolling);
            material->SetSpinningFriction(spinning);
        }
        if (mode == Mode::Cohesive)
            material->SetCohesion(cohesion);
        if (mode == Mode::Compliant) {
            material->SetCompliance(1. / 32768.);
            material->SetComplianceT(1. / 65536.);
            material->SetComplianceRolling(1. / 131072.);
            material->SetComplianceSpinning(1. / 262144.);
            material->SetDampingF(1. / 64.);
        }
        return material;
    };
    auto material = make_material(mode != Mode::None && mode != Mode::Cohesive);
    auto upper = mode == Mode::Mixed ? make_material(false) : material;

    auto mesh = std::make_shared<ChTriangleMeshConnected>();
    mesh->GetCoordsVertices() = {{0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {1, 1, 0}, {0.5, 0.5, 0}};
    mesh->GetIndicesVertices() = {{0, 1, 4}, {1, 3, 4}, {3, 2, 4}, {2, 0, 4}};
    auto floor = std::make_shared<ChBody>();
    const bool filtered = mode == Mode::Filtered;
    const bool mobile = mode == Mode::Mobile || filtered;
    floor->SetFixed(!mobile);
    if (mobile) {
        floor->SetMass(2.);
        floor->SetInertiaXX(V(1, 1, 1));
    }
    floor->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, !mobile, false, 1. / 32.));
    const bool padded = variant >= 6;
    floor->GetCollisionModel()->SetEnvelope(padded ? 1. / 512. : 0.);
    floor->EnableCollision(true);
    // Use the dimensions and margins of mesh-direct-rounded.sh and
    // mesh-direct-special.sh. All collision envelopes are zero.
    const auto split = pair.find('-');
    const bool capsule = pair.substr(0, split) == "capsule";
    const auto top = pair.substr(split + 1);
    auto a = std::make_shared<ChBody>();
    auto b = std::make_shared<ChBody>();
    if (capsule)
        a->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(material, 0.125, 0.375));
    else
        a->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(material, 0.125));
    if (top == "box" || top == "cylinder") {
        if (top == "box")
            b->AddCollisionShape(std::make_shared<ChCollisionShapeBox>(upper, V(0.5, 0.375, 0.5)));
        else
            b->AddCollisionShape(std::make_shared<ChCollisionShapeCylinder>(upper, 0.25, 0.5));
        b->GetCollisionModel()->SetSafeMargin(1. / 128.);
    } else if (top == "sphere") {
        b->AddCollisionShape(std::make_shared<ChCollisionShapeSphere>(upper, 0.1875));
    } else {
        b->AddCollisionShape(std::make_shared<ChCollisionShapeCapsule>(upper, 0.1875, 0.5));
    }
    for (const auto& body : {a, b}) {
        body->SetMass(2.);
        body->SetInertiaXX({1, 1, 1});
        body->GetCollisionModel()->SetEnvelope(padded ? 1. / 256. : 0.);
        if (filtered) {
            body->GetCollisionModel()->SetFamily(1);
            body->GetCollisionModel()->DisallowCollisionsWith(1);
        }
        body->EnableCollision(true);
    }

    // Both interfaces begin in shallow contact. Only the middle body
    // starts with lateral motion.
    const double half_a = capsule ? 0.3125 : 0.125;
    const double half_b = top == "sphere" ? 0.1875 : (top == "capsule" ? 0.4375 : 0.25);
    const double z = half_a + 1. / 32. - 1. / 1024.;
    a->SetPos({filtered ? 0.375 : 0.5, 0.5, z});
    a->SetPosDt({0.125, 0, -0.375});
    if (filtered)
        b->SetPos({0.625, 0.5, half_b + 1. / 32. - 1. / 1024.});
    else
        b->SetPos({0.5, 0.5, z + half_a + half_b - 1. / 1024.});
    b->SetPosDt({0, 0, -0.75});
    const Stack stack{floor, a, b};
    constexpr size_t orders[6][3] = {{0, 1, 2}, {2, 1, 0}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}};
    for (auto layer : orders[variant % 6])
        sys.AddBody(stack[layer]);

    std::vector<std::shared_ptr<ChBody>> movers{a, b};
    if (mobile)
        movers.push_back(floor);
    int simultaneous = 0, contacts = 0, at_limit = 0;
    int rolls = 0, spins = 0;
    for (int step = 0; step < 128; ++step) {
        const std::array<V, 3> before{a->GetPosDt(), b->GetPosDt(), floor->GetPosDt()};
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Integration failed");
        auto report = std::make_shared<Report>(stack, friction, mode);
        sys.GetContactContainer()->ReportAllContacts(report);
        rolls += report->rolls;
        spins += report->spins;
        if (report->impulses[0] > 1e-9 && report->impulses[1] > 1e-9)
            ++simultaneous;
        if (step == 0 && !simultaneous)
            throw std::runtime_error("Expected initial impulses at both interfaces");
        const auto iterations = solver->GetIterations();
        at_limit += iterations == 300;
        contacts += report->hits.size();
        std::cout << pair << ',' << friction << ',' << variant << ',' << step;
        for (const auto& body : movers) {
            xyz(body->GetPos());
            const auto& q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
        }
        V total = mobile ? V(0, 0, 0) : dt * floor->GetContactForce();
        for (size_t i = 0; i < movers.size(); ++i) {
            const auto& body = movers[i];
            const V impulse = dt * body->GetContactForce();
            const V momentum = body->GetMass() * (body->GetPosDt() - before[i] - dt * gravity);
            if (!((momentum - impulse).Length() < 1e-9))
                throw std::runtime_error("Contact impulse failed momentum check");
            total += impulse;
            xyz(impulse);
        }
        if (!(total.Length() < 1e-9))
            throw std::runtime_error("Unbalanced contact impulses");
        std::cout << ',' << report->hits.size() << ',' << iterations;
        for (const auto& hit : report->hits) {
            std::cout << ',' << hit.lower << ',' << hit.upper << ',' << hit.gap;
            xyz(hit.p);
            xyz(hit.q);
            xyz(hit.normal);
        }
        std::cout << '\n';
    }
    std::cerr << "C++ " << pair << " mu=" << friction << " variant=" << variant << " contacts=" << contacts
              << " simultaneous=" << simultaneous << " steps at iteration limit=" << at_limit;
    if (mode != Mode::None && mode != Mode::Cohesive)
        std::cerr << " rolling=" << rolls << " spinning=" << spins;
    std::cerr << '\n';
}

int main(int argc, char** argv) {
    Mode mode = Mode::None;
    if (argc == 2 && std::string(argv[1]) == "--resistance")
        mode = Mode::All;
    else if (argc == 2 && std::string(argv[1]) == "--mixed-resistance")
        mode = Mode::Mixed;
    else if (argc == 2 && std::string(argv[1]) == "--compliant")
        mode = Mode::Compliant;
    else if (argc == 2 && std::string(argv[1]) == "--cohesive")
        mode = Mode::Cohesive;
    else if (argc == 2 && std::string(argv[1]) == "--mobile")
        mode = Mode::Mobile;
    else if (argc == 2 && std::string(argv[1]) == "--filtered")
        mode = Mode::Filtered;
    else if (argc != 1)
        throw std::runtime_error("Expected [--resistance|--mixed-resistance|--compliant|--cohesive|--mobile|--filtered]");
    std::cout << std::setprecision(17);
    for (auto pair : {"sphere-box", "sphere-cylinder", "capsule-cylinder", "sphere-sphere", "sphere-capsule",
                      "capsule-capsule", "capsule-box"})
        for (double friction : {0., 0.5})
            for (int variant = 0; variant < (mode == Mode::Filtered && std::string(pair) == "sphere-capsule" ? 12 : 2); ++variant)
                run(pair, friction, variant, mode);
}
CPP

"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-rounded-drop.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-rounded-drop"
"$out/mesh-rounded-drop" "${@:3}" > "$out/cpp.csv"
