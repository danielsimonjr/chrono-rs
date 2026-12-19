#!/usr/bin/env bash
# Collide connected meshes with a single-precision Bullet build.
#   bash src/tests/rust/mesh-drop.sh BUILD OUT [MODE]
# --seam starts the moving triangle across the shared edge of two floor faces.
# --fixed-append steps two fixed floors once before adding a touching mover.
# The reverse flag swaps only the floor insertion order in this mode.
# --split-floor gives each of those faces its own fixed body and independent edges.
# --split-reversed inserts those fixed bodies in the opposite order.
# --wide-floor and --wide-reversed move the far corner of the second face to (3, 2.5, 0).
# --offset-floor and --offset-reversed put that corner at (2.25, 2, 0).
# --raised-floor and --raised-reversed lift the original second face by 1/64 m.
# --square drops a two-face plate on the same split floor.
# --tilt rotates the two-face plate 0.08 radians around Y before release.
# --fan drops a single triangle on four floor faces sharing a center vertex.
# --fan-bodies gives each fan face its own fixed body.
# --fan-bodies-reversed inserts those four bodies in reverse face order.
# --fan-bodies-crossing and --fan-bodies-crossing-reversed use the --crossing launch
# with those same two orders of independent fan bodies.
# --offset-fan shifts that vertex by 1/64 m along X and swaps the last two faces.
# --crossing starts the triangle at X=0.5 m moving across the centered fan at 1 m/s.
# --plate-crossing sends the two-face plate across the same fan at 1 m/s.
# --double-fan splits the crossing plate into four faces around its center.
# --tilted-fan rotates that plate by 0.12 radians around X then 0.08 around Y.
# --edge-crossing sends the two-face plate along a 0.125 m wide strip at 1 m/s.
# --edge-envelope adds a 1/128 m collision envelope to both strip and plate.
# --bare-floor removes the strip's 1/32 m sweep from --edge-crossing.
# --bare-plate removes the plate's 1/32 m sweep from --edge-crossing.
# --bare-envelope removes both sweeps and keeps the 1/128 m envelopes.
# --bare-crossing removes both sweeps and envelopes, so the plate falls through.
# --parallel-crossing widens the strip to match the 0.25 m plate width.
# --shallow-crossing adds 1/1024 radian of yaw on this wider strip.
# --micro-crossing reduces that yaw to 1/1048576 radian.
# --dual drops two triangles side by side onto the same large floor.
# --dual-split drops both across the seam between two independent floors.
# --dual-append warms up --dual-split for 32 steps with only the first mover.
# Step 0 is the first step after the second mover joins, always last in body order.
# The -late variants of these three modes raise the second launch point by 1/32 m.
# --impact sends two triangles toward each other at 0.375 m/s each in zero gravity.
# --impact-edge uses two crossing outlines instead of one inside the other.
# --impact-spin and --impact-edge-spin give the bodies opposite 0.5 rad/s spins.
# --plates repeats the impact with two rectangular plates split on opposite diagonals.
# --plates-offset shifts the upper plate by 1/8 m along X.
# --plates-spin and --plates-offset-spin give the corresponding plates opposite spins.
# --stack sends both triangles down toward a larger fixed triangle in zero gravity.
# --stack-spin adds opposite spins. --stack-gravity and --stack-gravity-spin
# repeat those cases with gravity to exercise repeated collisions.
# --stack-append and --stack-append-spin add the top triangle after 32 gravity steps.
# --mixed, --mixed-spin, --mixed-gravity and --mixed-gravity-spin repeat the
# stack cases with a fixed two-face floor. One vertex starts over its diagonal.
# --mixed-late, --mixed-late-spin, --mixed-late-gravity and --mixed-late-gravity-spin
# start the upper triangle at Z=0.5 m so the lower pair collides first.
# --interleaved and --interleaved-spin launch both triangles at 5 m/s along X
# under gravity. They cross a floor seam as the upper triangle hits the middle one.
# --fan-stack and --fan-stack-spin drop the two triangles onto a four-face fan.
# --fan-stack-crossing and --fan-stack-crossing-spin start them at X=-0.6875 m
# with a horizontal velocity of 1.375 m/s.
# --plate-stack, --plate-stack-spin, --plate-stack-crossing and --plate-stack-crossing-spin
# repeat those cases with a two-face plate between the floor and upper triangle.
# --trio and --trio-spin release the stationary base of the zero-gravity stack.
# --trio-late and --trio-late-spin raise the top triangle by 1/32 m.
# --trio-floor and --trio-floor-spin drop all three onto a larger fixed triangle.
# --trio-append and --trio-append-spin add the top triangle after 32 warm-up steps.
# Reverse insertion applies only to the three bodies present during warm-up.
# drop.csv has no header. Each row contains
#   friction, reverse insertion, zero-based step, post-step position (3),
#   orientation (wxyz), velocity (3), world spin (3), hit count, BB iterations,
#   then one group per hit in Chrono's reporting order.
# Each group is the pre-step signed gap, floor point (3), moving point (3)
# and normal from floor to moving body (3), independent of insertion order.
# Dual runs record both 13-value states before the hit count and prefix each
# hit with zero-based moving and floor indices, independent of insertion order.
# The --impact and --plates variants record lower and upper states and prefix
# hits with their indices 0,1. Points and normals always run from lower to upper.
# The --stack, --mixed, --interleaved, --fan-stack and --plate-stack variants
# record middle and top states. Hit indices are 0,1 for floor to middle or 1,2
# for middle to top.
# Trio runs record all three moving states from bottom to top. Hit IDs count
# from the lowest triangle, including the fixed floor when present.
set -euo pipefail
modes='fixed-append|seam|split-floor|split-reversed|square|tilt|fan|offset-fan|crossing|plate-crossing|double-fan|tilted-fan'
modes+='|fan-bodies|fan-bodies-reversed'
modes+='|fan-bodies-crossing|fan-bodies-crossing-reversed'
modes+='|wide-floor|wide-reversed|offset-floor|offset-reversed|raised-floor|raised-reversed'
modes+='|edge-crossing|edge-envelope'
modes+='|bare-floor|bare-plate|bare-envelope|bare-crossing'
modes+='|parallel-crossing|shallow-crossing|micro-crossing'
modes+='|dual|dual-late|dual-split|dual-split-late'
modes+='|dual-append|dual-append-late'
modes+='|impact|impact-spin|impact-edge|impact-edge-spin'
modes+='|plates|plates-spin|plates-offset|plates-offset-spin'
modes+='|stack|stack-spin|stack-gravity|stack-gravity-spin|stack-append|stack-append-spin'
modes+='|mixed|mixed-spin|mixed-gravity|mixed-gravity-spin'
modes+='|mixed-late|mixed-late-spin|mixed-late-gravity|mixed-late-gravity-spin'
modes+='|interleaved|interleaved-spin'
modes+='|fan-stack|fan-stack-spin|fan-stack-crossing|fan-stack-crossing-spin'
modes+='|plate-stack|plate-stack-spin|plate-stack-crossing|plate-stack-crossing-spin'
modes+='|trio|trio-spin|trio-late|trio-late-spin|trio-floor|trio-floor-spin'
modes+='|trio-append|trio-append-spin'
if (( $# > 3 )) || [[ $# == 3 && ! $3 =~ ^--($modes)$ ]]; then
    echo "Usage: bash mesh-drop.sh BUILD OUT [--${modes//|/|--}]" >&2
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
cat > "$out/mesh-drop.cpp" <<'CPP'
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/core/ChRotation.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainer.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include "chrono/physics/ChSystemNSC.h"
#include "BulletCollision/NarrowPhaseCollision/cbtPersistentManifold.h"
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>
#include <vector>

using namespace chrono;
using V = ChVector3d;
using Bodies = std::vector<std::shared_ptr<ChBody>>;
constexpr double dt = 1. / 256.;
static_assert(sizeof(cbtScalar) == 4, "This test requires single-precision Bullet");

struct Hit {
    size_t upper_id, lower_id;
    double gap;
    V lower, upper, normal;
};

struct Report : ChContactContainer::ReportContactCallback {
    const Bodies& upper;
    const Bodies& lower;
    double friction;
    size_t max_hits;
    bool adjacent;
    std::vector<Hit> hits;

    Report(const Bodies& bottom, const Bodies& top, double mu, size_t limit, bool stack)
        : upper(top), lower(bottom), friction(mu), max_hits(limit), adjacent(stack) {}

    static size_t index(const Bodies& bodies, ChContactable* object) {
        for (size_t i = 0; i < bodies.size(); ++i)
            if (bodies[i].get() == object)
                return i;
        return bodies.size();
    }

    bool OnReportContact(const V& p, const V& q, const ChMatrix33<>& plane,
                         double d, double, const V& reaction, const V&,
                         ChContactable* a, ChContactable* b, int) override {
        const size_t upper_id_b = index(upper, b);
        // Interior triangles can play either role. Only adjacent layers should collide.
        const bool upper_second = upper_id_b < upper.size() && (!adjacent || index(lower, a) == upper_id_b);
        const size_t upper_id = upper_second ? upper_id_b : index(upper, a);
        const size_t lower_id = index(lower, upper_second ? a : b);
        if (upper_id == upper.size() || lower_id == lower.size() || hits.size() >= max_hits ||
            (adjacent && upper_id != lower_id))
            throw std::runtime_error("Unexpected triangle pair or manifold size");
        const double normal = dt * reaction.x();
        const double tangent = dt * std::hypot(reaction.y(), reaction.z());
        if (!(normal >= -1e-9 && tangent <= friction * normal + 1e-9))
            throw std::runtime_error("Impulse outside friction cone");
        if (upper_second)
            hits.push_back({upper_id, lower_id, d, p, q, plane.GetAxisX()});
        else
            hits.push_back({upper_id, lower_id, d, q, p, -plane.GetAxisX()});
        return true;
    }
};

std::shared_ptr<ChBody> mesh_body(std::shared_ptr<ChContactMaterialNSC> material, bool fixed,
                                  std::shared_ptr<ChTriangleMeshConnected> mesh, double envelope, double sweep) {
    auto body = std::make_shared<ChBody>();
    body->SetFixed(fixed);
    body->AddCollisionShape(std::make_shared<ChCollisionShapeTriangleMesh>(material, mesh, fixed, false, sweep));
    body->GetCollisionModel()->SetEnvelope(envelope);
    body->EnableCollision(true);
    return body;
}

void xyz(const V& v) {
    std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

void run(double friction, bool reverse, std::string_view mode) {
    const bool fan_plate = mode == "--double-fan" || mode == "--tilted-fan";
    const bool crossing_fan = mode == "--fan-bodies-crossing" || mode == "--fan-bodies-crossing-reversed";
    const bool separate_fan = crossing_fan || mode == "--fan-bodies" || mode == "--fan-bodies-reversed";
    const bool both_bare = mode == "--bare-envelope" || mode == "--bare-crossing";
    const bool bare_floor = both_bare || mode == "--bare-floor";
    const bool bare_plate = both_bare || mode == "--bare-plate";
    const bool equal_width =
        mode == "--parallel-crossing" || mode == "--shallow-crossing" || mode == "--micro-crossing";
    const bool strip =
        equal_width || bare_floor || bare_plate || mode == "--edge-crossing" || mode == "--edge-envelope";
    const bool crossing_plate = fan_plate || mode == "--plate-crossing" || strip;
    const bool plates_offset = mode == "--plates-offset" || mode == "--plates-offset-spin";
    const bool plates = plates_offset || mode == "--plates" || mode == "--plates-spin";
    const bool square = crossing_plate || plates || mode == "--square" || mode == "--tilt";
    const bool fixed_append = mode == "--fixed-append";
    const bool dual_append = mode == "--dual-append" || mode == "--dual-append-late";
    const bool dual_split = dual_append || mode == "--dual-split" || mode == "--dual-split-late";
    const bool dual = dual_split || mode == "--dual" || mode == "--dual-late";
    const bool edge = mode == "--impact-edge" || mode == "--impact-edge-spin";
    const bool impact = edge || plates || mode == "--impact-spin" || mode == "--impact";
    const bool trio_late = mode == "--trio-late" || mode == "--trio-late-spin";
    const bool trio_append = mode == "--trio-append" || mode == "--trio-append-spin";
    const bool trio_floor = trio_append || mode == "--trio-floor" || mode == "--trio-floor-spin";
    const bool trio = trio_floor || trio_late || mode == "--trio" || mode == "--trio-spin";
    const bool interleaved = mode == "--interleaved" || mode == "--interleaved-spin";
    const bool plate_stack_crossing = mode == "--plate-stack-crossing" || mode == "--plate-stack-crossing-spin";
    const bool plate_stack = plate_stack_crossing || mode == "--plate-stack" || mode == "--plate-stack-spin";
    const bool fan_stack_crossing =
        plate_stack_crossing || mode == "--fan-stack-crossing" || mode == "--fan-stack-crossing-spin";
    const bool fan_stack = plate_stack || fan_stack_crossing || mode == "--fan-stack" || mode == "--fan-stack-spin";
    const bool late_gravity = interleaved || mode == "--mixed-late-gravity" || mode == "--mixed-late-gravity-spin";
    const bool mixed_late = late_gravity || mode == "--mixed-late" || mode == "--mixed-late-spin";
    const bool mixed_gravity = fan_stack || late_gravity || mode == "--mixed-gravity" || mode == "--mixed-gravity-spin";
    const bool mixed = mixed_late || mixed_gravity || mode == "--mixed" || mode == "--mixed-spin";
    const bool stack_append = mode == "--stack-append" || mode == "--stack-append-spin";
    const bool stack_gravity =
        stack_append || trio_floor || mixed_gravity || mode == "--stack-gravity" || mode == "--stack-gravity-spin";
    const bool stack = trio || mixed || stack_gravity || mode == "--stack" || mode == "--stack-spin";
    const bool spin = mode == "--impact-spin" || mode == "--impact-edge-spin" ||
                      mode == "--plates-spin" || mode == "--plates-offset-spin" ||
                      mode == "--stack-spin" || mode == "--stack-gravity-spin" || mode == "--stack-append-spin" ||
                      mode == "--mixed-spin" || mode == "--mixed-gravity-spin" ||
                      mode == "--mixed-late-spin" || mode == "--mixed-late-gravity-spin" ||
                      mode == "--interleaved-spin" ||
                      mode == "--fan-stack-spin" || mode == "--fan-stack-crossing-spin" ||
                      mode == "--plate-stack-spin" || mode == "--plate-stack-crossing-spin" ||
                      mode == "--trio-spin" || mode == "--trio-late-spin" || mode == "--trio-floor-spin" ||
                      mode == "--trio-append-spin";
    const bool seam = !mode.empty() && !dual && !impact && !stack;
    const bool crossing = crossing_plate || crossing_fan || mode == "--crossing";
    ChSystemNSC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    const V gravity(0, 0, impact || (stack && !stack_gravity) ? 0. : -9.81);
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

    auto ground = std::make_shared<ChTriangleMeshConnected>();
    std::shared_ptr<ChTriangleMeshConnected> second;
    const bool wide = mode == "--wide-floor" || mode == "--wide-reversed";
    const bool offset_floor = mode == "--offset-floor" || mode == "--offset-reversed";
    const bool raised = mode == "--raised-floor" || mode == "--raised-reversed";
    if (mixed) {
        if (interleaved)
            ground->GetCoordsVertices() = {{-2, 0, 0}, {1.5, -2, 0}, {1.5, 2, 0}, {2, 0, 0}};
        else
            ground->GetCoordsVertices() = {{-1.25, -0.625, 0}, {1.25, -0.625, 0}, {-1.25, 0.625, 0}, {1.25, 0.625, 0}};
        if (fan_stack) {
            ground->GetCoordsVertices().push_back({0, 0, 0});
            ground->GetIndicesVertices() = {{0, 1, 4}, {1, 3, 4}, {3, 2, 4}, {2, 0, 4}};
        } else {
            ground->GetIndicesVertices() = {{0, 1, 2}, {1, 3, 2}};
        }
    } else if (stack) {
        ground->AddTriangle({-1, -0.5, 0}, {1, -0.5, 0}, {0, 1, 0});
    } else if (plates) {
        ground->GetCoordsVertices() = {{-0.5, -0.25, 0}, {0.5, -0.25, 0}, {-0.5, 0.25, 0}, {0.5, 0.25, 0}};
        ground->GetIndicesVertices() = {{0, 1, 2}, {1, 3, 2}};
    } else if (impact) {
        if (edge)
            ground->AddTriangle({-0.25, 0.125, 0}, {0, -0.25, 0}, {0.25, 0.125, 0});
        else
            ground->AddTriangle({-0.5, -0.25, 0}, {0.5, -0.25, 0}, {0, 0.5, 0});
    } else if (fixed_append || dual_split || wide || offset_floor || raised || mode == "--split-floor" || mode == "--split-reversed") {
        ground->AddTriangle({0, 0, 0}, {2, 0, 0}, {0, 2, 0});
        second = std::make_shared<ChTriangleMeshConnected>();
        const double z = raised ? 1. / 64. : 0.;
        const V corner = wide ? V(3, 2.5, z) : V(offset_floor ? 2.25 : 2., 2, z);
        second->AddTriangle({2, 0, z}, corner, {0, 2, z});
        if (mode == "--split-reversed" || mode == "--wide-reversed" || mode == "--offset-reversed" ||
            mode == "--raised-reversed")
            ground.swap(second);
    } else if (strip) {
        const double dy = equal_width ? 0.125 : 0.0625;
        ground->GetCoordsVertices() = {{0, 1 - dy, 0}, {2, 1 - dy, 0}, {0, 1 + dy, 0}, {2, 1 + dy, 0}};
        ground->GetIndicesVertices() = {{0, 1, 2}, {1, 3, 2}};
    } else if (seam) {
        ground->GetCoordsVertices() = {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}, {2, 2, 0}};
        if (separate_fan || mode == "--fan" || mode == "--offset-fan" || crossing) {
            const bool offset = mode == "--offset-fan";
            ground->GetCoordsVertices().push_back({offset ? 1.015625 : 1., 1, 0});
            auto& faces = ground->GetIndicesVertices();
            faces = {{0, 1, 4}, {1, 3, 4}, {3, 2, 4}, {2, 0, 4}};
            if (offset)
                std::swap(faces[2], faces[3]);
        } else {
            ground->GetIndicesVertices() = {{0, 1, 2}, {1, 3, 2}};
        }
    } else {
        ground->AddTriangle({0, 0, 0}, {4, 0, 0}, {0, 4, 0});
    }
    auto plate = std::make_shared<ChTriangleMeshConnected>();
    if (square) {
        plate->GetCoordsVertices() = {{-0.25, -0.125, 0}, {-0.25, 0.125, 0}, {0.25, 0.125, 0}, {0.25, -0.125, 0}};
        if (fan_plate) {
            plate->GetCoordsVertices().push_back({0, 0, 0});
            plate->GetIndicesVertices() = {{0, 1, 4}, {1, 2, 4}, {2, 3, 4}, {3, 0, 4}};
        } else {
            plate->GetIndicesVertices() = {{0, 1, 2}, {0, 2, 3}};
        }
    } else {
        plate->AddTriangle({-0.25, -0.125, 0}, {0, 0.25, 0}, {0.25, -0.125, 0});
    }
    const auto floor_faces = ground->GetIndicesVertices().size() + (second ? second->GetIndicesVertices().size() : 0);
    const double envelope = (mode == "--edge-envelope" || mode == "--bare-envelope") ? 1. / 128. : 0.;
    auto make_mover = [&](std::shared_ptr<ChTriangleMeshConnected> shape, const V& position, const V& velocity) {
        auto body = mesh_body(material, false, shape, envelope, bare_plate ? 0. : 1. / 32.);
        body->SetMass(2.);
        body->SetInertiaXX({1, 1, 1});
        body->SetPos(position);
        body->SetPosDt(velocity);
        return body;
    };
    Bodies lower;
    if (trio) {
        lower.push_back(make_mover(ground, {0, 0, 0}, {0, 0, 0}));
    } else if (impact) {
        lower.push_back(make_mover(ground, {0, 0, -1. / 16.}, {0, 0, 0.375}));
        if (spin)
            lower.front()->SetAngVelParent({0, 0, 0.5});
    } else if (separate_fan) {
        const auto& vertices = ground->GetCoordsVertices();
        for (const auto& face : ground->GetIndicesVertices()) {
            auto triangle = std::make_shared<ChTriangleMeshConnected>();
            triangle->AddTriangle(vertices[face.x()], vertices[face.y()], vertices[face.z()]);
            lower.push_back(mesh_body(material, true, triangle, envelope, 1. / 32.));
        }
        if (mode == "--fan-bodies-reversed" || mode == "--fan-bodies-crossing-reversed")
            std::reverse(lower.begin(), lower.end());
    } else {
        lower.push_back(mesh_body(material, true, ground, envelope, bare_floor ? 0. : 1. / 32.));
        if (second)
            lower.push_back(mesh_body(material, true, second, envelope, 1. / 32.));
    }
    auto second_mover = [&] {
        const bool late = mode == "--dual-late" || mode == "--dual-split-late" || mode == "--dual-append-late";
        const V start(1.25, 0.625, late ? 0.15625 : 0.125);
        return make_mover(std::make_shared<ChTriangleMeshConnected>(*plate), start, {0.25, 0, 0});
    };
    Bodies upper;
    size_t middle_faces = 0;
    if (stack) {
        auto middle = std::make_shared<ChTriangleMeshConnected>();
        if (plate_stack) {
            // The middle plate must face upward to support the smaller triangle.
            middle->GetCoordsVertices() = {{-0.5, -0.25, 0}, {-0.5, 0.25, 0}, {0.5, 0.25, 0}, {0.5, -0.25, 0}};
            middle->GetIndicesVertices() = {{0, 2, 1}, {0, 3, 2}};
        } else {
            middle->AddTriangle({-0.5, -0.25, 0}, {0.5, -0.25, 0}, {0, 0.5, 0});
        }
        middle_faces = middle->GetIndicesVertices().size();
        const double x = fan_stack_crossing ? -0.6875 : 0.;
        const double vx = fan_stack_crossing ? 1.375 : (interleaved ? 5. : 0.);
        const double top_z = mixed_late ? 0.5 : (trio_late ? 0.21875 : 0.1875);
        upper.push_back(make_mover(middle, {x, 0, 0.09375}, {vx, 0, -0.375}));
        upper.push_back(make_mover(plate, {x, 0, top_z}, {vx, 0, -0.75}));
        if (spin) {
            upper[0]->SetAngVelParent({0, 0, 0.5});
            upper[1]->SetAngVelParent({0, 0, -0.5});
        }
    } else if (impact) {
        upper.push_back(make_mover(plate, {plates_offset ? 0.125 : 0., 0, 1. / 16.}, {0, 0, -0.375}));
        if (spin)
            upper.front()->SetAngVelParent({0, 0, -0.5});
    } else if (dual) {
        upper.push_back(make_mover(plate, {0.5, 1.375, 0.125}, {0.25, 0, 0}));
        if (!dual_append)
            upper.push_back(second_mover());
    } else {
        const V start = seam ? V(crossing ? 0.5 : 0.875, 1, fixed_append ? 0.0625 : 0.125) : V(0.75, 0.75, 0.125);
        upper.push_back(make_mover(plate, start, {crossing ? 1. : 0.25, 0, 0}));
    }
    if (equal_width) {
        double yaw = 0;
        if (mode == "--shallow-crossing")
            yaw = 1. / 1024.;
        if (mode == "--micro-crossing")
            yaw = 1. / 1048576.;
        upper.front()->SetRot(QuatFromAngleZ(yaw));
    } else if (mode == "--tilted-fan")
        upper.front()->SetRot(QuatFromAngleY(0.08) * QuatFromAngleX(0.12));
    else if (mode == "--tilt")
        upper.front()->SetRot(QuatFromAngleY(0.08));
    if (stack) {
        Bodies layers = {lower.front(), upper[0], upper[1]};
        if (trio_floor) {
            auto floor = std::make_shared<ChTriangleMeshConnected>();
            floor->AddTriangle({-2, -1, 0}, {2, -1, 0}, {0, 2, 0});
            auto support = mesh_body(material, true, floor, envelope, 1. / 32.);
            support->SetPos({0, 0, -0.09375});
            layers.insert(layers.begin(), support);
        }
        const size_t initial_layers = layers.size() - (trio_append || stack_append ? 1 : 0);
        for (size_t i = 0; i < initial_layers; ++i)
            sys.AddBody(layers[reverse ? initial_layers - 1 - i : i]);
        // Each supported contact pairs lower[i] with upper[i].
        lower.assign(layers.begin(), layers.end() - 1);
        upper.assign(layers.begin() + 1, layers.end());
    } else if (fixed_append) {
        sys.AddBody(lower[reverse ? 1 : 0]);
        sys.AddBody(lower[reverse ? 0 : 1]);
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Fixed-only warm-up failed");
        sys.AddBody(upper.front());
        sys.GetCollisionSystem()->BindItem(upper.front());
    } else {
        for (const auto& body : reverse ? upper : lower)
            sys.AddBody(body);
        for (const auto& body : reverse ? lower : upper)
            sys.AddBody(body);
    }

    if (dual_append || trio_append || stack_append) {
        for (int i = 0; i < 32; ++i)
            if (!sys.DoStepDynamics(dt))
                throw std::runtime_error("Warm-up failed");
        if (dual_append)
            upper.push_back(second_mover());
        sys.AddBody(upper.back());
        // The collision system already initialized during warm-up.
        sys.GetCollisionSystem()->BindItem(upper.back());
    }
    Bodies movers = upper;
    if (impact || (trio && !trio_floor))
        movers.insert(movers.begin(), lower.front());
    // Count adjacent face pairs, including the extra support under a three-body drop.
    const auto top_faces = plate->GetIndicesVertices().size();
    const auto face_pairs = stack ? (floor_faces + top_faces) * middle_faces + (trio_floor ? 1 : 0)
                                  : floor_faces * top_faces * upper.size();
    int contacts = 0, at_limit = 0;
    std::vector<V> velocity(movers.size());
    for (int step = 0; step < 256; ++step) {
        for (size_t i = 0; i < movers.size(); ++i)
            velocity[i] = movers[i]->GetPosDt();
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("Integration failed");
        auto report = std::make_shared<Report>(lower, upper, friction, 4 * face_pairs, stack);
        sys.GetContactContainer()->ReportAllContacts(report);
        for (size_t i = 0; i < movers.size(); ++i) {
            const auto& body = movers[i];
            const V impulse = dt * body->GetContactForce();
            const V momentum = body->GetMass() * (body->GetPosDt() - velocity[i] - dt * gravity);
            if (!((momentum - impulse).Length() < 1e-9))
                throw std::runtime_error("Contact impulse failed momentum check");
        }
        if (impact && !((movers[0]->GetPosDt() + movers[1]->GetPosDt()).Length() < 1e-10))
            throw std::runtime_error("Impact changed total linear momentum");
        if (stack) {
            auto total = lower.front()->GetContactForce();
            for (const auto& body : upper)
                total += body->GetContactForce();
            if (!(dt * total.Length() < 1e-9))
                throw std::runtime_error("Stack contact impulses do not balance");
            if (trio && !trio_floor) {
                const V sum = movers[0]->GetPosDt() + movers[1]->GetPosDt() + movers[2]->GetPosDt();
                if (!((sum - V(0, 0, -1.125)).Length() < 1e-10))
                    throw std::runtime_error("Free stack changed total linear momentum");
            }
        }
        contacts += report->hits.size();
        if (solver->GetIterations() == 300)
            ++at_limit;

        std::cout << friction << ',' << reverse << ',' << step;
        for (const auto& body : movers) {
            xyz(body->GetPos());
            const auto& q = body->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            xyz(body->GetPosDt());
            xyz(body->GetAngVelParent());
        }
        std::cout << ',' << report->hits.size() << ',' << solver->GetIterations();
        for (const auto& hit : report->hits) {
            if (stack)
                std::cout << ',' << hit.lower_id << ',' << hit.upper_id + 1;
            else if (impact)
                std::cout << ",0,1";
            else if (dual)
                std::cout << ',' << hit.upper_id << ',' << hit.lower_id;
            std::cout << ',' << hit.gap;
            xyz(hit.lower);
            xyz(hit.upper);
            xyz(hit.normal);
        }
        std::cout << '\n';
    }
    if (mode == "--bare-crossing" && contacts)
        throw std::runtime_error("Unexpected contact without sweeps or envelopes");
    if (mode != "--bare-crossing" && !contacts)
        throw std::runtime_error("No mesh contacts during drop");
    std::cerr << "C++ mu=" << friction << " reverse=" << reverse << " contacts=" << contacts
              << " steps at iteration limit=" << at_limit << '\n';
}

int main(int argc, char** argv) {
    const std::string_view mode = argc == 2 ? argv[1] : "";
    if (argc != 1 && mode != "--fixed-append" && mode != "--seam" && mode != "--split-floor" && mode != "--split-reversed" &&
        mode != "--dual-append" && mode != "--dual-append-late" &&
        mode != "--impact" && mode != "--impact-spin" && mode != "--impact-edge" && mode != "--impact-edge-spin" &&
        mode != "--plates" && mode != "--plates-spin" && mode != "--plates-offset" && mode != "--plates-offset-spin" &&
        mode != "--stack-append" && mode != "--stack-append-spin" &&
        mode != "--stack" && mode != "--stack-spin" && mode != "--stack-gravity" && mode != "--stack-gravity-spin" &&
        mode != "--mixed" && mode != "--mixed-spin" && mode != "--mixed-gravity" && mode != "--mixed-gravity-spin" &&
        mode != "--mixed-late" && mode != "--mixed-late-spin" &&
        mode != "--mixed-late-gravity" && mode != "--mixed-late-gravity-spin" &&
        mode != "--interleaved" && mode != "--interleaved-spin" &&
        mode != "--fan-stack" && mode != "--fan-stack-spin" &&
        mode != "--fan-stack-crossing" && mode != "--fan-stack-crossing-spin" &&
        mode != "--plate-stack" && mode != "--plate-stack-spin" &&
        mode != "--plate-stack-crossing" && mode != "--plate-stack-crossing-spin" &&
        mode != "--trio" && mode != "--trio-spin" && mode != "--trio-late" && mode != "--trio-late-spin" &&
        mode != "--trio-floor" && mode != "--trio-floor-spin" &&
        mode != "--trio-append" && mode != "--trio-append-spin" &&
        mode != "--dual" && mode != "--dual-late" && mode != "--dual-split" && mode != "--dual-split-late" &&
        mode != "--wide-floor" && mode != "--wide-reversed" && mode != "--raised-floor" && mode != "--raised-reversed" &&
        mode != "--offset-floor" && mode != "--offset-reversed" && mode != "--square" && mode != "--tilt" &&
        mode != "--fan" && mode != "--offset-fan" && mode != "--crossing" && mode != "--plate-crossing" &&
        mode != "--fan-bodies" && mode != "--fan-bodies-reversed" &&
        mode != "--fan-bodies-crossing" && mode != "--fan-bodies-crossing-reversed" &&
        mode != "--double-fan" && mode != "--tilted-fan" && mode != "--edge-crossing" && mode != "--edge-envelope" &&
        mode != "--bare-floor" && mode != "--bare-plate" && mode != "--bare-envelope" && mode != "--bare-crossing" &&
        mode != "--parallel-crossing" && mode != "--shallow-crossing" && mode != "--micro-crossing")
        throw std::runtime_error("Expected one optional mesh-drop mode");
    std::cout << std::setprecision(17);
    for (double friction : {0., 0.5})
        for (bool reverse : {false, true})
            run(friction, reverse, mode);
}
CPP

"${CXX:-$compiler}" -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -std=c++17 \
    -I"$root/src" -I"$build" -I"$root/src/chrono/collision/bullet" -isystem "$eigen" \
    "$out/mesh-drop.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/mesh-drop"
"$out/mesh-drop" "${@:3}" > "$out/drop.csv"
