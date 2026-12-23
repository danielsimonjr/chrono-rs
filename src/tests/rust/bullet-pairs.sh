#!/usr/bin/env bash
# Chrono NSC with the Bullet collision system: every pair of the primitive shapes sphere, box, capsule and cylinder,
# one moving body against one fixed body, with the default envelope 0.03 m and safe margin 0.01 m of ChSystemNSC.
# Writes bullet-pairs.csv into OUT. Headerless rows of 23 columns with 17 significant digits:
#   part, pair, order, case, pose XYZ, pose quaternion e0 e1 e2 e3, count, index, moving point XYZ, fixed point XYZ,
#   fixed-to-moving normal XYZ, distance
# part 0: static poses, each in a new system. case = 8 * rotation + 4 * offset + lift (see below).
# part 1: one system per pair and order, 20 steps; case is the step. The moving body is placed again at each step and
#         keeps its persistent manifold.
# part 2: the clamped margin of thin shapes sets the reporting distance (ChCollisionSystemBullet.cpp:252), while
#         Bullet rounds them by the whole suggested margin. A cylinder of radius 0.2 and height 0.05 (clamped margin
#         0.005 m), turned pi/4 about X and then pi/4 about Y, so that its axis-aligned box exceeds its lowest point and
#         separated pairs enter the narrow phase. pair 0: over a fixed plate 2 x 2 x 0.05 (clamped margin 0.005 m),
#         pair 1: over the fixed box 2 x 2 x 0.5 of part 0 (margin 0.01 m). case = lift index, lifts 0.064, 0.066,
#         0.068, 0.0695, 0.0705, 0.0715 and 0.073 between the lowest point and the top of the fixed body.
# part 3: the moving sphere rolls over the fixed sphere (pair 0) in one system per order, 8 steps; case is the step.
#         Orbit angles a = 0, 0.05, 0.15, 0.3, 0.5, 0.75, 1.05, 1.4 in the XZ plane, center 0.749 (a sin, 0, a cos),
#         rotation 3 a about Y (rolling without slip).
# part 4: pair = moving shape over a fixed plate 2 x 2 x 0.01, thinner than twice the safe margin, at the origin;
#         case = lift index, lifts -0.002, 0.002, 0.01, 0.02, 0.035, 0.05 between the lowest point and the top 0.005,
#         at X 0.1, Y 0.05, unrotated.
# A row with count 0 has no contact. The pose is the position and rotation of the moving body, which a replay sets as
# written. The contacts of one pose are sorted by the moving point (y, then x, then z).
# pair = 4 * moving shape + fixed shape, shapes 0 sphere, 1 box, 2 capsule, 3 cylinder.
#   moving: sphere radius 0.25; box 0.5 x 0.375 x 0.25; capsule radius 0.125, height 0.375; cylinder radius 0.25,
#           height 0.25. Capsule and cylinder axes along local Z.
#   fixed, at the origin: sphere radius 0.5; box 2 x 2 x 0.5; capsule radius 0.25, height 1, turned pi/2 about Y so
#           that its axis lies along X; cylinder radius 0.5, height 0.5 with its axis along Z.
# order 0 adds the fixed body first, order 1 the moving body first.
# Static rotations of the moving body: 0 none (a face, an end or a cap down), 1 pi/4 about X (an edge or a rim down),
# 2 pi/4 about X then 0.61547970867038737 about Y (a box corner down), 3 pi/2 about X (a side down),
# 4 pi/2 about X then 0.05 about Y (a side almost flat). Offsets along X: 0, or over the edge or rim of the fixed body
# (sphere 0.2, box 1, capsule 0.5, cylinder 0.5). Lifts: -0.004, 0.002, 0.04, 0.1 between the lowest point of the
# moving body and the top of the fixed body at its axis.
# Steps of part 1: rotation k * 0.04 about Y after 0.3 about X, X = -0.1 + 0.01 k, 1 mm below touch.
# Zero gravity, step 1e-6 s.
# Usage: bash bullet-pairs.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/bullet-pairs.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <vector>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeCapsule.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/collision/ChCollisionSystem.h"

using namespace chrono;

struct Row {
    ChVector3d moving, fixed, normal;
    double distance;
};
class Collect : public ChContactContainer::ReportContactCallback {
  public:
    explicit Collect(ChContactable* moving) : moving(moving) {}
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance, double,
                         const ChVector3d&, const ChVector3d&, ChContactable* a, ChContactable* b, int) override {
        ChVector3d n = plane.col(0);
        if (a == moving)
            rows.push_back({pA, pB, -n, distance});
        else
            rows.push_back({pB, pA, n, distance});
        return true;
    }
    ChContactable* moving;
    std::vector<Row> rows;
};

static ChQuaternion<> turn(const ChVector3d& axis, double angle) {
    return QuatFromAngleAxis(angle, axis);
}

const ChVector3d X(1, 0, 0), Y(0, 1, 0), Z(0, 0, 1);

std::shared_ptr<ChCollisionShape> shape(int kind, bool moving, std::shared_ptr<ChContactMaterial> material) {
    switch (kind) {
        case 0:
            return chrono_types::make_shared<ChCollisionShapeSphere>(material, moving ? 0.25 : 0.5);
        case 1:
            return moving ? chrono_types::make_shared<ChCollisionShapeBox>(material, 0.5, 0.375, 0.25)
                          : chrono_types::make_shared<ChCollisionShapeBox>(material, 2, 2, 0.5);
        case 2:
            return moving ? chrono_types::make_shared<ChCollisionShapeCapsule>(material, 0.125, 0.375)
                          : chrono_types::make_shared<ChCollisionShapeCapsule>(material, 0.25, 1);
        default:
            return moving ? chrono_types::make_shared<ChCollisionShapeCylinder>(material, 0.25, 0.25)
                          : chrono_types::make_shared<ChCollisionShapeCylinder>(material, 0.5, 0.5);
    }
}

// Lowest point of the moving shape below its center for the rotation q.
double support(int kind, const ChQuaternion<>& q) {
    const ChVector3d d = q.RotateBack(ChVector3d(0, 0, -1));
    const double az = std::abs(d.z());
    switch (kind) {
        case 0:
            return 0.25;
        case 1:
            return 0.25 * std::abs(d.x()) + 0.1875 * std::abs(d.y()) + 0.125 * az;
        case 2:
            return 0.125 + 0.1875 * az;
        default:
            return 0.125 * az + 0.25 * std::sqrt(std::max(0., 1 - az * az));
    }
}

const double top[] = {0.5, 0.25, 0.25, 0.25};
const double edge[] = {0.2, 1, 0.5, 0.5};

// Step once and print the contacts of the moving body, sorted by its point.
void report(std::ostream& csv, ChSystemNSC& sys, ChBody& body, int part, int pair, int order, int id) {
    const ChVector3d pos = body.GetPos();
    const ChQuaternion<> rot = body.GetRot();
    sys.DoStepDynamics(1e-6);
    auto collect = chrono_types::make_shared<Collect>(&body);
    sys.GetContactContainer()->ReportAllContacts(collect);
    auto& rows = collect->rows;
    std::sort(rows.begin(), rows.end(), [](const Row& a, const Row& b) {
        if (a.moving.y() != b.moving.y())
            return a.moving.y() < b.moving.y();
        if (a.moving.x() != b.moving.x())
            return a.moving.x() < b.moving.x();
        return a.moving.z() < b.moving.z();
    });
    std::ostringstream head;
    head << std::setprecision(17) << part << ',' << pair << ',' << order << ',' << id << ',' << pos.x() << ','
         << pos.y() << ',' << pos.z() << ',' << rot.e0() << ',' << rot.e1() << ',' << rot.e2() << ',' << rot.e3()
         << ',';
    if (rows.empty())
        csv << head.str() << "0,0,0,0,0,0,0,0,0,0,0,0\n";
    for (size_t i = 0; i < rows.size(); ++i) {
        const auto& r = rows[i];
        csv << head.str() << rows.size() << ',' << i;
        for (const auto* v : {&r.moving, &r.fixed, &r.normal})
            csv << ',' << v->x() << ',' << v->y() << ',' << v->z();
        csv << ',' << r.distance << '\n';
    }
}

struct Scene {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> fixed = chrono_types::make_shared<ChBody>();
    std::shared_ptr<ChBody> body = chrono_types::make_shared<ChBody>();
    Scene(int moving, int still, int order) {
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        sys.SetGravitationalAcceleration({0, 0, 0});
        auto material = chrono_types::make_shared<ChContactMaterialNSC>();
        fixed->SetFixed(true);
        if (still == 2)
            fixed->SetRot(turn(Y, CH_PI / 2));
        fixed->AddCollisionShape(shape(still, false, material));
        fixed->EnableCollision(true);
        body->SetMass(10);
        body->SetInertiaXX({1, 1, 1});
        body->AddCollisionShape(shape(moving, true, material));
        body->EnableCollision(true);
        if (order == 0) {
            sys.AddBody(fixed);
            sys.AddBody(body);
        } else {
            sys.AddBody(body);
            sys.AddBody(fixed);
        }
    }
    void place(const ChQuaternion<>& q, const ChVector3d& p) {
        body->SetRot(q);
        body->SetPos(p);
        body->SetPosDt({0, 0, 0});
        body->SetAngVelParent({0, 0, 0});
    }
    void report(std::ostream& csv, int part, int pair, int order, int id) {
        ::report(csv, sys, *body, part, pair, order, id);
    }
};

int main(int, char** argv) {
    std::ofstream csv(std::string(argv[1]) + "/bullet-pairs.csv");
    csv << std::setprecision(17);
    const ChQuaternion<> edge_down = turn(X, CH_PI / 4);
    const ChQuaternion<> side_down = turn(X, CH_PI / 2);
    const ChQuaternion<> rotations[] = {ChQuaternion<>(1, 0, 0, 0), edge_down,
                                        turn(Y, 0.61547970867038737) * edge_down, side_down,
                                        turn(Y, 0.05) * side_down};
    const double lifts[] = {-0.004, 0.002, 0.04, 0.1};
    for (int moving = 0; moving < 4; ++moving)
        for (int still = 0; still < 4; ++still) {
            const int pair = 4 * moving + still;
            for (int order = 0; order < 2; ++order) {
                for (int r = 0; r < 5; ++r)
                    for (int o = 0; o < 2; ++o)
                        for (int l = 0; l < 4; ++l) {
                            Scene s(moving, still, order);
                            const auto& q = rotations[r];
                            s.place(q, {o * edge[still], 0, top[still] + support(moving, q) + lifts[l]});
                            s.report(csv, 0, pair, order, 8 * r + 4 * o + l);
                        }
                Scene s(moving, still, order);
                for (int k = 0; k < 20; ++k) {
                    const auto q = turn(Y, 0.04 * k) * turn(X, 0.3);
                    s.place(q, {-0.1 + 0.01 * k, 0, top[still] + support(moving, q) - 0.001});
                    s.report(csv, 1, pair, order, k);
                }
            }
        }
    const ChQuaternion<> tilted = turn(Y, CH_PI / 4) * turn(X, CH_PI / 4);
    const double az = std::abs(tilted.RotateBack(ChVector3d(0, 0, 1)).z());
    const double lowest = 0.025 * az + 0.2 * std::sqrt(1 - az * az);
    for (int pair = 0; pair < 2; ++pair)
        for (int order = 0; order < 2; ++order) {
            const double thin_lifts[] = {0.064, 0.066, 0.068, 0.0695, 0.0705, 0.0715, 0.073};
            for (int l = 0; l < 7; ++l) {
                ChSystemNSC sys;
                sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
                sys.SetGravitationalAcceleration({0, 0, 0});
                auto material = chrono_types::make_shared<ChContactMaterialNSC>();
                auto support = chrono_types::make_shared<ChBody>();
                support->SetFixed(true);
                support->AddCollisionShape(
                    chrono_types::make_shared<ChCollisionShapeBox>(material, 2, 2, pair == 0 ? 0.05 : 0.5));
                support->EnableCollision(true);
                auto body = chrono_types::make_shared<ChBody>();
                body->SetMass(10);
                body->SetInertiaXX({1, 1, 1});
                body->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeCylinder>(material, 0.2, 0.05));
                body->EnableCollision(true);
                if (order == 0) {
                    sys.AddBody(support);
                    sys.AddBody(body);
                } else {
                    sys.AddBody(body);
                    sys.AddBody(support);
                }
                body->SetRot(tilted);
                body->SetPos({0, 0, (pair == 0 ? 0.025 : 0.25) + lowest + thin_lifts[l]});
                report(csv, sys, *body, 2, pair, order, l);
            }
        }
    // Part 3: the moving sphere rolls without slip over the fixed sphere (pair 0) in steps of growing angle. The
    // contact point on the fixed sphere moves by 0.5 times the step angle, while the material point of the rolling
    // sphere stays near the old contact. Bullet clears the sphere-sphere manifold in each pass (CLEAR_MANIFOLD of
    // cbtSphereSphereCollisionAlgorithm.cpp), so a pose never reports more than one point.
    const double orbit[] = {0, 0.05, 0.15, 0.3, 0.5, 0.75, 1.05, 1.4};
    for (int order = 0; order < 2; ++order) {
        Scene s(0, 0, order);
        for (int k = 0; k < 8; ++k) {
            const double a = orbit[k];
            s.place(turn(Y, 3 * a), {0.749 * std::sin(a), 0, 0.749 * std::cos(a)});
            s.report(csv, 3, 0, order, k);
        }
    }
    // Part 4: a fixed plate thinner than twice the safe margin. ChCollisionModelBullet::Populate gives its cbtBoxShape
    // the core half-height 0.005 - 0.01 < 0 (ChCollisionModelBullet.cpp:136-139, the margin before the clamp); each
    // moving shape of part 0, unrotated, over it at a range of lifts.
    const double plate_lifts[] = {-0.002, 0.002, 0.01, 0.02, 0.035, 0.05};
    for (int moving = 0; moving < 4; ++moving)
        for (int order = 0; order < 2; ++order)
            for (int l = 0; l < 6; ++l) {
                ChSystemNSC sys;
                sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
                sys.SetGravitationalAcceleration({0, 0, 0});
                auto material = chrono_types::make_shared<ChContactMaterialNSC>();
                auto plate = chrono_types::make_shared<ChBody>();
                plate->SetFixed(true);
                plate->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeBox>(material, 2, 2, 0.01));
                plate->EnableCollision(true);
                auto body = chrono_types::make_shared<ChBody>();
                body->SetMass(10);
                body->SetInertiaXX({1, 1, 1});
                body->AddCollisionShape(shape(moving, true, material));
                body->EnableCollision(true);
                if (order == 0) {
                    sys.AddBody(plate);
                    sys.AddBody(body);
                } else {
                    sys.AddBody(body);
                    sys.AddBody(plate);
                }
                const ChQuaternion<> q(1, 0, 0, 0);
                body->SetRot(q);
                body->SetPos({0.1, 0.05, 0.005 + support(moving, q) + plate_lifts[l]});
                report(csv, sys, *body, 4, moving, order, l);
            }
    if (!csv)
        throw std::runtime_error("failed to write the Bullet pair rows");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")"
