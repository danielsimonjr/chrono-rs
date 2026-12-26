#!/usr/bin/env bash
# Chrono with the Bullet collision system: bodies with several contact shapes, each with its own frame
# (ChCollisionModelBullet::Populate and InjectShape), on fixed terrains and on each other.
# Writes body-shape-list.csv into OUT. Headerless rows of 17 columns with 17 significant digits:
#   scene, step, kind, id, 13 values (0 where a kind has fewer)
# Rows of step -1 define a scene:
#   kind 0: the system. id 0 NSC, 1 SMC; step size, terrain friction coefficient
#   kind 1: a body in the order of AddBody. Fixed, mass, principal inertia (3), family, family mask, safe margin of its
#           collision model after Populate, envelope
#   kind 2: a shape of body id in the order of AddShape. Type (0 sphere, 1 box, 2 cylinder, 3 capsule, 4 convex hull,
#           5 connected triangle mesh, 6 point, 7 cone, 8 rounded box, 9 rounded cylinder, 10 ellipsoid, 11 barrel, 12
#           convex mesh without connectivity, 13 segment, 14 2D path), three
#           parameters (radius; lengths; radius and height; radius and height; index of the points; index of the mesh and
#           sweep radius; radius; radius and height; lengths; radius, height and radius of the edges; axes; Y_low, Y_high and
#           axis_vert; index of the mesh and its unused radius; index of the ends and radius; index of the path and sweep radius), frame (position, quaternion), two parameters (rounded box: radius of the edges; barrel: axis_hor and
#           R_offset)
# Rows of step 0 and later:
#   kind 3: state of body id after the step (step 0: the initial state). Position, quaternion, velocity and angular
#           velocity in world axes
#   kind 4: a contact of the step in the order of ReportAllContacts. id = 16 a + b; the points on a and b, the normal
#           from a to b, the distance, and the reaction in the axes of the contact
# The SMC systems use the default stiffness and damping coefficients of ChContactMaterialSMC, not its elastic properties.
#   kind 5: a ray against the bodies after the last step (ChCollisionSystem::RayHit). id counts the rays; start and end,
#           index of the body or -1, point, unit normal
# The solver of the NSC systems is ChSolverPSOR with 60 iterations, without warm start and with the tolerance 0.
# Usage: bash body-shape-list.sh BUILD OUT
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/body-shape-list.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <vector>
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono/collision/ChCollisionShapes.h"
#include "chrono/collision/ChCollisionModel.h"
#include "chrono/collision/ChCollisionSystem.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/geometry/ChTriangleMeshSoup.h"
#include "chrono/geometry/ChLineArc.h"
#include "chrono/geometry/ChLinePath.h"
#include "chrono/geometry/ChLineSegment.h"

using namespace chrono;

enum Type { SPHERE, BOX, CYLINDER, CAPSULE, HULL, MESH, POINT, CONE, ROUNDEDBOX, ROUNDEDCYL, ELLIPSOID, BARREL, SOUP, SEGMENT, PATH };
struct Shape {
    int type;
    std::array<double, 5> p;
    ChFrame<> frame;
};
struct Item {
    bool fixed;
    double mass;
    std::vector<Shape> shapes;
    ChVector3d pos;
    ChQuaternion<> rot;
    ChVector3d vel, omega;
    int family = 0;
    int excluded = -1;
};

// The points of the hulls: a wedge, a box with a ridge, a skew tetrahedron. At most three planes meet in each corner:
// ChTriangleMeshConnected::MakeOffset, which moves the points inward, solves a singular system for more.
std::vector<ChVector3d> cloud(int k) {
    if (k == 0)
        return {{-0.5, -0.3, -0.1}, {0.5, -0.3, -0.1}, {0.5, 0.3, -0.1}, {-0.5, 0.3, -0.1}, {-0.4, -0.25, 0.15}, {-0.4, 0.25, 0.15}};
    if (k == 1)
        return {{-0.3, -0.35, -0.12}, {0.3, -0.35, -0.12}, {0.3, 0.35, -0.12}, {-0.3, 0.35, -0.12}, {-0.3, -0.35, 0.12},
                {0.3, -0.35, 0.12}, {0.3, 0.35, 0.12}, {-0.3, 0.35, 0.12}, {0, -0.35, 0.22}, {0, 0.35, 0.22}, {0, 0, 0}};
    return {{0.3, 0.02, -0.15}, {-0.2, 0.25, -0.13}, {-0.15, -0.28, -0.16}, {0.03, 0.01, 0.3}};
}

// The meshes: a rough terrain of 32 faces on 4 x 4 m, a closed box of 12 faces, a skew tetrahedron.
std::shared_ptr<ChTriangleMeshConnected> surface(int k) {
    auto mesh = chrono_types::make_shared<ChTriangleMeshConnected>();
    auto& v = mesh->GetCoordsVertices();
    auto& f = mesh->GetIndicesVertices();
    if (k == 0) {
        for (int j = 0; j < 5; ++j)
            for (int i = 0; i < 5; ++i)
                v.push_back(ChVector3d(i - 2, j - 2, 0.03125 * ((3 * i + 5 * j) % 4)));
        for (int j = 0; j < 4; ++j)
            for (int i = 0; i < 4; ++i) {
                const int a = 5 * j + i;
                f.push_back(ChVector3i(a, a + 1, a + 6));
                f.push_back(ChVector3i(a, a + 6, a + 5));
            }
    } else if (k == 1) {
        for (int i = 0; i < 8; ++i)
            v.push_back(ChVector3d(i & 1 ? 0.2 : -0.2, i & 2 ? 0.15 : -0.15, i & 4 ? 0.1 : -0.1));
        for (const auto& t : {ChVector3i(0, 2, 1), ChVector3i(1, 2, 3), ChVector3i(4, 5, 6), ChVector3i(5, 7, 6), ChVector3i(0, 1, 4),
                              ChVector3i(1, 5, 4), ChVector3i(2, 6, 3), ChVector3i(3, 6, 7), ChVector3i(0, 4, 2), ChVector3i(2, 4, 6),
                              ChVector3i(1, 3, 5), ChVector3i(3, 7, 5)})
            f.push_back(t);
    } else {
        v = cloud(2);
        f = {ChVector3i(0, 2, 1), ChVector3i(0, 1, 3), ChVector3i(1, 2, 3), ChVector3i(2, 0, 3)};
    }
    return mesh;
}

// The class keeps pointers to the ends.
const ChVector3d ends[2][2] = {{{-0.3, 0, 0}, {0.3, 0.05, 0}}, {{0, -0.4, 0.02}, {0.05, 0.4, -0.02}}};

// 2D paths: a half disc, a line with a round hole, a rectangle, a disc, a cup and a line with a round hill.
std::shared_ptr<ChLinePath> path(int k) {
    auto line = chrono_types::make_shared<ChLinePath>();
    auto segment = [&](double a, double b, double c, double d) {
        line->AddSubLine(chrono_types::make_shared<ChLineSegment>(ChVector3d(a, b, 0), ChVector3d(c, d, 0)));
    };
    auto arc = [&](double x, double y, double r, double first, double last, bool concave) {
        line->AddSubLine(chrono_types::make_shared<ChLineArc>(ChCoordsys<>(ChVector3d(x, y, 0)), r, first, last, concave));
    };
    switch (k) {
        case 0:
            arc(0, 0, 0.3, 0, CH_PI, false);
            segment(-0.3, 0, 0.3, 0);
            break;
        case 1:
            segment(-2, 0.1, -0.5, 0);
            arc(0, 0, 0.5, -CH_PI, 0, true);
            segment(0.5, 0, 2, 0.04);
            break;
        case 2:
            segment(-0.3, -0.15, -0.3, 0.15);
            segment(-0.3, 0.15, 0.3, 0.15);
            segment(0.3, 0.15, 0.3, -0.15);
            segment(0.3, -0.15, -0.3, -0.15);
            break;
        case 3:
            arc(0, 0, 0.2, CH_2PI, 0, false);
            break;
        case 4:
            arc(0, 0, 0.35, -2.8, -0.3, true);
            break;
        default:
            segment(-2, 0, -0.6, 0);
            arc(0, -0.8, 1, std::atan2(0.8, -0.6), std::atan2(0.8, 0.6), false);
            segment(0.6, 0, 2, 0);
    }
    return line;
}

std::shared_ptr<ChCollisionShape> make(const Shape& s, std::shared_ptr<ChContactMaterial> m) {
    const auto& p = s.p;
    switch (s.type) {
        case SPHERE:
            return chrono_types::make_shared<ChCollisionShapeSphere>(m, p[0]);
        case BOX:
            return chrono_types::make_shared<ChCollisionShapeBox>(m, p[0], p[1], p[2]);
        case CYLINDER:
            return chrono_types::make_shared<ChCollisionShapeCylinder>(m, p[0], p[1]);
        case CAPSULE:
            return chrono_types::make_shared<ChCollisionShapeCapsule>(m, p[0], p[1]);
        case HULL: {
            auto points = cloud(int(p[0]));
            return chrono_types::make_shared<ChCollisionShapeConvexHull>(m, points);
        }
        case POINT:
            return chrono_types::make_shared<ChCollisionShapePoint>(m, VNULL, p[0]);
        case CONE:
            return chrono_types::make_shared<ChCollisionShapeCone>(m, p[0], p[1]);
        case ROUNDEDBOX:
            return chrono_types::make_shared<ChCollisionShapeRoundedBox>(m, p[0], p[1], p[2], p[3]);
        case ROUNDEDCYL:
            return chrono_types::make_shared<ChCollisionShapeRoundedCylinder>(m, p[0], p[1], p[2]);
        case ELLIPSOID:
            return chrono_types::make_shared<ChCollisionShapeEllipsoid>(m, p[0], p[1], p[2]);
        case BARREL:
            return chrono_types::make_shared<ChCollisionShapeBarrel>(m, p[0], p[1], p[2], p[3], p[4]);
        case SOUP: {
            auto soup = chrono_types::make_shared<ChTriangleMeshSoup>();
            const auto mesh = surface(int(p[0]));
            for (unsigned int i = 0; i < mesh->GetNumTriangles(); ++i)
                soup->AddTriangle(mesh->GetTriangle(i));
            return chrono_types::make_shared<ChCollisionShapeTriangleMesh>(m, soup, false, true, p[1]);
        }
        case SEGMENT: {
            const auto& e = ends[int(p[0])];
            return chrono_types::make_shared<ChCollisionShapeSegment>(m, &e[0], &e[1], true, true, p[1]);
        }
        case PATH:
            return chrono_types::make_shared<ChCollisionShapePath2D>(m, path(int(p[0])), p[1]);
        default:
            return chrono_types::make_shared<ChCollisionShapeTriangleMesh>(m, surface(int(p[0])), false, false, p[1]);
    }
}

std::ofstream csv;
void row(int scene, int step, int kind, int id, std::vector<double> v) {
    v.resize(13, 0.);
    csv << scene << ',' << step << ',' << kind << ',' << id;
    for (double x : v)
        csv << ',' << std::setprecision(17) << (x == 0 ? 0. : x);
    csv << '\n';
}

class Collect : public ChContactContainer::ReportContactCallback {
  public:
    bool OnReportContact(const ChVector3d& a, const ChVector3d& b, const ChMatrix33<>& plane, double distance, double,
                         const ChVector3d& f, const ChVector3d&, ChContactable* oa, ChContactable* ob, int) override {
        const auto n = plane.GetAxisX();
        auto id = [](ChContactable* c) { return dynamic_cast<ChBody*>(c)->GetTag(); };
        row(scene, step, 4, 16 * id(oa) + id(ob),
            {a.x(), a.y(), a.z(), b.x(), b.y(), b.z(), n.x(), n.y(), n.z(), distance, f.x(), f.y(), f.z()});
        return true;
    }
    int scene, step;
};

void run(int scene, bool smc, int steps, const std::vector<Item>& items, ChVector3d gravity = {0, 0, -9.81}) {
    std::shared_ptr<ChSystem> sys;
    std::shared_ptr<ChContactMaterial> material;
    if (smc) {
        auto smooth = chrono_types::make_shared<ChSystemSMC>();
        smooth->UseMaterialProperties(false);
        sys = smooth;
        auto m = chrono_types::make_shared<ChContactMaterialSMC>();
        m->SetFriction(0.5f);
        material = m;
    } else {
        auto hard = chrono_types::make_shared<ChSystemNSC>();
        // The class leaves this speed uninitialized.
        hard->SetMinBounceSpeed(0.15);
        sys = hard;
        auto m = chrono_types::make_shared<ChContactMaterialNSC>();
        m->SetFriction(0.5f);
        material = m;
        auto solver = chrono_types::make_shared<ChSolverPSOR>();
        solver->SetMaxIterations(60);
        solver->SetTolerance(0);
        solver->EnableWarmStart(false);
        sys->SetSolver(solver);
    }
    sys->SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys->SetGravitationalAcceleration(gravity);
    const double h = smc ? 0.0005 : 0.002;
    row(scene, -1, 0, smc, {h, 0.5, gravity.x(), gravity.y(), gravity.z()});
    std::vector<std::shared_ptr<ChBody>> bodies;
    for (const auto& item : items) {
        auto body = chrono_types::make_shared<ChBody>();
        const int id = int(bodies.size());
        body->SetTag(id);
        body->SetFixed(item.fixed);
        body->SetMass(item.mass);
        const ChVector3d inertia = item.mass * ChVector3d(0.05, 0.09, 0.12);
        body->SetInertiaXX(inertia);
        for (const auto& s : item.shapes)
            body->AddCollisionShape(make(s, material), s.frame);
        auto model = body->GetCollisionModel();
        model->SetFamily(item.family);
        if (item.excluded >= 0)
            model->DisallowCollisionsWith(item.excluded);
        body->SetPos(item.pos);
        body->SetRot(item.rot);
        body->SetPosDt(item.vel);
        body->SetAngVelParent(item.omega);
        body->EnableCollision(true);
        sys->AddBody(body);
        bodies.push_back(body);
    }
    sys->Update(0, UpdateFlags::UPDATE_ALL);
    sys->GetCollisionSystem()->Initialize();
    for (size_t i = 0; i < items.size(); ++i) {
        const auto& item = items[i];
        auto model = bodies[i]->GetCollisionModel();
        const auto& I = bodies[i]->GetInertiaXX();
        row(scene, -1, 1, int(i),
            {double(item.fixed), item.mass, I.x(), I.y(), I.z(), double(model->GetFamily()), double(model->GetFamilyMask()),
             double(model->GetSafeMargin()), double(model->GetEnvelope())});
        for (const auto& s : item.shapes) {
            const auto& p = s.frame.GetPos();
            const auto& q = s.frame.GetRot();
            row(scene, -1, 2, int(i),
                {double(s.type), s.p[0], s.p[1], s.p[2], p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), s.p[3], s.p[4]});
        }
    }
    auto collect = chrono_types::make_shared<Collect>();
    collect->scene = scene;
    for (int k = 0; k <= steps; ++k) {
        if (k) {
            sys->DoStepDynamics(h);
            collect->step = k;
            sys->GetContactContainer()->ReportAllContacts(collect);
        }
        for (size_t i = 0; i < bodies.size(); ++i) {
            if (items[i].fixed && k)
                continue;
            const auto& b = *bodies[i];
            const auto p = b.GetPos(), v = b.GetPosDt(), w = b.GetAngVelParent();
            const auto q = b.GetRot();
            row(scene, k, 3, int(i),
                {p.x(), p.y(), p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()});
        }
    }
    // Bullet takes the pieces of a 2D path for a mesh when it casts a ray (cbtCollisionWorld.cpp:373).
    if (gravity.y() != 0)
        return;
    // The collision objects take the final poses.
    sys->ComputeCollisions();
    int ray = 0;
    auto shoot = [&](ChVector3d from, ChVector3d to) {
        ChCollisionSystem::ChRayhitResult r;
        sys->GetCollisionSystem()->RayHit(from, to, r);
        std::vector<double> v{from.x(), from.y(), from.z(), to.x(), to.y(), to.z(), -1};
        if (r.hit) {
            v[6] = dynamic_cast<ChBody*>(r.hitModel->GetContactable())->GetTag();
            for (const auto& u : {r.abs_hitPoint, r.abs_hitNormal})
                v.insert(v.end(), {u.x(), u.y(), u.z()});
        }
        row(scene, steps, 5, ray++, v);
    };
    for (int i = 0; i < 5; ++i)
        for (int j = 0; j < 5; ++j)
            shoot(ChVector3d(0.27 * i - 0.5, 0.21 * j - 0.4, 2), ChVector3d(0.25 * i - 0.5, 0.2 * j - 0.42, -1));
    for (int i = 0; i < 7; ++i)
        shoot(ChVector3d(3 * std::cos(i), 3 * std::sin(i), 0.3), ChVector3d(-0.2, 0.1, 0.02 * i));
}

int main(int argc, char** argv) {
    csv.open(std::string(argv[1]) + "/body-shape-list.csv");
    const ChFrame<> center;
    auto at = [](double x, double y, double z, double angle = 0, ChVector3d axis = {0, 1, 0}) {
        return ChFrame<>(ChVector3d(x, y, z), QuatFromAngleAxis(angle, axis.GetNormalized()));
    };
    // The terrains: a box at REF, a box with a frame (the patch of a RigidTerrain) and a mesh.
    const Item flat{true, 1, {{BOX, {6, 6, 1}, at(0, 0, 0)}}, {0, 0, -0.5}, QUNIT, VNULL, VNULL};
    const Item patch{true, 1, {{BOX, {6, 6, 1}, at(0, 0, -0.5)}}, VNULL, QUNIT, VNULL, VNULL};
    const Item rough{true, 1, {{MESH, {0, 0.01, 0}, center}}, VNULL, QUNIT, VNULL, VNULL};
    const Item list{true, 1, {{BOX, {3, 6, 1}, at(-1.4, 0, -0.5, -0.05)}, {BOX, {3, 6, 1}, at(1.4, 0, -0.5, 0.05)}}, VNULL, QUNIT, VNULL, VNULL};
    const auto tilt = QuatFromAngleAxis(0.12, ChVector3d(1, 2, 0.5).GetNormalized());
    // One offset box, two offset boxes, two hulls, every kind.
    Item box{false, 20, {{BOX, {1, 0.6, 0.2}, at(0.1, 0.05, 0.15, 0.1, {1, 1, 0})}}, {0, 0, 0.12}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    Item boxes{false, 20, {{BOX, {1, 0.6, 0.2}, at(0.1, 0, 0.1)}, {BOX, {0.4, 0.8, 0.3}, at(-0.45, 0.05, 0.2, 0.3)}}, {0, 0, 0.14}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    Item hulls{false, 20, {{HULL, {0, 0, 0}, at(0.25, 0, 0.1, 0.1)}, {HULL, {1, 0, 0}, at(-0.4, 0.02, 0.12, -0.15, {0, 1, 1})}}, {0, 0, 0.16}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    Item every{false, 20,
               {{CAPSULE, {0.12, 0.4, 0}, at(0.5, 0.1, 0.1, 1.5, {1, 0.2, 0})}, {HULL, {2, 0, 0}, at(-0.2, 0.35, 0.2)}, {BOX, {0.3, 0.3, 0.3}, at(0, -0.3, 0.15, 0.2)},
                {CYLINDER, {0.15, 0.2, 0}, at(-0.5, -0.2, 0.15, 1.4, {1, 0, 0.1})}, {SPHERE, {0.14, 0, 0}, at(0.1, 0.4, 0.12)}, {MESH, {1, 0.02, 0}, center}},
               {0, 0, 0.08}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    int scene = 0;
    run(scene++, false, 80, {patch, box});
    run(scene++, false, 80, {boxes, patch});
    run(scene++, false, 80, {flat, boxes});
    run(scene++, false, 80, {patch, hulls});
    run(scene++, false, 80, {hulls, flat});
    run(scene++, false, 60, {list, every});
    run(scene++, true, 100, {patch, every});
    run(scene++, false, 60, {rough, hulls});
    run(scene++, true, 100, {every, rough});
    // A stack: a hull at REF on the boxes, a capsule on the hull, and a list that the family of the boxes excludes.
    Item cap{false, 5, {{HULL, {1, 0, 0}, center}}, {0.1, 0, 0.55}, QuatFromAngleX(0.08), {0, 0, -1}, {0.2, 0.1, 0}};
    Item bar{false, 3, {{CAPSULE, {0.1, 0.5, 0}, center}}, {0.1, 0, 0.92}, QuatFromAngleY(1.5), {0, 0, -1.4}, {0, 0.3, 0}};
    Item ghost = hulls;
    ghost.family = 3;
    ghost.pos = {0.1, 0.1, 0.2};
    boxes.excluded = 3;
    run(scene++, false, 80, {patch, boxes, cap, bar});
    run(scene++, false, 60, {boxes, patch, ghost, cap});
    // Lists on the kinds of bodies with one shape, and an offset box before a capsule at REF.
    boxes.excluded = -1;
    Item ball{false, 5, {{SPHERE, {0.2, 0, 0}, center}}, {0.3, 0, 0.6}, QUNIT, {0, 0, -1.2}, {0.2, 0.1, 0}};
    Item drum{false, 5, {{CYLINDER, {0.2, 0.3, 0}, center}}, {-0.5, 0, 0.7}, QuatFromAngleX(1.5), {0, 0, -1.2}, {0, 0.1, 0.1}};
    Item cube{false, 5, {{BOX, {0.3, 0.3, 0.3}, center}}, {0.1, 0.05, 0.62}, QuatFromAngleX(0.1), {0, 0, -1.2}, {0, 0.1, 0.1}};
    Item shell{false, 5, {{MESH, {1, 0.02, 0}, center}}, {-0.35, 0, 0.62}, QuatFromAngleX(0.1), {0, 0, -1.2}, {0, 0.1, 0.1}};
    run(scene++, false, 60, {patch, hulls, ball, drum});
    run(scene++, false, 60, {patch, boxes, cube, shell});
    bar.pos = {0, 0, 0.5};
    run(scene++, false, 80, {patch, box, bar});
    // The compiled class drops the frame of a triangle mesh (ChCollisionModelBullet.cpp, InjectTriangleProxy).
    Item placed{false, 10, {{MESH, {2, 0.02, 0}, at(0, 0, 0.5, 0.3)}}, {0, 0, 0.25}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    run(scene++, false, 60, {patch, placed});
    // The other convex shapes, alone on a box and together on a mesh, on boxes, on hulls and on points.
    auto alone = [&](Shape s, double z) { return Item{false, 5, {s}, {0, 0, z}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}}; };
    run(scene++, false, 80, {patch, alone({CONE, {0.3, 0.5}, center}, 0.24)});
    run(scene++, false, 80, {flat, alone({ROUNDEDBOX, {0.6, 0.4, 0.3, 0.05}, center}, 0.24)});
    run(scene++, false, 80, {patch, alone({ROUNDEDCYL, {0.25, 0.4, 0.06}, at(0.05, 0, 0.02, 1.2, {1, 0, 0.1})}, 0.3)});
    run(scene++, false, 80, {alone({ELLIPSOID, {0.6, 0.4, 0.25}, center}, 0.16), flat});
    run(scene++, false, 80, {patch, alone({BARREL, {-0.2, 0.25, 0.8, 0.2, 0.15}, center}, 0.27)});
    run(scene++, false, 80, {patch, alone({BARREL, {-0.5, 0.5, 0.5, 0.3, 0.1}, at(0, 0, 0, 1.6, {1, 0, 0})}, 0.29)});
    Item round{false, 20,
               {{CONE, {0.15, 0.3}, at(0.5, 0.1, 0.1, 1.5, {1, 0.2, 0})}, {BARREL, {-0.12, 0.12, 0.4, 0.1, 0.1}, at(-0.2, 0.35, 0.1, 0.3)},
                {ROUNDEDBOX, {0.3, 0.3, 0.3, 0.04}, at(0, -0.3, 0.12, 0.2)}, {ROUNDEDCYL, {0.15, 0.2, 0.03}, at(-0.5, -0.2, 0.12, 1.4, {1, 0, 0.1})},
                {ELLIPSOID, {0.3, 0.2, 0.25}, at(0.1, 0.4, 0.1, 0.4)}, {POINT, {0.02}, at(0.4, -0.3, 0)}},
               {0, 0, 0.1}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    run(scene++, false, 60, {rough, round});
    run(scene++, true, 100, {patch, round});
    Item top = round;
    top.pos = {0.05, 0.02, 0.55};
    top.rot = QuatFromAngleX(0.1);
    top.vel = {0, 0, -1};
    run(scene++, false, 60, {patch, boxes, top});
    run(scene++, false, 60, {top, hulls, patch});
    round.pos = {0.03, 0, 0.12};
    run(scene++, false, 60, {list, round, top});
    // Points on points never touch; a point meets a sphere and a capsule.
    Item points{false, 5, {{POINT, {0.05}, at(0.2, 0.2, 0)}, {POINT, {0.05}, at(-0.2, 0.2, 0)}, {POINT, {0.05}, at(0, -0.2, 0)}}, {0, 0, 0.04}, QUNIT, {0, 0, -0.1}, VNULL};
    Item falling = points;
    falling.pos = {0, 0, 0.25};
    falling.vel = {0, 0, -1.5};
    ball.pos = {0, 0, 0.5};
    bar.pos = {0, -0.2, 0.9};
    bar.rot = QuatFromAngleY(1.5);
    run(scene++, false, 80, {patch, points, falling, ball, bar});
    // Convex meshes without connectivity, alone, on each other, on a sphere and on a mesh.
    run(scene++, false, 80, {patch, alone({SOUP, {1, 0.02, 0}, center}, 0.16)});
    Item soups{false, 20, {{SOUP, {2, 0.02, 0}, at(0.25, 0, 0.15, 0.1)}, {SOUP, {1, 0.02, 0}, at(-0.4, 0.02, 0.12, -0.15, {0, 1, 1})}},
               {0, 0, 0.16}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    Item upper = alone({SOUP, {1, 0.02, 0}, center}, 0.65);
    upper.pos = {-0.4, 0, 0.65};
    ball.pos = {0.3, 0.05, 0.9};
    run(scene++, false, 80, {flat, soups, upper, ball});
    run(scene++, false, 60, {soups, rough});
    // Segments with a radius on a box, on a mesh and under a capsule; two segments never touch.
    Item rods{false, 5, {{SEGMENT, {0, 0.04, 0}, center}, {SEGMENT, {1, 0.03, 0}, center}}, {0, 0, 0.1}, tilt, {0.4, 0.1, -0.8}, {0.3, -0.5, 0.2}};
    Item rod = rods;
    rod.shapes.pop_back();
    rod.pos = {0, 0, 0.3};
    bar.pos = {0, 0.1, 0.5};
    run(scene++, false, 80, {patch, rods, rod, bar});
    run(scene++, false, 60, {rough, rods});
    rod.pos = {0, 0, 0.06};
    bar.pos = {0, 0.05, 0.24};
    run(scene++, true, 100, {rod, flat, bar});
    // 2D paths in the XY plane.
    const ChVector3d down(0, -9.81, 0);
    auto plane = [&](bool fixed, std::vector<Shape> s, ChVector3d p, double angle, ChVector3d v = VNULL, double w = 0) {
        return Item{fixed, fixed ? 1. : 5., s, p, QuatFromAngleZ(angle), v, {0, 0, w}};
    };
    const Shape coin{PATH, {0, 0.001}, center}, hole{PATH, {1, 0.001}, center}, brick{PATH, {2, 0.001}, center},
        disc{PATH, {3, 0.001}, center}, cup{PATH, {4, 0.001}, center}, hill{PATH, {5, 0.002}, center};
    run(scene++, false, 150, {plane(true, {hole}, VNULL, 0), plane(false, {coin}, {0.35, 0.33, 0.0005}, 0.4, {-0.5, -1, 0}, 1)}, down);
    run(scene++, false, 120, {plane(true, {hill}, VNULL, 0), plane(false, {brick}, {0.1, 0.45, 0}, 0.3, {0.2, -1, 0}, 1),
                              plane(false, {coin}, {0.1, 0.95, 0}, 0.2, {0, -1.5, 0}), plane(false, {brick}, {-1.2, 0.3, 0}, 0.1, {0, -1.5, 0})}, down);
    run(scene++, false, 120, {plane(true, {cup}, VNULL, 0.2), plane(false, {disc}, {0.05, -0.05, 0}, 0.1, {0.3, -1, 0}, 2)}, down);
    run(scene++, true, 200, {plane(false, {brick}, {0.1, 0.4, 0}, 0.1, {0.2, -1, 0}, 1), plane(false, {disc}, {-1, 0.24, 0}, 0.1, {0.3, -1, 0}, 2),
                             plane(true, {hill}, VNULL, 0)}, down);
    // Two paths of one model: only the first has the envelope in its margin.
    run(scene++, false, 120, {plane(false, {brick, coin}, {0.05, 0.45, 0}, 0.1, {0.2, -1, 0}, 1), plane(true, {hole}, VNULL, 0)}, down);
    // An ellipsoid thinner than the margin.
    run(scene++, false, 80, {patch, alone({ELLIPSOID, {0.5, 0.3, 0.06}, center}, 0.12)});
    if (!csv)
        throw std::runtime_error("failed to write the rows of the shape lists");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")"
