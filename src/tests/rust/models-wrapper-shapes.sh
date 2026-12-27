#!/usr/bin/env bash
# Usage: bash models-wrapper-shapes.sh BUILD OUT
# The visualization shapes, the chassis contact shapes and the rigid tires of the wrapper classes of
# chrono_models/vehicle. Writes into OUT, with 17 significant digits:
#  - wrapper-visual.tsv: the "Visualization" keys of the rim classes (mesh file) and of the chassis classes (mesh file and
#    primitives), but for FEDA_Wheel, whose key is in tire-visual.tsv. This is rust/src/vehicle_models/wrapper-visual.tsv (columns: models-doc.h).
#  - contact-shapes.tsv, rust/src/vehicle_models/contact-shapes.tsv: a class, a kind and values. Of a chassis class: "material" with mu, cr, Y, nu, kn, gn, kt, gt, and for a
#    collision type "none", "primitives", "hulls" or "mesh" one row per shape: the box (center xyz, e0..e3, lengths xyz), the
#    file of the hulls, or the file and the sweep radius of the mesh. Of a rigid tire class: "tire" with the file of its
#    contact mesh and the sweep radius; a class without the row has a cylinder for RIGID_MESH too.
#  - wrapper-shapes.csv, headerless. Rows start with a kind and the wrapper name; the wrappers have TMeasy tires and stand
#    at SetInitPosition((1, 2, 0.65), 0.3 rad about Z; 0 for the Sedan and the Gator, suspension-unit-axes.h) after
#    Initialize and, for the kinds 0 to 3, one Set...VisualizationType call:
#      0: body index (free bodies in sys->GetBodies() order), COM position xyz, rotation e0..e3, mass;
#      1: part (0 chassis, 1 suspension, 2 steering, 3 wheel, 4 tire, 5 rear chassis, 6 anti-roll bars, which no call changes, 7 subchassis,
#         and of the trailer of the Kraz, whose chassis is part 5: 8 suspension, 9 wheel, 10 tire), type (0 NONE, 1 PRIMITIVES, 2 MESH, 3
#         COLLISION), number of shapes on the free bodies and on the links, the number after a second call with NONE,
#         and the first type of this part with the same rows 2 and 3 (they stand once, under that type);
#      2: part, type, body index, shape (0 cylinder, 1 box, 2 triangle mesh, 3 sphere), its frame in body axes from the center of
#         mass, for a chassis in its reference frame: position xyz and
#         quaternion e0..e3, then radius, height and 0 of a cylinder, the lengths of a box, the radius, 0 and 0 of a sphere or the
#         name of the mesh file without directory and extension, 0 and 0;
#      3: part, type, shape of a link (0 segment, 1 spring), radius, resolution and turns of a spring (0 for a segment),
#         the two end points of the link in world axes;
#      4: SetChassisCollisionType (0 NONE, 1 PRIMITIVES, 2 HULLS, 3 MESH; an SMC system for 1 and 3, else NSC), chassis (0 front, 1
#         rear or trailer), number of contact shapes, collision enabled, family, family group and mask of its body,
#         and number of its visual shapes for VisualizationType::COLLISION;
#      5: the first two columns of kind 4, shape (0 box, 1 convex hull, 2 triangle mesh), its frame in the reference frame (xyz,
#         e0..e3), lengths of a box, sliding friction and restitution, then Young modulus, Poisson ratio, kn, gn, kt and gt
#         (-1 in an NSC system), number of points and of triangles, sweep radius, sum of i p_i over the points p_i, i from 1,
#         and sum of j k_j over the 3 n vertex indices k_j of the triangles, j from 1.
#      6: part, number of its shapes on the bodies and on the links after Initialize, before any Set...VisualizationType
#         call, for a part that has any;
#    A chassis class of a wrapper that the port does not have stands alone in kind 5 with its class name, in SMC.
#  - wrapper-rigid.csv, one row per contact shape of the spindles, in the order of the collision model, of a wrapper with
#    TireModelType::RIGID (0), RIGID_MESH (1) and TMEASY (2) after Initialize: wrapper, type, axle, side (0 left, 1 right),
#    GetVehicle().GetMass(), mass and inertia matrix (xx, yy, zz, xy, xz, yz) of the spindle, number of its contact shapes,
#    shape (0 cylinder, 1 mesh); radius and height of the cylinder and its frame in body axes (position xyz, quaternion
#    e0..e3), or number of vertices and triangles, sweep radius and sum of i p_i over the vertices p_i in body axes, i from
#    1, 0, 0, 0; then the friction of the shape and the collision family and mask of the body. data/vehicle has no sedan/tire.obj,
#    the contact mesh of the Sedan: no RIGID_MESH rows.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-wrapper-shapes.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

#include "models-doc.h"
#include "models-initialize.h"
#include "suspension-unit-axes.h"

#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapePointPoint.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/collision/ChCollisionShapeConvexHull.h"
#include "chrono/collision/ChCollisionShapeCylinder.h"
#include "chrono/collision/ChCollisionShapeTriangleMesh.h"
#include "chrono/geometry/ChTriangleMeshConnected.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_models/vehicle/artcar/ARTcar.h"
#include "chrono_models/vehicle/artcar/ARTcar_Chassis.h"
#include "chrono_models/vehicle/artcar/ARTcar_RigidTire.h"
#include "chrono_models/vehicle/bmw/BMW_E90.h"
#include "chrono_models/vehicle/bmw/BMW_E90_Chassis.h"
#include "chrono_models/vehicle/bmw/BMW_E90_FrontWheel.h"
#include "chrono_models/vehicle/bmw/BMW_E90_RearWheel.h"
#include "chrono_models/vehicle/citybus/CityBus.h"
#include "chrono_models/vehicle/citybus/CityBus_Chassis.h"
#include "chrono_models/vehicle/citybus/CityBus_RigidTire.h"
#include "chrono_models/vehicle/citybus/CityBus_Wheel.h"
#include "chrono_models/vehicle/duro/Duro.h"
#include "chrono_models/vehicle/duro/Duro_Chassis.h"
#include "chrono_models/vehicle/duro/Duro_RigidTire.h"
#include "chrono_models/vehicle/duro/Duro_Wheel.h"
#include "chrono_models/vehicle/feda/FEDA_Chassis.h"
#include "chrono_models/vehicle/feda/FEDA_RigidTire.h"
#include "chrono_models/vehicle/gator/Gator.h"
#include "chrono_models/vehicle/gator/Gator_Chassis.h"
#include "chrono_models/vehicle/gator/Gator_RigidTire.h"
#include "chrono_models/vehicle/gator/Gator_Wheel.h"
#include "chrono_models/vehicle/gclass/G500.h"
#include "chrono_models/vehicle/gclass/G500_Chassis.h"
#include "chrono_models/vehicle/gclass/G500_RigidTire.h"
#include "chrono_models/vehicle/gclass/G500_Wheel.h"
#include "chrono_models/vehicle/generic/Generic_Chassis.h"
#include "chrono_models/vehicle/generic/Generic_Wheel.h"
#include "chrono_models/vehicle/hmmwv/HMMWV.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_Chassis.h"
#include "chrono_models/vehicle/hmmwv/HMMWV_Wheel.h"
#include "chrono_models/vehicle/hmmwv/tire/HMMWV_RigidTire.h"
#include "chrono_models/vehicle/jeep/Cherokee.h"
#include "chrono_models/vehicle/jeep/Cherokee_Chassis.h"
#include "chrono_models/vehicle/jeep/Cherokee_RigidTire.h"
#include "chrono_models/vehicle/jeep/Cherokee_Wheel.h"
#include "chrono_models/vehicle/kraz/Kraz.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Chassis.h"
#include "chrono_models/vehicle/kraz/Kraz_tractor_Wheel.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Chassis.h"
#include "chrono_models/vehicle/kraz/Kraz_trailer_Wheel.h"
#include "chrono_models/vehicle/man/MAN_10t.h"
#include "chrono_models/vehicle/man/MAN_10t_Chassis.h"
#include "chrono_models/vehicle/man/MAN_5t.h"
#include "chrono_models/vehicle/man/MAN_5t_Chassis.h"
#include "chrono_models/vehicle/man/MAN_5t_Wheel.h"
#include "chrono_models/vehicle/man/MAN_7t.h"
#include "chrono_models/vehicle/man/MAN_7t_Chassis.h"
#include "chrono_models/vehicle/man/tire/MAN_RigidTire.h"
#include "chrono_models/vehicle/mrole/mrole_Chassis.h"
#include "chrono_models/vehicle/mrole/mrole_RigidTire.h"
#include "chrono_models/vehicle/mrole/mrole_Wheel.h"
#include "chrono_models/vehicle/mtv/FMTV_ChassisFront.h"
#include "chrono_models/vehicle/mtv/FMTV_RigidTire.h"
#include "chrono_models/vehicle/mtv/FMTV_Wheel.h"
#include "chrono_models/vehicle/mtv/LMTV.h"
#include "chrono_models/vehicle/mtv/LMTV_ChassisRear.h"
#include "chrono_models/vehicle/mtv/MTV.h"
#include "chrono_models/vehicle/mtv/MTV_ChassisRear.h"
#include "chrono_models/vehicle/sedan/Sedan.h"
#include "chrono_models/vehicle/sedan/Sedan_Chassis.h"
#include "chrono_models/vehicle/sedan/Sedan_RigidTire.h"
#include "chrono_models/vehicle/sedan/Sedan_Wheel.h"
#include "chrono_models/vehicle/uaz/UAZBUS.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Chassis.h"
#include "chrono_models/vehicle/uaz/UAZBUS_RigidTire.h"
#include "chrono_models/vehicle/uaz/UAZBUS_SAE.h"
#include "chrono_models/vehicle/uaz/UAZBUS_Wheel.h"
#include "chrono_models/vehicle/unimog/U401.h"
#include "chrono_models/vehicle/unimog/U401_Chassis.h"
#include "chrono_models/vehicle/unimog/U401_RigidTire.h"
#include "chrono_models/vehicle/unimog/U401_Wheel.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static void put(std::ostream& o, const ChVector3d& v) {
    o << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

static void put(std::ostream& o, const ChQuaterniond& q) {
    o << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

static size_t shapes(const ChPhysicsItem& item) {
    return item.GetVisualModel() ? item.GetVisualModel()->GetShapeInstances().size() : 0;
}

template <class M>
static constexpr bool KRAZ = std::is_same_v<M, kraz::Kraz>;
template <class M>
static constexpr bool TWO_CHASSIS = std::is_same_v<M, fmtv::LMTV> || std::is_same_v<M, fmtv::MTV>;
// The rear suspension of the MTV.
static bool walking_beam = false;

template <class M>
static std::unique_ptr<M> build(TireModelType tire, CollisionType collision, ChContactMethod method) {
    // The unit axes of suspension-unit-axes.h are given in world axes.
    constexpr bool straight = std::is_same_v<M, sedan::Sedan> || std::is_same_v<M, gator::Gator>;
    auto m = std::make_unique<M>();
    m->SetContactMethod(method);
    if constexpr (!KRAZ<M>)
        m->SetTireType(tire);
    m->SetChassisCollisionType(collision);
    if constexpr (std::is_same_v<M, fmtv::MTV>)
        m->UseWalkingBeamRearSuspension(walking_beam);
    m->SetInitPosition(ChCoordsys<>(ChVector3d(1, 2, 0.65), QuatFromAngleZ(straight ? 0 : 0.3)));
    initialize(*m);
    if constexpr (straight)
        for (auto& axle : m->GetVehicle().GetAxles()) {
            auto& s = *axle->m_suspension;
            const auto at = m->GetChassisBody()->GetFrameRefToAbs().TransformPointLocalToParent(s.GetRelPosition());
            unit_arms(s, *m->GetChassis(), at);
            unit_universals(s, *m->GetChassis(), at);
        }
    return m;
}

static const VisualizationType TYPES[] = {VisualizationType::NONE, VisualizationType::PRIMITIVES, VisualizationType::MESH,
                                          VisualizationType::COLLISION};

// The rows of the shapes of a vehicle but for those of `skip`, without kind, name, part and type.
static void collect(ChSystem& sys,
                    const std::vector<std::shared_ptr<ChBody>>& bodies,
                    const std::set<const ChVisualShape*>& skip,
                    std::vector<std::string>& on_bodies,
                    std::vector<std::string>& on_links) {
    std::ostringstream rows;
    rows << std::setprecision(17);
    auto take = [&](std::vector<std::string>& list) {
        list.push_back(rows.str());
        rows.str("");
    };
    for (size_t i = 0; i < bodies.size(); i++) {
        if (!shapes(*bodies[i]))
            continue;
        for (const auto& s : bodies[i]->GetVisualModel()->GetShapeInstances()) {
            if (skip.count(s.shape.get()))
                continue;
            auto cylinder = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s.shape);
            auto box = std::dynamic_pointer_cast<ChVisualShapeBox>(s.shape);
            auto sphere = std::dynamic_pointer_cast<ChVisualShapeSphere>(s.shape);
            auto mesh = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.shape);
            if (!cylinder && !box && !mesh && !sphere)
                throw std::runtime_error("unknown shape");
            rows << i << ',' << (cylinder ? 0 : box ? 1 : mesh ? 2 : 3);
            put(rows, s.frame.GetPos());
            put(rows, s.frame.GetRot());
            if (cylinder)
                rows << ',' << cylinder->GetRadius() << ',' << cylinder->GetHeight() << ",0";
            else if (box)
                put(rows, box->GetLengths());
            else if (sphere)
                rows << ',' << sphere->GetRadius() << ",0,0";
            else
                rows << ',' << std::filesystem::path(mesh->GetName()).stem().string() << ",0,0";
            take(on_bodies);
        }
    }
    for (auto& l : sys.GetLinks()) {
        if (!shapes(*l))
            continue;
        for (const auto& s : l->GetVisualModel()->GetShapeInstances()) {
            auto spring = std::dynamic_pointer_cast<ChVisualShapeSpring>(s.shape);
            if (!spring && !std::dynamic_pointer_cast<ChVisualShapeSegment>(s.shape))
                throw std::runtime_error("unknown link shape");
            rows << (spring ? 1 : 0) << ',' << (spring ? spring->GetRadius() : 0) << ','
                 << (spring ? spring->GetResolution() : 0) << ',' << (spring ? spring->GetTurns() : 0);
            if (auto tsda = std::dynamic_pointer_cast<ChLinkTSDA>(l)) {
                put(rows, tsda->GetPoint1Abs());
                put(rows, tsda->GetPoint2Abs());
            } else if (auto distance = std::dynamic_pointer_cast<ChLinkDistance>(l)) {
                put(rows, distance->GetEndPoint1Abs());
                put(rows, distance->GetEndPoint2Abs());
            } else if (auto link = std::dynamic_pointer_cast<ChLinkRevoluteSpherical>(l)) {
                put(rows, link->GetPoint1Abs());
                put(rows, link->GetPoint2Abs());
            } else {
                throw std::runtime_error("unknown link with a shape: " + l->GetName() + " " + typeid(*l).name());
            }
            take(on_links);
        }
    }
}

template <class M>
static void visual(const std::string& name) {
    std::vector<int> parts = {0, 1, 2, 3, 4};
    if (TWO_CHASSIS<M>)
        parts.push_back(5);
    if (std::is_same_v<M, fmtv::MTV>)
        parts.push_back(7);
    if (KRAZ<M>)
        parts.insert(parts.end(), {5, 8, 9, 10});
    for (int part : parts) {
        std::vector<std::string> seen;
        for (int type = 0; type < 4; type++) {
            auto m = build<M>(TireModelType::TMEASY, CollisionType::NONE, ChContactMethod::NSC);
            std::map<int, VisualizationType> now;
            for (int k = 0; k <= 10; k++)
                now[k] = VisualizationType::NONE;
            auto choose = [&](int part, VisualizationType vis) {
                now[part] = vis;
                if constexpr (KRAZ<M>) {
                    switch (part) {
                        case 0:
                        case 5:
                            return m->SetChassisVisualizationType(now[0], now[5]);
                        case 1:
                        case 8:
                            return m->SetSuspensionVisualizationType(now[1], now[8]);
                        case 2:
                            return m->SetSteeringVisualizationType(vis);
                        case 3:
                        case 9:
                            return m->SetWheelVisualizationType(now[3], now[9]);
                        default:
                            return m->SetTireVisualizationType(now[4], now[10]);
                    }
                } else switch (part) {
                    case 0:
                        return m->SetChassisVisualizationType(vis);
                    case 1:
                        return m->SetSuspensionVisualizationType(vis);
                    case 2:
                        return m->SetSteeringVisualizationType(vis);
                    case 3:
                        return m->SetWheelVisualizationType(vis);
                    case 4:
                        return m->SetTireVisualizationType(vis);
                    case 5:
                        if constexpr (TWO_CHASSIS<M>)
                            m->SetChassisRearVisualizationType(vis);
                        return;
                    default:
                        if constexpr (std::is_same_v<M, fmtv::MTV>)
                            m->SetSubchassisVisualizationType(vis);
                }
            };
            std::vector<std::shared_ptr<ChBody>> bodies;
            for (auto& b : m->GetSystem()->GetBodies())
                if (!b->IsFixed())
                    bodies.push_back(b);
            auto& links = m->GetSystem()->GetLinks();
            auto count = [&] {
                std::array<size_t, 2> n{};
                for (auto& b : bodies)
                    n[0] += shapes(*b);
                for (auto& l : links)
                    n[1] += shapes(*l);
                return n;
            };
            auto set = [&](VisualizationType vis) { choose(part, vis); };
            // The shapes that Initialize leaves, by part.
            for (int k : parts) {
                const auto before = count();
                choose(k, VisualizationType::NONE);
                const auto after = count();
                if (part == 0 && type == 0 && before != after)
                    csv << 6 << ',' << name << ',' << k << ',' << before[0] - after[0] << ',' << before[1] - after[1] << '\n';
            }
            // The anti-roll bars show their arms for every type (ChAntirollBarRSD.cpp:88, 99).
            std::set<const ChVisualShape*> bars;
            const auto fixed = count();
            if (part == 0 && type == 0) {
                std::vector<std::string> on_bodies, on_links;
                collect(*m->GetSystem(), bodies, bars, on_bodies, on_links);
                if (!on_links.empty())
                    throw std::runtime_error("links with shapes before the call");
                csv << 1 << ',' << name << ",6,0," << fixed[0] << ",0," << fixed[0] << ",0\n";
                for (auto& r : on_bodies)
                    csv << 2 << ',' << name << ",6,0," << r << '\n';
            }
            for (auto& b : bodies)
                if (shapes(*b))
                    for (const auto& s : b->GetVisualModel()->GetShapeInstances())
                        bars.insert(s.shape.get());
            set(TYPES[type]);
            const auto n = count();
            if (part == 0 && type == 0)
                for (size_t i = 0; i < bodies.size(); i++) {
                    csv << 0 << ',' << name << ',' << i;
                    put(csv, bodies[i]->GetPos());
                    put(csv, bodies[i]->GetRot());
                    csv << ',' << bodies[i]->GetMass() << '\n';
                }
            std::vector<std::string> on_bodies, on_links;
            collect(*m->GetSystem(), bodies, bars, on_bodies, on_links);
            std::string all;
            for (auto& r : on_bodies)
                all += "2" + r + "\n";
            for (auto& r : on_links)
                all += "3" + r + "\n";
            seen.push_back(all);
            const int same = int(std::find(seen.begin(), seen.end(), all) - seen.begin());
            set(VisualizationType::NONE);
            const auto left = count();
            csv << 1 << ',' << name << ',' << part << ',' << type << ',' << n[0] - fixed[0] << ',' << n[1] << ','
                << left[0] + left[1] - fixed[0] << ','
                << same << '\n';
            if (same == type) {
                for (auto& r : on_bodies)
                    csv << 2 << ',' << name << ',' << part << ',' << type << ',' << r << '\n';
                for (auto& r : on_links)
                    csv << 3 << ',' << name << ',' << part << ',' << type << ',' << r << '\n';
            }
        }
    }
}

// The rows of kind 5 of a body.
static void contact(const std::string& start, ChBody& body) {
    for (const auto& [shape, frame] : body.GetCollisionModel()->GetShapeInstances()) {
        auto box = std::dynamic_pointer_cast<ChCollisionShapeBox>(shape);
        auto hull = std::dynamic_pointer_cast<ChCollisionShapeConvexHull>(shape);
        auto mesh = std::dynamic_pointer_cast<ChCollisionShapeTriangleMesh>(shape);
        if (!box && !hull && !mesh)
            throw std::runtime_error("unknown contact shape");
        csv << 5 << ',' << start << ',' << (box ? 0 : hull ? 1 : 2);
        put(csv, frame.GetPos());
        put(csv, frame.GetRot());
        put(csv, box ? box->GetLengths() : VNULL);
        auto m = shape->GetMaterial();
        csv << ',' << m->GetSlidingFriction() << ',' << m->GetRestitution();
        if (auto s = std::dynamic_pointer_cast<ChContactMaterialSMC>(m))
            csv << ',' << s->GetYoungModulus() << ',' << s->GetPoissonRatio() << ',' << s->GetKn() << ',' << s->GetGn() << ','
                << s->GetKt() << ',' << s->GetGt();
        else
            csv << ",-1,-1,-1,-1,-1,-1";
        std::vector<ChVector3d> points;
        std::vector<ChVector3i> faces;
        if (hull)
            points = hull->GetPoints();
        if (mesh) {
            auto connected = std::dynamic_pointer_cast<ChTriangleMeshConnected>(mesh->GetMesh());
            points = connected->GetCoordsVertices();
            faces = connected->GetIndicesVertices();
            if (mesh->IsStatic() || mesh->IsConvex())
                throw std::runtime_error("unexpected mesh flags");
        }
        ChVector3d sum(0);
        for (size_t i = 0; i < points.size(); i++)
            sum += points[i] * double(i + 1);
        double indices = 0, j = 0;
        for (auto& f : faces)
            for (int k = 0; k < 3; k++)
                indices += ++j * f[k];
        csv << ',' << points.size() << ',' << faces.size() << ',' << (mesh ? mesh->GetRadius() : 0);
        put(csv, sum);
        csv << ',' << indices << '\n';
    }
}

template <class M>
static void collide(const std::string& name) {
    const CollisionType types[] = {CollisionType::NONE, CollisionType::PRIMITIVES, CollisionType::HULLS, CollisionType::MESH};
    for (int type = 0; type < 4; type++) {
        auto m = build<M>(TireModelType::TMEASY, types[type], type % 2 ? ChContactMethod::SMC : ChContactMethod::NSC);
        std::vector<std::shared_ptr<ChBodyAuxRef>> list;
        if constexpr (KRAZ<M>) {
            list = {m->GetTractorChassisBody(), m->GetTrailer().GetChassis()->GetBody()};
        } else {
            list = {m->GetChassisBody()};
            for (auto& c : m->GetVehicle().m_chassis_rear)
                list.push_back(c->GetBody());
        }
        for (size_t i = 0; i < list.size(); i++) {
            const std::string start = name + ',' + std::to_string(type) + ',' + std::to_string(i);
            auto model = list[i]->GetCollisionModel();
            csv << 4 << ',' << start << ',' << (model ? model->GetNumShapes() : 0) << ',' << list[i]->IsCollisionEnabled() << ','
                << (model ? model->GetFamily() : -1) << ',' << (model ? model->GetFamilyGroup() : 0) << ','
                << (model ? model->GetFamilyMask() : 0) << ',';
            if constexpr (KRAZ<M>)
                m->SetChassisVisualizationType(VisualizationType::COLLISION, VisualizationType::COLLISION);
            else if (i == 0)
                m->SetChassisVisualizationType(VisualizationType::COLLISION);
            else if constexpr (TWO_CHASSIS<M>)
                m->SetChassisRearVisualizationType(VisualizationType::COLLISION);
            csv << shapes(*list[i]) << '\n';
            if (model)
                contact(start, *list[i]);
        }
    }
}

static std::ofstream wheels;

template <class M>
static void rigid(const std::string& name) {
    // BMW_E90 has no rigid tires: every other type than TMSIMPLE gives TMeasy tires.
    if (std::is_same_v<M, bmw::BMW_E90>)
        return;
    const TireModelType types[] = {TireModelType::RIGID, TireModelType::RIGID_MESH, TireModelType::TMEASY};
    for (int type = 0; type < 3; type++) {
        if (type == 1 && std::is_same_v<M, sedan::Sedan>)
            continue;
        auto m = build<M>(types[type], CollisionType::NONE, ChContactMethod::NSC);
        int axle = -1;
        for (auto& a : m->GetVehicle().GetAxles()) {
            axle++;
            // Twin wheels share the spindles of the first two.
            if (!a->GetWheels()[0]->GetSpindle()->GetCollisionModel())
                continue;
            for (int i = 0; i < 2 * a->GetWheels()[0]->GetSpindle()->GetCollisionModel()->GetNumShapes(); i++) {
                const int side = i % 2;
                auto body = a->GetWheels()[side]->GetSpindle();
                auto collision = body->GetCollisionModel();
                const auto& [shape, frame] = collision->GetShapeInstance(i / 2);
                auto cylinder = std::dynamic_pointer_cast<ChCollisionShapeCylinder>(shape);
                auto mesh = std::dynamic_pointer_cast<ChCollisionShapeTriangleMesh>(shape);
                if (!cylinder && !mesh)
                    throw std::runtime_error("a rigid tire without a shape");
                const ChVector3d ii = body->GetInertiaXX(), ij = body->GetInertiaXY();
                wheels << name << ',' << type << ',' << axle << ',' << side << ',' << m->GetVehicle().GetMass() << ','
                       << body->GetMass();
                for (double v : {ii.x(), ii.y(), ii.z(), ij.x(), ij.y(), ij.z()})
                    wheels << ',' << v;
                wheels << ',' << collision->GetNumShapes() << ',' << (mesh ? 1 : 0);
                if (cylinder) {
                    wheels << ',' << cylinder->GetRadius() << ',' << cylinder->GetHeight();
                    put(wheels, frame.GetPos());
                    put(wheels, frame.GetRot());
                } else {
                    auto connected = std::dynamic_pointer_cast<ChTriangleMeshConnected>(mesh->GetMesh());
                    ChVector3d sum(0);
                    double i = 0;
                    for (auto& v : connected->GetCoordsVertices())
                        sum += frame.TransformPointLocalToParent(v) * ++i;
                    wheels << ',' << connected->GetNumVertices() << ',' << mesh->GetMesh()->GetNumTriangles() << ','
                           << mesh->GetRadius();
                    put(wheels, sum);
                    wheels << ",0,0,0";
                }
                wheels << ',' << shape->GetMaterial()->GetSlidingFriction() << ',' << collision->GetFamily() << ',' << collision->GetFamilyMask() << '\n';
            }
        }
    }
}

template <class M>
static void wrapper(const std::string& name) {
    std::cerr << name << std::endl;
    visual<M>(name);
    collide<M>(name);
    // The Kraz has TMeasy tires only.
    if constexpr (!KRAZ<M>)
        rigid<M>(name);
}

static std::string relative(const std::string& file) {
    const std::string root = GetVehicleDataFile("");
    return file.compare(0, root.size(), root) == 0 ? file.substr(root.size()) : file;
}

// A mesh file of a visualization: it exists.
static std::string existing(const std::string& file) {
    const std::string name = relative(file);
    if (!std::filesystem::exists(GetVehicleDataFile(name)))
        throw std::runtime_error("no mesh " + name);
    return name;
}

static std::ofstream table, contacts;

static std::string numbers(std::initializer_list<double> list) {
    std::string out;
    for (double x : list)
        out += (out.empty() ? "" : ",") + modeldoc::num(x);
    return out;
}

// The files of the hulls and the mesh of each chassis class, checked against its shapes below.
static const std::map<std::string, std::string> FILES = {
    {"ARTcar_Chassis", "artcar/chassis_col.obj"},
    {"BMW_E90_Chassis", "bmw/chassis/bmw_e90_chassis_col.obj"},
    {"CityBus_Chassis", "citybus/CityBus_Col.obj"},
    {"FEDA_Chassis", "feda/meshes/feda_chassis_col.obj"},
    {"Gator_Chassis", "gator/gator_chassis_col.obj"},
    {"G500_Chassis", "gclass/G500long_col.obj"},
    {"HMMWV_Chassis", "hmmwv/hmmwv_chassis_col.obj"},
    {"Cherokee_Chassis", "jeep/JeepCherokee_col.obj"},
    {"Kraz_tractor_Chassis", "longhaul/meshes/SemiTractorCab_col.obj"},
    {"MAN_5t_Chassis", "MAN/meshes/MAN_5t_chassis_col.obj"},
    {"MAN_7t_Chassis", "MAN/meshes/MAN_7t_chassis_col.obj"},
    {"MAN_10t_Chassis", "MAN/meshes/MAN_10t_chassis_col.obj"},
    {"FMTV_ChassisFront", "mtv/meshes/m1078_front_col.obj"},
    {"Sedan_Chassis", "sedan/sedan_chassis_col.obj"},
    {"UAZBUS_Chassis", "uaz/uazbus_chassis_col.obj"},
    {"U401_Chassis", "unimog/U401_Frame_col.obj"},
    {"LMTV_ChassisRear", "mtv/meshes/m1078_rear.obj"},
    {"MTV_ChassisRear", "mtv/meshes/m1083_rear.obj"},
};

// The visualization and contact data of a chassis class; make builds it for a collision type.
template <class T>
static void chassis(const char* vehicle, const char* name, std::function<std::shared_ptr<T>(CollisionType)> make, bool alone = false) {
    const auto c = make(CollisionType::NONE);
    const auto& g = c->m_geometry;
    if (!g.vis_spheres.empty() || !g.vis_cones.empty() || !g.vis_meshes.empty() || !g.vis_lines.empty() || g.materials.size() != 1)
        throw std::runtime_error("unexpected chassis geometry");
    modeldoc::Doc doc{vehicle, name, {}};
    if (!g.vis_model_file.empty())
        doc.s("Visualization|Mesh", existing(g.vis_model_file));
    int i = 0;
    auto shape = [&] { return "Visualization|Primitives[" + std::to_string(i++) + "]|"; };
    for (auto& b : g.vis_boxes) {
        const std::string key = shape();
        doc.s(key + "Type", "BOX");
        doc.v3(key + "Location", b.pos);
        doc.v(key + "Orientation", {b.rot.e0(), b.rot.e1(), b.rot.e2(), b.rot.e3()});
        doc.v3(key + "Dimensions", b.dims);
    }
    for (auto& s : g.vis_cylinders) {
        const std::string key = shape();
        doc.s(key + "Type", "CYLINDER");
        doc.v3(key + "Location", s.pos);
        doc.v3(key + "Axis", s.rot.GetAxisZ());
        doc.n(key + "Radius", s.radius);
        doc.n(key + "Length", s.length);
    }
    doc.tsv(table);
    const auto& m = g.materials[0];
    contacts << name << "\tmaterial\t" << numbers({m.mu, m.cr, m.Y, m.nu, m.kn, m.gn, m.kt, m.gt}) << '\n';
    const std::pair<CollisionType, const char*> types[] = {{CollisionType::NONE, "none"},
                                                           {CollisionType::PRIMITIVES, "primitives"},
                                                           {CollisionType::HULLS, "hulls"},
                                                           {CollisionType::MESH, "mesh"}};
    for (int t = 0; t < 4; t++) {
        const auto [type, label] = types[t];
        const auto shaped = make(type);
        const auto& s = shaped->m_geometry;
        if (!s.coll_spheres.empty() || !s.coll_cylinders.empty() || !s.coll_cones.empty())
            throw std::runtime_error("unexpected chassis contact shapes");
        for (auto& b : s.coll_boxes)
            contacts << name << '\t' << label << '\t'
                     << numbers({b.pos.x(), b.pos.y(), b.pos.z(), b.rot.e0(), b.rot.e1(), b.rot.e2(), b.rot.e3(), b.dims.x(),
                                 b.dims.y(), b.dims.z()})
                     << '\n';
        if (s.coll_hulls.size() + s.coll_meshes.size() > 1)
            throw std::runtime_error("more than one file");
        const std::string file = FILES.count(name) ? FILES.at(name) : "";
        if (!s.coll_hulls.empty()) {
            // The hulls of the named file are those of the class.
            utils::ChBodyGeometry::ConvexHullsShape hull(GetVehicleDataFile(file), 0);
            if (hull.hulls != s.coll_hulls[0].hulls)
                throw std::runtime_error("another hull file");
            contacts << name << '\t' << label << '\t' << file << '\n';
        }
        if (!s.coll_meshes.empty()) {
            auto mesh = ChTriangleMeshConnected::CreateFromWavefrontFile(GetVehicleDataFile(file), true, true);
            if (mesh->GetCoordsVertices() != s.coll_meshes[0].trimesh->GetCoordsVertices())
                throw std::runtime_error("another mesh file");
            contacts << name << '\t' << label << '\t' << file << ',' << modeldoc::num(s.coll_meshes[0].radius) << '\n';
        }
        if (alone) {
            ChSystemSMC sys;
            auto body = chrono_types::make_shared<ChBodyAuxRef>();
            sys.AddBody(body);
            if (s.HasCollision()) {
                const_cast<utils::ChBodyGeometry&>(s).CreateCollisionShapes(body, 0, ChContactMethod::SMC);
                contact(std::string(name) + ',' + std::to_string(t) + ",0", *body);
            }
        }
    }
}

template <class T>
static void front(const char* vehicle, const char* name, bool alone = false) {
    chassis<T>(vehicle, name, [=](CollisionType c) { return chrono_types::make_shared<T>(name, false, c); }, alone);
}

template <class T>
static void rear(const char* vehicle, const char* name, bool alone = false) {
    chassis<T>(vehicle, name, [=](CollisionType c) { return chrono_types::make_shared<T>(name, c); }, alone);
}

template <class T>
static void rim(const char* vehicle, const char* name) {
    T w("w");
    if (w.m_vis_mesh_file.empty())
        return;
    modeldoc::Doc doc{vehicle, name, {}};
    doc.s("Visualization|Mesh Filename", existing(w.m_vis_mesh_file));
    doc.tsv(table);
}

template <class T>
static void tire(const char* name) {
    T t("t", true);
    if (t.m_use_contact_mesh)
        contacts << name << "\ttire\t" << relative(t.m_contact_meshFile) << ',' << modeldoc::num(t.m_sweep_sphere_radius) << '\n';
}

int main(int, char** argv) {
    const std::string dir = argv[1], data = std::string(argv[2]) + "/data/";
    SetChronoDataPath(data);
    SetVehicleDataPath(data + "vehicle/");
    table.open(dir + "/wrapper-visual.tsv");
    contacts.open(dir + "/contact-shapes.tsv");
    csv.open(dir + "/wrapper-shapes.csv");
    csv << std::setprecision(17);
    wheels.open(dir + "/wrapper-rigid.csv");
    wheels << std::setprecision(17);
    front<artcar::ARTcar_Chassis>("artcar", "ARTcar_Chassis");
    front<bmw::BMW_E90_Chassis>("bmw", "BMW_E90_Chassis");
    front<citybus::CityBus_Chassis>("citybus", "CityBus_Chassis");
    front<duro::Duro_Chassis>("duro", "Duro_Chassis");
    front<feda::FEDA_Chassis>("feda", "FEDA_Chassis", true);
    front<gator::Gator_Chassis>("gator", "Gator_Chassis");
    front<gclass::G500_Chassis>("gclass", "G500_Chassis");
    front<generic::Generic_Chassis>("generic", "Generic_Chassis", true);
    front<hmmwv::HMMWV_Chassis>("hmmwv", "HMMWV_Chassis");
    front<jeep::Cherokee_Chassis>("jeep", "Cherokee_Chassis");
    front<kraz::Kraz_tractor_Chassis>("kraz", "Kraz_tractor_Chassis", true);
    front<man::MAN_5t_Chassis>("man", "MAN_5t_Chassis");
    front<man::MAN_7t_Chassis>("man", "MAN_7t_Chassis");
    front<man::MAN_10t_Chassis>("man", "MAN_10t_Chassis");
    front<mrole::mrole_Chassis>("mrole", "mrole_Chassis");
    front<fmtv::FMTV_ChassisFront>("mtv", "FMTV_ChassisFront");
    front<sedan::Sedan_Chassis>("sedan", "Sedan_Chassis");
    front<uaz::UAZBUS_Chassis>("uaz", "UAZBUS_Chassis");
    front<unimog::U401_Chassis>("unimog", "U401_Chassis");
    rear<fmtv::LMTV_ChassisRear>("mtv", "LMTV_ChassisRear");
    rear<fmtv::MTV_ChassisRear>("mtv", "MTV_ChassisRear");
    rear<kraz::Kraz_trailer_Chassis>("kraz", "Kraz_trailer_Chassis", true);
    rim<bmw::BMW_E90_FrontWheel>("bmw", "BMW_E90_FrontWheel");
    rim<bmw::BMW_E90_RearWheel>("bmw", "BMW_E90_RearWheel");
    rim<citybus::CityBus_Wheel>("citybus", "CityBus_Wheel");
    rim<duro::Duro_Wheel>("duro", "Duro_Wheel");
    rim<gator::Gator_Wheel>("gator", "Gator_Wheel");
    rim<gclass::G500_Wheel>("gclass", "G500_Wheel");
    rim<generic::Generic_Wheel>("generic", "Generic_Wheel");
    rim<hmmwv::HMMWV_Wheel>("hmmwv", "HMMWV_Wheel");
    rim<jeep::Cherokee_Wheel>("jeep", "Cherokee_Wheel");
    rim<kraz::Kraz_tractor_Wheel>("kraz", "Kraz_tractor_Wheel");
    rim<kraz::Kraz_trailer_Wheel>("kraz", "Kraz_trailer_Wheel");
    rim<man::MAN_5t_Wheel>("man", "MAN_5t_Wheel");
    rim<mrole::mrole_Wheel>("mrole", "mrole_Wheel");
    rim<fmtv::FMTV_Wheel>("mtv", "FMTV_Wheel");
    rim<sedan::Sedan_Wheel>("sedan", "Sedan_Wheel");
    rim<uaz::UAZBUS_Wheel>("uaz", "UAZBUS_Wheel");
    rim<unimog::U401_Wheel>("unimog", "U401_Wheel");
    tire<artcar::ARTcar_RigidTire>("ARTcar_RigidTire");
    tire<citybus::CityBus_RigidTire>("CityBus_RigidTire");
    tire<duro::Duro_RigidTire>("Duro_RigidTire");
    tire<feda::FEDA_RigidTire>("FEDA_RigidTire");
    tire<gator::Gator_RigidTire_Front>("Gator_RigidTire_Front");
    tire<gator::Gator_RigidTire_Rear>("Gator_RigidTire_Rear");
    tire<gclass::G500_RigidTire>("G500_RigidTire");
    tire<hmmwv::HMMWV_RigidTire>("HMMWV_RigidTire");
    tire<jeep::Cherokee_RigidTire>("Cherokee_RigidTire");
    tire<mrole::mrole_RigidTire>("mrole_RigidTire");
    tire<fmtv::FMTV_RigidTire>("FMTV_RigidTire");
    tire<sedan::Sedan_RigidTire>("Sedan_RigidTire");
    tire<uaz::UAZBUS_RigidTire>("UAZBUS_RigidTire");
    tire<unimog::U401_RigidTire>("U401_RigidTire");
    tire<man::MAN_RigidTire>("MAN_RigidTire");
    wrapper<hmmwv::HMMWV_Full>("HMMWV_Full");
    wrapper<hmmwv::HMMWV_Reduced>("HMMWV_Reduced");
    wrapper<sedan::Sedan>("Sedan");
    wrapper<bmw::BMW_E90>("BMW_E90");
    wrapper<artcar::ARTcar>("ARTcar");
    wrapper<gclass::G500>("G500");
    wrapper<gator::Gator>("Gator");
    wrapper<citybus::CityBus>("CityBus");
    wrapper<jeep::Cherokee>("Cherokee");
    wrapper<unimog::U401>("U401");
    wrapper<uaz::UAZBUS>("UAZBUS");
    wrapper<uaz::UAZBUS_SAE>("UAZBUS_SAE");
    wrapper<duro::Duro>("Duro");
    wrapper<fmtv::LMTV>("LMTV");
    wrapper<fmtv::MTV>("MTV");
    walking_beam = true;
    wrapper<fmtv::MTV>("MTV walking beam");
    wrapper<mrole::mrole_Reduced>("mrole_Reduced");
    wrapper<mrole::mrole_Full>("mrole_Full");
    wrapper<man::MAN_5t>("MAN_5t");
    wrapper<man::MAN_7t>("MAN_7t");
    wrapper<man::MAN_10t>("MAN_10t");
    wrapper<kraz::Kraz>("Kraz");
    if (!csv || !table || !wheels || !contacts)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
flags=(-std=c++20 -O0 -DNDEBUG -fno-access-control -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include"
    -I"$build" -isystem "$eigen")
sources=("$tmp/main.cpp")
libraries=(-lChrono_vehicle -lChrono_core -ldl)
if [ -e "$build/lib/libChronoModels_vehicle.so" ]; then
    libraries=(-lChronoModels_vehicle "${libraries[@]}")
else
    flags+=(-DCH_API_COMPILE_MODELS)
    while IFS= read -r file; do sources+=("$file"); done < <(
        find "$models"/{artcar,bmw,citybus,duro,feda,gator,gclass,generic,hmmwv,jeep,kraz,man,mrole,mtv,sedan,uaz,unimog} \
            -name '*.cpp' ! -name '*AIDriver*' ! -name '*ANCF*' ! -name '*Reissner*' | sort)
fi
"${CXX:-$compiler}" "${flags[@]}" "${sources[@]}" -L"$build/lib" -Wl,-rpath,"$build/lib" "${libraries[@]}" -o "$tmp/shapes"
"$tmp/shapes" "$out" "$root" > "$tmp/log"
