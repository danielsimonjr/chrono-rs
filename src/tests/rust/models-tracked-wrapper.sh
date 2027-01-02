#!/usr/bin/env bash
# Usage: bash models-tracked-wrapper.sh BUILD OUT
# Builds the wrapper classes m113::M113 and marder::Marder for a list of option cases, calls Initialize and writes
# OUT/wrapper.csv, rows of two kinds:
#  - 0, case, then: number of bodies listed below, shoe count left and right, chassis fixed (0/1), chassis COM
#    velocity xyz [m/s], driveline (0 SimpleTrackDriveline, 1 TrackDrivelineBDS), gyration mode (0/1), brake of each
#    side (0 ChTrackBrakeSimple, 1 ChTrackBrakeShafts), engine (-1 none, 0 shafts, 1 simple map, 2 simple),
#    transmission (-1 none, 0 automatic shafts, 1 automatic simple map, 2 automatic simple), track bushings (0/1),
#    track bending RSDA (0/1), double-pin connectors per shoe (0 other shoes, 1, 2), the chassis drag force x [N] of
#    the first external load at the initial velocity (0 without one), the sum of the body masses [kg], then the
#    system that the wrapper made: solver Barzilai-Borwein (0/1), its maximum iterations, gravity z [m/s^2] and the
#    maximum penetration recovery speed [m/s];
#  - 1, case, side (-1 chassis, 0 left, 1 right), kind (0 chassis, 1 sprocket gear, 2 idler carrier, 3 idler wheel,
#    4 suspension arm, 5 road wheel, 6 roller, 7 shoe, 8 left and 9 right double-pin connector, 10 band web segment),
#    index (a web segment: shoe index * 1000 + segment), mass [kg], centre of mass xyz [m] and the rotation of the
#    centre of mass frame e0..e3, then the friction and restitution of its contact material (-1 for a body without
#    contacts), after Initialize. Shoes and their connectors: the first two and the last of each
#    side; web segments of the first shoe.
# and OUT/wrapper-visual.csv, the shapes that the Set*VisualizationType methods of the wrappers add after Initialize,
# one row per shape: vehicle (0 M113 single pin, 1 M113 band bushing, 2 Marder, 3 M113 double pin with one connector,
# 4 M113 double pin with two connectors and track bushings), run r (0 to 3: subsystem k of sprocket, idler,
# suspension, idler wheel, road wheel, roller, track shoe, chassis gets the type (k + r) % 4 of NONE, PRIMITIVES,
# MESH, COLLISION; the shoes of vehicles 2, 3 and 4 get NONE for MESH, since their classes name a file that
# data/vehicle does not hold and the compiled class then crashes), side, body kind and index as in
# wrapper.csv (shoe 0, its connectors and its web segments), shape index in the visual model of the body (-1 for a body
# without shapes), shape type (0 triangle mesh, 1 cylinder, 2 box, 3 line, 4 sphere, 9 other), vertex and face
# count of a mesh (0 otherwise), the size (box lengths xyz, cylinder radius, height and 0, else 0) [m], and for boxes
# and cylinders the centre xyz [m] and the z axis xyz of the shape in the frame of the body, the reference frame of
# the chassis (0 otherwise).
# and OUT/wrapper-ancf.csv, the M113 with an ANCF band track (the comment of its function lists the groups).
# The brake columns of cases 1, 5 and 6 of the archived wrapper.csv are historical: before #996 every M113 assembly
# built the simple brake and the Marder assembly the shafts brake. The C++ now builds the requested brake, so a new
# file differs there. Rust replays the archived rows with compiled_quirks.
# The cases (see rust/tests/models_tracked_wrapper.rs):
#   0 M113 defaults; 1 M113 double pin with BDS driveline, shafts brake, an initial pose and forward speed;
#   2 M113 double pin with two connectors, track bushings and RSDA, simple engine, fixed chassis with forward speed;
#   3 M113 band bushing, simple map engine and transmission, gyration mode, aerodynamic drag at 3 m/s;
#   4 M113 single pin with track bushings, without the track (CreateTrack(false)), manual transmission;
#   5 Marder defaults; 6 Marder with the simple brake, without the track, simple engine, an initial pose;
#   7 M113 band bushing with track bushings and RSDA (which the band shoes ignore), the CVT transmission (no
#     powertrain) and a fixed chassis; 8 Marder with the shafts brake, simple map engine and transmission, drag, pose
#     and speed; 9 M113 double pin with one connector, track bushings and RSDA, BDS driveline with gyration, simple
#     map engine and shafts transmission; 10 M113 single pin with RSDA only, simple map transmission, backward speed.
# The build needs Chrono_vehicle; the model sources, M113.cpp and Marder.cpp included, are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tracked-wrapper.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>

#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/solver/ChIterativeSolver.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/brake/ChTrackBrakeShafts.h"
#include "chrono_vehicle/tracked_vehicle/driveline/ChTrackDrivelineBDS.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblySegmented.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblyBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBandBushing.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChNodeFEAxyzDD.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeDoublePin.h"
#include "chrono_vehicle/powertrain/ChEngineShafts.h"
#include "chrono_vehicle/powertrain/ChEngineSimpleMap.h"
#include "chrono_vehicle/powertrain/ChEngineSimple.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionShafts.h"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/m113/M113.h"
#include "chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/marder/powertrain/Marder_AutomaticTransmissionSimple.h"
#include "chrono_models/vehicle/marder/Marder.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv, vis_csv;

// The shapes of the part bodies of a wrapper whose subsystems were given their visualization types.
static void visuals(int vehicle, int run, ChTrackedVehicle& t) {
    struct Row {
        int side, kind;
        size_t index;
        ChBody* body;
    };
    std::vector<Row> rows{{-1, 0, 0, t.GetChassisBody().get()}};
    for (auto side : {LEFT, RIGHT}) {
        auto a = t.GetTrackAssembly(side);
        rows.push_back({side, 1, 0, a->GetSprocket()->GetGearBody().get()});
        rows.push_back({side, 2, 0, a->GetIdler()->GetCarrierBody().get()});
        rows.push_back({side, 3, 0, a->GetIdler()->GetWheelBody().get()});
        for (size_t i = 0; i < a->GetTrackSuspensions().size(); i++) {
            rows.push_back({side, 4, i, a->GetTrackSuspension(i)->GetCarrierBody().get()});
            rows.push_back({side, 5, i, a->GetTrackSuspension(i)->GetWheelBody().get()});
        }
        for (size_t i = 0; i < a->GetNumRollers(); i++)
            rows.push_back({side, 6, i, a->GetRoller(i)->GetBody().get()});
        auto s = a->GetTrackShoe(0);
        rows.push_back({side, 7, 0, s->GetShoeBody().get()});
        if (auto bb = std::dynamic_pointer_cast<ChTrackShoeBandBushing>(s))
            for (size_t k = 0; k < bb->m_web_segments.size(); k++)
                rows.push_back({side, 10, k, bb->m_web_segments[k].get()});
        if (auto dp = std::dynamic_pointer_cast<ChTrackShoeDoublePin>(s)) {
            rows.push_back({side, 8, 0, dp->m_connector_L.get()});
            if (dp->m_connector_R)
                rows.push_back({side, 9, 0, dp->m_connector_R.get()});
        }
    }
    for (auto& r : rows) {
        const auto model = r.body->GetVisualModel();
        const size_t n = model ? model->GetNumShapes() : 0;
        auto start = [&](long i) { vis_csv << vehicle << ',' << run << ',' << r.side << ',' << r.kind << ',' << r.index << ',' << i; };
        if (n == 0) {
            start(-1);
            vis_csv << ",9,0,0,0,0,0,0,0,0,0,0,0\n";
        }
        for (size_t i = 0; i < n; i++) {
            auto shape = model->GetShape(i);
            int type = 9;
            size_t nv = 0, nf = 0;
            ChVector3d size(0), center(0), axis(0);
            const auto& frame = model->GetShapeFrame(i);
            if (auto m = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(shape)) {
                type = 0;
                nv = m->GetMesh()->GetCoordsVertices().size();
                nf = m->GetMesh()->GetIndicesVertices().size();
            } else if (auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(shape)) {
                type = 1;
                size = ChVector3d(c->GetRadius(), c->GetHeight(), 0);
            } else if (auto b = std::dynamic_pointer_cast<ChVisualShapeBox>(shape)) {
                type = 2;
                size = b->GetLengths();
            } else if (std::dynamic_pointer_cast<ChVisualShapeLine>(shape)) {
                type = 3;
            } else if (std::dynamic_pointer_cast<ChVisualShapeSphere>(shape)) {
                type = 4;
            }
            if (type == 1 || type == 2) {
                center = frame.GetPos();
                axis = frame.GetRot().GetAxisZ();
            }
            start(long(i));
            vis_csv << ',' << type << ',' << nv << ',' << nf;
            for (auto& x : {size, center, axis})
                vis_csv << ',' << x.x() << ',' << x.y() << ',' << x.z();
            vis_csv << '\n';
        }
    }
}

// Subsystem k gets the visualization type (k + run) % 4; track shoes without a mesh file get NONE for MESH.
template <class W>
static void set_visuals(W& m, int run, bool shoe_mesh, bool rollers) {
    const VisualizationType types[] = {VisualizationType::NONE, VisualizationType::PRIMITIVES, VisualizationType::MESH,
                                       VisualizationType::COLLISION};
    auto vis = [&](int k) { return types[(k + run) % 4]; };
    m.SetChassisVisualizationType(vis(7));
    m.SetSprocketVisualizationType(vis(0));
    m.SetIdlerVisualizationType(vis(1));
    m.SetSuspensionVisualizationType(vis(2));
    m.SetIdlerWheelVisualizationType(vis(3));
    m.SetRoadWheelVisualizationType(vis(4));
    if constexpr (std::is_same_v<W, marder::Marder>)
        if (rollers)
            m.SetRollerVisualizationType(vis(5));
    m.SetTrackShoeVisualizationType(vis(6) == VisualizationType::MESH && !shoe_mesh ? VisualizationType::NONE : vis(6));
}

static void record(int c, ChTrackedVehicle& t) {
    struct Row {
        int side, kind;
        size_t index;
        ChBody* body;
    };
    std::vector<Row> rows{{-1, 0, 0, t.GetChassisBody().get()}};
    int connectors = 0;
    bool bushings = false, rsda = false;
    for (auto side : {LEFT, RIGHT}) {
        auto a = t.GetTrackAssembly(side);
        if (auto s = std::dynamic_pointer_cast<ChTrackAssemblySegmented>(a)) {
            bushings = bushings || s->GetBushingData() != nullptr;
            rsda = rsda || s->GetTorqueFunctor() != nullptr;
        }
        rows.push_back({side, 1, 0, a->GetSprocket()->GetGearBody().get()});
        rows.push_back({side, 2, 0, a->GetIdler()->GetCarrierBody().get()});
        rows.push_back({side, 3, 0, a->GetIdler()->GetWheelBody().get()});
        for (size_t i = 0; i < a->GetTrackSuspensions().size(); i++) {
            rows.push_back({side, 4, i, a->GetTrackSuspension(i)->GetCarrierBody().get()});
            rows.push_back({side, 5, i, a->GetTrackSuspension(i)->GetWheelBody().get()});
        }
        for (size_t i = 0; i < a->GetNumRollers(); i++)
            rows.push_back({side, 6, i, a->GetRoller(i)->GetBody().get()});
        const size_t n = a->GetNumTrackShoes();
        for (size_t i = 0; i < n; i++) {
            auto s = a->GetTrackShoe(i);
            if (!s->GetShoeBody())
                break;  // CreateTrack(false): the shoes are not initialized.
            if (i >= 2 && i + 1 < n)
                continue;
            rows.push_back({side, 7, i, s->GetShoeBody().get()});
            if (auto dp = std::dynamic_pointer_cast<ChTrackShoeDoublePin>(s)) {
                connectors = dp->m_connector_R ? 2 : 1;
                rows.push_back({side, 8, i, dp->m_connector_L.get()});
                if (dp->m_connector_R)
                    rows.push_back({side, 9, i, dp->m_connector_R.get()});
            } else if (auto bb = std::dynamic_pointer_cast<ChTrackShoeBandBushing>(s)) {
                if (i == 0)
                    for (size_t k = 0; k < bb->m_web_segments.size(); k++)
                        rows.push_back({side, 10, i * 1000 + k, bb->m_web_segments[k].get()});
            }
        }
    }
    auto code_engine = [](std::shared_ptr<ChEngine> e) {
        return !e ? -1 : std::dynamic_pointer_cast<ChEngineShafts>(e) ? 0 : std::dynamic_pointer_cast<ChEngineSimpleMap>(e) ? 1 : 2;
    };
    // The one-gear AutomaticTransmissionSimple classes derive from ChAutomaticTransmissionSimpleMap.
    auto code_transmission = [](std::shared_ptr<ChTransmission> e) {
        return !e ? -1
                  : std::dynamic_pointer_cast<ChAutomaticTransmissionShafts>(e)                ? 0
                    : std::dynamic_pointer_cast<m113::M113_AutomaticTransmissionSimple>(e)     ? 2
                    : std::dynamic_pointer_cast<marder::Marder_AutomaticTransmissionSimple>(e) ? 2
                                                                                                : 1;
    };
    double drag = 0;
    auto chassis = t.GetChassis();
    if (!chassis->m_external_loads.empty()) {
        ChVector3d force, point, torque;
        chassis->m_external_loads[0]->Update(0, *chassis, force, point, torque);
        drag = force.x();
    }
    double mass = 0;
    for (auto& r : rows)
        mass += r.body->GetMass();
    const ChVector3d v = t.GetChassisBody()->GetPosDt();
    auto brake = [&](VehicleSide s) { return std::dynamic_pointer_cast<ChTrackBrakeShafts>(t.GetTrackAssembly(s)->GetBrake()) ? 1 : 0; };
    csv << 0 << ',' << c << ',' << rows.size() << ',' << t.GetTrackAssembly(LEFT)->GetNumTrackShoes() << ','
        << t.GetTrackAssembly(RIGHT)->GetNumTrackShoes() << ',' << t.GetChassisBody()->IsFixed() << ',' << v.x() << ','
        << v.y() << ',' << v.z() << ',' << (std::dynamic_pointer_cast<ChTrackDrivelineBDS>(t.GetDriveline()) ? 1 : 0)
        << ',' << t.GetDriveline()->m_gyration_mode << ',' << brake(LEFT) << ',' << brake(RIGHT) << ','
        << code_engine(t.GetEngine()) << ',' << code_transmission(t.GetTransmission()) << ',' << bushings << ','
        << rsda << ',' << connectors << ',' << drag << ',' << mass << ','
        << (t.GetSystem()->GetSolver()->GetType() == ChSolver::Type::BARZILAIBORWEIN) << ','
        << t.GetSystem()->GetSolver()->AsIterative()->GetMaxIterations() << ','
        << t.GetSystem()->GetGravitationalAcceleration().z() << ',' << t.GetSystem()->max_penetration_recovery_speed
        << '\n';
    for (auto& r : rows) {
        const ChFrame<> com = r.body->GetFrameCOMToAbs();
        const ChVector3d p = com.GetPos();
        const ChQuaternion<> q = com.GetRot();
        // The first collision shape names the material; a sprocket and a connector meet in custom contacts with
        // their own materials.
        std::shared_ptr<ChContactMaterial> material;
        if (r.kind == 1)
            material = t.GetTrackAssembly(VehicleSide(r.side))->GetSprocket()->GetContactMaterial();
        else if (r.kind == 8 || r.kind == 9)
            material = std::dynamic_pointer_cast<ChTrackShoeSegmented>(t.GetTrackAssembly(VehicleSide(r.side))->GetTrackShoe(r.index))
                           ->GetSprocketContactMaterial();
        else if (auto model = r.body->GetCollisionModel(); model && model->GetNumShapes() > 0)
            material = model->GetShapeInstance(0).shape->GetMaterial();
        csv << 1 << ',' << c << ',' << r.side << ',' << r.kind << ',' << r.index << ',' << r.body->GetMass() << ','
            << p.x() << ',' << p.y() << ',' << p.z() << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ','
            << q.e3() << ',' << (material ? material->GetStaticFriction() : -1) << ',' << (material ? material->GetRestitution() : -1) << '\n';
    }
}

// The vehicle of an M113 with an ANCF band track after Initialize, rows of wrapper-ancf.csv, each led by its group:
//   group 0, belt: case, side, element (0 for 4 nodes, 1 for 8), elements along and across a web, held curvature, shoes,
//     elements, nodes, constraints, contact triangles and
//     contact radius (0 in an NSC system, which gives the belt no contact surface);
//   group 1, tread s: case, side, s, position, rotation;
//   group 2, node k of the web of the shoes 0, 40 and the last: case, side, s, k, position, slope, curvature;
//   group 3, sums over all nodes: case, side, 0, sum of i * position, sum of i * slope;
//   group 4, body: case, side (-1 for the chassis), kind, index, mass, centre of mass, reference position, rotation, for
//     the bodies outside the belt with the kinds of wrapper.csv.
static std::ofstream ancf_csv;
static void ancf(int c, ChTrackShoeBandANCF::ElementType type, int nx, int ny, bool curvature, const ChCoordsys<>& pose, BrakeType brake,
                 ChContactMethod method) {
    // Kept: destructors of the parts reach the system.
    auto& m = *new m113::M113;
    m.SetTrackShoeType(TrackShoeType::BAND_ANCF);
    m.SetANCFTrackShoeElementType(type);
    m.SetANCFTrackShoeNumElements(nx, ny);
    m.SetANCFTrackShoeCurvatureConstraints(curvature);
    m.SetBrakeType(brake);
    m.SetContactMethod(method);
    m.SetInitPosition(pose);
    m.Initialize();
    auto start = [&](int group, int side) { ancf_csv << group << ',' << c << ',' << side; };
    auto num = [&](double x) { ancf_csv << ',' << x; };
    auto vec = [&](const ChVector3d& x) { num(x.x()); num(x.y()); num(x.z()); };
    auto rot = [&](const ChQuaternion<>& q) { num(q.e0()); num(q.e1()); num(q.e2()); num(q.e3()); };
    auto end = [&]() { ancf_csv << '\n'; };
    auto& t = m.GetVehicle();
    auto body = [&](int side, int kind, size_t index, const ChBody& b) {
        start(4, side); num(kind); num(double(index)); num(b.GetMass()); vec(b.GetPos());
        vec(b.GetFrameRefToAbs().GetPos()); rot(b.GetFrameRefToAbs().GetRot()); end();
    };
    body(-1, 0, 0, *t.GetChassisBody());
    for (auto side : {LEFT, RIGHT}) {
        auto a = std::dynamic_pointer_cast<ChTrackAssemblyBandANCF>(t.GetTrackAssembly(side));
        auto mesh = a->GetMesh();
        const size_t n = a->GetNumTrackShoes();
        double constraints = 0;
        for (auto& s : a->m_shoes)
            for (auto& link : s->m_connections)
                constraints += link->GetNumConstraints();
        // Only an SMC system gives the belt a contact surface.
        double faces = 0, radius = 0;
        if (!mesh->GetContactSurfaces().empty()) {
            auto& f = std::dynamic_pointer_cast<fea::ChContactSurfaceMesh>(mesh->GetContactSurface(0))->GetTrianglesXYZ();
            faces = double(f.size());
            radius = std::dynamic_pointer_cast<ChCollisionShapeConnectedTriangle>(
                f[0]->GetCollisionModel()->GetShapeInstance(0).shape)->sradius;
        }
        start(0, side); num(type == ChTrackShoeBandANCF::ElementType::ANCF_8); num(nx); num(ny); num(curvature); num(double(n));
        num(mesh->GetNumElements()); num(mesh->GetNumNodes()); num(constraints); num(faces);
        num(radius);
        end();
        for (size_t s = 0; s < n; s++) {
            start(1, side); num(double(s)); vec(a->GetTrackShoe(s)->GetShoeBody()->GetPos());
            rot(a->GetTrackShoe(s)->GetShoeBody()->GetRot()); end();
        }
        const unsigned per = mesh->GetNumNodes() / unsigned(n);
        ChVector3d p(0), d(0);
        for (unsigned i = 0; i < mesh->GetNumNodes(); i++) {
            auto node = std::dynamic_pointer_cast<fea::ChNodeFEAxyzD>(mesh->GetNode(i));
            p += double(i) * node->GetPos();
            d += double(i) * node->GetSlope1();
            const unsigned s = i / per;
            if (s != 0 && s != 40 && s != n - 1)
                continue;
            auto dd = std::dynamic_pointer_cast<fea::ChNodeFEAxyzDD>(node);
            start(2, side); num(s); num(i % per); vec(node->GetPos()); vec(node->GetSlope1());
            vec(dd ? dd->GetSlope2() : VNULL); end();
        }
        start(3, side); num(0); vec(p); vec(d); end();
        body(side, 1, 0, *a->GetSprocket()->GetGearBody());
        body(side, 2, 0, *a->GetIdler()->GetCarrierBody());
        body(side, 3, 0, *a->GetIdler()->GetWheelBody());
        for (size_t i = 0; i < a->GetTrackSuspensions().size(); i++) {
            body(side, 4, i, *a->GetTrackSuspension(i)->GetCarrierBody());
            body(side, 5, i, *a->GetTrackSuspension(i)->GetWheelBody());
        }
        for (size_t i = 0; i < a->GetNumRollers(); i++)
            body(side, 6, i, *a->GetRoller(i)->GetBody());
    }
}

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    csv.open(std::string(argv[1]) + "/wrapper.csv");
    csv << std::setprecision(17);
    vis_csv.open(std::string(argv[1]) + "/wrapper-visual.csv");
    vis_csv << std::setprecision(17);
    ancf_csv.open(std::string(argv[1]) + "/wrapper-ancf.csv");
    ancf_csv << std::setprecision(17);
    using m113::M113;
    using marder::Marder;
    const ChCoordsys<> pose(ChVector3d(1.5, -2, 0.75), QuatFromAngleZ(0.4));
    {
        M113 m;
        m.Initialize();
        record(0, m.GetVehicle());
    }
    {
        M113 m;
        m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
        m.SetDrivelineType(DrivelineTypeTV::BDS);
        m.SetBrakeType(BrakeType::SHAFTS);
        m.SetInitPosition(pose);
        m.SetInitFwdVel(2.5);
        m.Initialize();
        record(1, m.GetVehicle());
    }
    {
        M113 m;
        m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
        m.SetDoublePinTrackShoeType(DoublePinTrackShoeType::TWO_CONNECTORS);
        m.SetTrackBushings(true);
        m.SetTrackStiffness(true);
        m.SetEngineType(EngineModelType::SIMPLE);
        m.SetChassisFixed(true);
        m.SetInitFwdVel(1.5);
        m.Initialize();
        record(2, m.GetVehicle());
    }
    {
        M113 m;
        m.SetTrackShoeType(TrackShoeType::BAND_BUSHING);
        m.SetEngineType(EngineModelType::SIMPLE_MAP);
        m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
        m.SetGyrationMode(true);
        m.SetAerodynamicDrag(0.5, 5.0, 1.2);
        m.SetInitFwdVel(3);
        m.Initialize();
        record(3, m.GetVehicle());
    }
    {
        M113 m;
        m.SetTrackBushings(true);
        m.CreateTrack(false);
        m.SetTransmissionType(TransmissionModelType::MANUAL_SHAFTS);
        m.Initialize();
        record(4, m.GetVehicle());
    }
    {
        Marder m;
        m.Initialize();
        record(5, m.GetVehicle());
    }
    {
        Marder m;
        m.SetBrakeType(BrakeType::SIMPLE);
        m.CreateTrack(false);
        m.SetEngineType(EngineModelType::SIMPLE);
        m.SetInitPosition(pose);
        m.Initialize();
        record(6, m.GetVehicle());
    }
    {
        M113 m;
        m.SetTrackShoeType(TrackShoeType::BAND_BUSHING);
        m.SetTrackBushings(true);
        m.SetTrackStiffness(true);
        m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_CVT);
        m.SetChassisFixed(true);
        m.Initialize();
        record(7, m.GetVehicle());
    }
    {
        Marder m;
        m.SetBrakeType(BrakeType::SHAFTS);
        m.SetEngineType(EngineModelType::SIMPLE_MAP);
        m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
        m.SetAerodynamicDrag(0.6, 6.0, 1.25);
        m.SetInitPosition(pose);
        m.SetInitFwdVel(4);
        m.Initialize();
        record(8, m.GetVehicle());
    }
    {
        M113 m;
        m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
        m.SetTrackBushings(true);
        m.SetTrackStiffness(true);
        m.SetDrivelineType(DrivelineTypeTV::BDS);
        m.SetGyrationMode(true);
        m.SetEngineType(EngineModelType::SIMPLE_MAP);
        m.Initialize();
        record(9, m.GetVehicle());
    }
    {
        M113 m;
        m.SetTrackStiffness(true);
        m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
        m.SetInitFwdVel(-2);
        m.Initialize();
        record(10, m.GetVehicle());
    }
    for (int run = 0; run < 4; run++) {
        {
            m113::M113 m;
            m.Initialize();
            set_visuals(m, run, true, false);
            visuals(0, run, m.GetVehicle());
        }
        {
            m113::M113 m;
            m.SetTrackShoeType(TrackShoeType::BAND_BUSHING);
            m.Initialize();
            set_visuals(m, run, true, false);
            visuals(1, run, m.GetVehicle());
        }
        {
            marder::Marder m;
            m.Initialize();
            set_visuals(m, run, false, true);
            visuals(2, run, m.GetVehicle());
        }
        for (int two = 0; two < 2; two++) {
            m113::M113 m;
            m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
            if (two) {
                m.SetDoublePinTrackShoeType(DoublePinTrackShoeType::TWO_CONNECTORS);
                m.SetTrackBushings(true);
            }
            m.Initialize();
            set_visuals(m, run, false, false);
            visuals(3 + two, run, m.GetVehicle());
        }
    }
    {
        using Element = ChTrackShoeBandANCF::ElementType;
        ancf(0, Element::ANCF_4, 3, 4, false, ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT), BrakeType::SIMPLE,
             ChContactMethod::NSC);
        ancf(1, Element::ANCF_8, 2, 1, true, pose, BrakeType::SIMPLE, ChContactMethod::SMC);
        ancf(2, Element::ANCF_8, 1, 3, false, ChCoordsys<>(ChVector3d(-0.5, 0.25, 2), QuatFromAngleY(0.2) * QuatFromAngleX(-0.1)),
             BrakeType::SHAFTS, ChContactMethod::SMC);
    }
    if (!csv || !vis_csv || !ancf_csv)
        throw std::runtime_error("failed to write the output");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=("$models"/m113/*.cpp "$models"/m113/*/*.cpp "$models"/marder/*.cpp "$models"/marder/*/*.cpp)
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
mkdir -p "$tmp/files"
"$tmp/reference" "$tmp/files" "$root/data" > "$tmp/log.txt" 2>&1 || { cat "$tmp/log.txt"; exit 1; }
mv "$tmp/files/wrapper.csv" "$tmp/files/wrapper-visual.csv" "$tmp/files/wrapper-ancf.csv" "$out/"
