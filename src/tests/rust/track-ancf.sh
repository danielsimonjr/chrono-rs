#!/usr/bin/env bash
# Usage: bash track-ancf.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ANCF band tracks of Chrono::Vehicle against the real classes TrackAssemblyBandANCF and TrackShoeBandANCF.
# Headerless track-ancf.csv. Every row starts with: group, case.
#   Case 0: the left M113 track of M113_Vehicle_BandANCF.json, chassis at the origin of the first pose, as the files give
#     it. Case 1: the right track, 4-node elements 2 x 3, angles 0.3, -0.2, 0.7, a node cloud, second pose. Case 2: the
#     left track, 8-node elements 2 x 3 with the curvature constraint, first pose. Case 3: a ring of ten shoes with 4-node
#     elements 2 x 3. Case 4: the same ring with 8-node elements 2 x 1. Case 5: the left track, one 8-node element for a
#     web, no contact surface.
#   group 0, case: element type, elements along and across, curvature flag, contact type (0 none, 1 nodes, 2 faces), the
#     chassis pose (position, rotation), the location of the assembly in the chassis frame.
#   group 1, layers: rubber and steel (density, E, nu, G), three angles, damping, contact material (mu, cr, kn, gn).
#     The steel of the committed rows is historical: the reader lost the steel of the file (#953), and the tests check
#     `compiled_quirks` with it. This script now writes the steel of the file, which also changes the motion of the ring
#     (groups 9 and 10). Keep the committed rows of these groups when you regenerate the file.
#   group 2, counts: elements, nodes, distinct mesh coordinates and constraints that Initialize prints.
#   group 3, shoe s of the listed shoes: s, tread position and rotation, mass, COM and inertia (rows) in the tread frame.
#     The COM and inertia of the committed rows are historical: they hold the mesh of the whole belt (#990), and the tests
#     check `compiled_quirks` with them. This script now writes those of the web of the shoe alone. Keep the committed
#     group 3 rows when you regenerate the file.
#   group 4, web nodes of shoe s: s, k, position, slope and curvature.
#   group 5, elements of shoe s: s, k, the nodes in the numbering of the belt mesh, the two lengths, three layer
#     thicknesses, three layer angles.
#   group 6, connections of shoe s: s, k, node, tread, point, slope link rotation, 1 when the curvature is fixed.
#   group 7, contact surface: number of nodes or faces, radius, family, then the first 40 node or face indices.
#   group 8, sums over the whole belt: node index times position and slope, element index times its node indices.
#   group 9, ring in motion under gravity with tread 0 fixed, after each step: step, then for each shoe the tread
#     position and rotation and the reaction force on the tread of each position link at its own web edge.
#   group 10, web nodes of the ring after the last step: k, position, slope, curvature.
#   group 11, visual shapes: data type, colormap minimum and maximum, shrink flag and factor, smooth, wireframe,
#     undeformed, glyph type, glyph size.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d)
cat > "$tmp/main.cpp" <<'CPP'
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#include "chrono/collision/ChCollisionShapeConnectedTriangle.h"
#include "chrono/collision/ChCollisionShapePoint.h"
#include "chrono/fea/ChContactSurfaceMesh.h"
#include "chrono/fea/ChContactSurfaceNodeCloud.h"
#include "chrono/fea/ChElementShellANCF_3423.h"
#include "chrono/fea/ChElementShellANCF_3833.h"
#include "chrono/fea/ChLinkNodeFrame.h"
#include "chrono/fea/ChLinkNodeSlopeFrame.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/fea/ChNodeFEAxyzDD.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandANCF.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::fea;
using namespace chrono::vehicle;
using Assembly = ChTrackAssemblyBandANCF;
using Shoe = ChTrackShoeBandANCF;

static std::ofstream csv;
static void Put(double v) { csv << ',' << v; }
static void Vec(const ChVector3d& v) { Put(v.x()); Put(v.y()); Put(v.z()); }
static void Rot(const ChQuaternion<>& q) { Put(q.e0()); Put(q.e1()); Put(q.e2()); Put(q.e3()); }
static void Row(int group, int which) { csv << group << ',' << which; }
static void End() { csv << '\n'; }

static int NodesOf(const Shoe& s) {
    int nx = s.GetNumElementsLength(), ny = s.GetNumElementsWidth();
    if (s.m_element_type == Shoe::ElementType::ANCF_4)
        return (nx + 1) * (ny + 1);
    return (nx + 1) * (2 * ny + 1) + nx * (ny + 1);
}

struct Web {
    std::shared_ptr<ChMesh> mesh;
    std::map<const ChNodeBase*, int> index;
    explicit Web(std::shared_ptr<ChMesh> m) : mesh(m) {
        for (unsigned i = 0; i < m->GetNumNodes(); i++)
            index[m->GetNode(i).get()] = int(i);
    }
    std::vector<int> Element(int e) const {
        std::vector<int> ids;
        auto el = mesh->GetElement(e);
        for (unsigned k = 0; k < el->GetNumNodes(); k++)
            ids.push_back(index.at(el->GetNode(k).get()));
        return ids;
    }
};

static void Node(const std::shared_ptr<ChNodeBase>& n) {
    auto d = std::dynamic_pointer_cast<ChNodeFEAxyzD>(n);
    Vec(d->GetPos());
    Vec(d->GetSlope1());
    auto dd = std::dynamic_pointer_cast<ChNodeFEAxyzDD>(n);
    Vec(dd ? dd->GetSlope2() : VNULL);
}

static void Layers(ChElementBase* e) {
    std::vector<double> t, a;
    double lx, ly;
    if (auto s = dynamic_cast<ChElementShellANCF_3423*>(e)) {
        lx = s->GetLengthX();
        ly = s->GetLengthY();
        for (auto& l : s->m_layers) {
            t.push_back(l.GetThickness());
            a.push_back(l.GetFiberAngle());
        }
    } else {
        auto q = dynamic_cast<ChElementShellANCF_3833*>(e);
        lx = q->GetLengthX();
        ly = q->GetLengthY();
        for (auto& l : q->m_layers) {
            t.push_back(l.GetThickness());
            a.push_back(l.GetFiberAngle());
        }
    }
    Put(lx);
    Put(ly);
    for (double v : t)
        Put(v);
    for (double v : a)
        Put(v);
}

// The rows 3 to 6 and 8 of a belt.
static void Belt(int which, const std::vector<std::shared_ptr<Shoe>>& shoes, std::vector<int> listed) {
    Web web(shoes[0]->m_web_mesh);
    const int nodes = NodesOf(*shoes[0]);
    const int elements = shoes[0]->GetNumElementsLength() * shoes[0]->GetNumElementsWidth();
    std::map<const ChBodyFrame*, int> tread;
    for (size_t s = 0; s < shoes.size(); s++)
        tread[shoes[s]->GetShoeBody().get()] = int(s);
    for (int s : listed) {
        auto& shoe = *shoes[s];
        shoe.InitializeInertiaProperties();
        shoe.UpdateInertiaProperties();
        Row(3, which); Put(s); Vec(shoe.GetShoeBody()->GetPos()); Rot(shoe.GetShoeBody()->GetRot());
        Put(shoe.GetMass()); Vec(shoe.GetCOMFrame().GetPos());
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                Put(shoe.GetInertia()(i, j));
        End();
        for (int k = 0; k < nodes; k++) {
            Row(4, which); Put(s); Put(k); Node(web.mesh->GetNode(s * nodes + k)); End();
        }
        for (int k = 0; k < elements; k++) {
            Row(5, which); Put(s); Put(k);
            for (int n : web.Element(s * elements + k))
                Put(n);
            Layers(web.mesh->GetElement(s * elements + k).get());
            End();
        }
        for (size_t k = 0; k + 1 < shoe.m_connections.size(); k += 2) {
            auto p = std::dynamic_pointer_cast<ChLinkNodeFrame>(shoe.m_connections[k]);
            auto d = std::dynamic_pointer_cast<ChLinkNodeSlopeFrame>(shoe.m_connections[k + 1]);
            if (p->m_body != d->m_body || p->m_node.get() != static_cast<ChNodeFEAxyz*>(d->m_node.get()))
                throw std::runtime_error("the links of a node differ");
            auto dd = std::dynamic_pointer_cast<ChNodeFEAxyzDD>(p->m_node);
            Row(6, which); Put(s); Put(double(k / 2)); Put(web.index.at(p->m_node.get())); Put(tread.at(p->m_body.get()));
            Vec(p->m_csys.pos); Rot(d->m_csys.rot); Put(dd && dd->IsSlope2Fixed()); End();
        }
    }
    ChVector3d p, d;
    for (unsigned i = 0; i < web.mesh->GetNumNodes(); i++) {
        auto n = std::dynamic_pointer_cast<ChNodeFEAxyzD>(web.mesh->GetNode(i));
        p += double(i) * n->GetPos();
        d += double(i) * n->GetSlope1();
    }
    double e = 0;
    for (unsigned i = 0; i < web.mesh->GetNumElements(); i++) {
        auto ids = web.Element(i);
        for (size_t k = 0; k < ids.size(); k++)
            e += double(i % 101) * double(k + 1) * ids[k];
    }
    Row(8, which); Vec(p); Vec(d); Put(e); End();
}

static void Head(int which, const Shoe& s, int contact, const ChCoordsys<>& pose, const ChVector3d& at) {
    Row(0, which); Put(s.m_element_type == Shoe::ElementType::ANCF_8); Put(s.GetNumElementsLength());
    Put(s.GetNumElementsWidth()); Put(s.m_constrain_curvature); Put(contact); Vec(pose.pos); Rot(pose.rot); Vec(at); End();
}

static void Contact(int which, const std::shared_ptr<ChMesh>& mesh) {
    Row(7, which);
    if (mesh->GetContactSurfaces().empty()) {
        Put(0); Put(0); Put(0); End();
        return;
    }
    Web web(mesh);
    auto surface = mesh->GetContactSurface(0);
    std::vector<int> ids;
    if (auto cloud = std::dynamic_pointer_cast<ChContactSurfaceNodeCloud>(surface)) {
        Put(double(cloud->GetNumNodes())); Put(std::dynamic_pointer_cast<ChCollisionShapePoint>(cloud->GetNodes()[0]->GetCollisionModel()->GetShapeInstance(0).shape)->GetRadius());
        Put(cloud->GetNodes()[0]->GetCollisionModel()->GetFamily());
        for (int i = 0; i < 40; i++)
            ids.push_back(web.index.at(cloud->GetNodes()[i]->GetNode()));
    } else {
        auto faces = std::dynamic_pointer_cast<ChContactSurfaceMesh>(surface);
        auto& f = faces->GetTrianglesXYZ();
        Put(double(f.size())); Put(std::dynamic_pointer_cast<ChCollisionShapeConnectedTriangle>(f[0]->GetCollisionModel()->GetShapeInstance(0).shape)->sradius); Put(f[0]->GetCollisionModel()->GetFamily());
        for (int i = 0; i < 14; i++)
            for (int k = 0; k < 3 && ids.size() < 40; k++)
                ids.push_back(web.index.at(f[i]->GetNode(k).get()));
    }
    for (int i : ids)
        Put(i);
    End();
}

static std::shared_ptr<Assembly> Track(TrackedVehicle& v, VehicleSide side) {
    return std::static_pointer_cast<Assembly>(v.GetTrackAssembly(side));
}

// Read the actual diagnostic independently of the group 2 calculation.
// The vehicle initializes the left belt first and the right belt second.
static void InitializeAndCheck(TrackedVehicle& vehicle, const ChCoordsys<>& pose) {
    std::ostringstream log;
    auto* previous = std::cout.rdbuf(log.rdbuf());
    try {
        vehicle.Initialize(pose);
    } catch (...) {
        std::cout.rdbuf(previous);
        throw;
    }
    std::cout.rdbuf(previous);
    std::cout << log.str();
    std::istringstream lines(log.str());
    std::string line;
    int belts = 0;
    while (std::getline(lines, line)) {
        const auto at = line.find("num. states:");
        if (at == std::string::npos)
            continue;
        auto belt = Track(vehicle, belts == 0 ? LEFT : RIGHT);
        const auto type = belt->m_shoes[0]->GetElementType();
        const auto per_node = type == Shoe::ElementType::ANCF_4 ? 6u : 9u;
        if (std::stoull(line.substr(at + std::string("num. states:").size())) != belt->GetMesh()->GetNumNodes() * per_node)
            throw std::runtime_error("ANCF track summary does not count each mesh node once");
        ++belts;
    }
    if (belts != 2)
        throw std::runtime_error("expected two ANCF band summaries");
}

static void Vehicle(int which, VehicleSide side, Shoe::ElementType type, int nx, int ny, bool curvature, int contact,
                    const ChCoordsys<>& pose, bool angles) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    // Kept: destructors of the parts reach the system.
    auto& v = *new TrackedVehicle(&sys, GetVehicleDataFile("M113/vehicle/M113_Vehicle_BandANCF.json"));
    auto track = Track(v, side);
    // The other track without a contact surface.
    Track(v, side == LEFT ? RIGHT : LEFT)->SetContactSurfaceType(Assembly::ContactSurfaceType::NONE);
    track->SetContactSurfaceType(Assembly::ContactSurfaceType(contact));
    if (angles)
        track->SetLayerFiberAngles(0.3, -0.2, 0.7);
    for (auto& s : track->m_shoes) {
        s->m_element_type = type;
        s->m_constrain_curvature = curvature;
        auto t = std::static_pointer_cast<TrackShoeBandANCF>(s);
        t->m_num_elements_length = nx;
        t->m_num_elements_width = ny;
    }
    InitializeAndCheck(v, pose);
    Head(which, *track->m_shoes[0], contact, pose, track->m_rel_loc);
    Row(1, which); Put(track->m_rubber_rho); Vec(track->m_rubber_E); Vec(track->m_rubber_nu); Vec(track->m_rubber_G);
    Put(track->m_steel_rho); Vec(track->m_steel_E); Vec(track->m_steel_nu); Vec(track->m_steel_G);
    Put(track->m_angle_1); Put(track->m_angle_2); Put(track->m_angle_3); Put(track->m_alpha);
    auto& m = std::static_pointer_cast<TrackAssemblyBandANCF>(track)->m_mat_info;
    Put(m.mu); Put(m.cr); Put(m.kn); Put(m.gn); End();
    double constraints = 0;
    for (auto& s : track->m_shoes)
        for (auto& c : s->m_connections)
            constraints += c->GetNumConstraints();
    std::size_t coordinates = 0;
    for (const auto& node : track->GetMesh()->GetNodes())
        coordinates += node->GetNumCoordsPosLevel();
    Row(2, which); Put(track->GetMesh()->GetNumElements()); Put(track->GetMesh()->GetNumNodes());
    Put(coordinates); Put(constraints); End();
    Belt(which, track->m_shoes, {0, 1, 40, int(track->GetNumTrackShoes()) - 1});
    Contact(which, track->GetMesh());
    if (which == 0) {
        track->SetVisualizationType(VisualizationType::PRIMITIVES);
        int k = 0;
        for (auto& s : track->GetMesh()->GetVisualModel()->GetShapesFEA()) {
            Row(11, k++); Put(double(s->GetFEMdataType())); Put(s->colorscale_min); Put(s->colorscale_max);
            Put(s->shrink_elements); Put(s->shrink_factor); Put(s->smooth_faces); Put(s->wireframe);
            Put(s->undeformed_reference); Put(double(s->GetFEMglyphType())); Put(s->symbols_thickness); End();
        }
        track->SetVisualizationType(VisualizationType::NONE);
        auto model = track->GetMesh()->GetVisualModel();
        Row(11, k); Put(model ? double(model->GetShapesFEA().size()) : 0); End();
    }
}

// Fewer shoes turn the 8-node elements at the edges inside out: the angle between a tread and its web is pi / SHOES.
static const int SHOES = 10;

static void Ring(int which, Shoe::ElementType type, int nx, int ny) {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(ChVector3d(0.5, 0.3, -9.81));
    // The chassis of a vehicle that is not part of the scene gives the shoes their system.
    auto& v = *new TrackedVehicle(&sys, GetVehicleDataFile("M113/vehicle/M113_Vehicle_BandANCF.json"));
    v.m_chassis->Initialize(&v, ChCoordsys<>(), 0, 0);
    auto chassis = v.GetChassis();
    chassis->GetBody()->SetFixed(true);
    chassis->GetBody()->EnableCollision(false);
    auto mesh = chrono_types::make_shared<ChMesh>();
    sys.Add(mesh);
    auto track = Track(v, LEFT);
    auto mat = [](double r, const ChVector3d& e, const ChVector3d& n, const ChVector3d& g) {
        return chrono_types::make_shared<ChMaterialShellANCF>(r, e, n, g);
    };
    auto rubber = mat(track->m_rubber_rho, track->m_rubber_E, track->m_rubber_nu, track->m_rubber_G);
    auto steel = mat(track->m_steel_rho, track->m_steel_E, track->m_steel_nu, track->m_steel_G);
    std::vector<std::shared_ptr<Shoe>> shoes(track->m_shoes.begin(), track->m_shoes.begin() + SHOES);
    // An equiangular polygon with alternating sides closes.
    const double l0 = shoes[0]->GetToothBaseLength(), l1 = shoes[0]->GetWebLength();
    ChVector3d point(0, 0, 0);
    for (int s = 0; s < SHOES; s++) {
        std::vector<ChCoordsys<>> at;
        for (int k = 0; k < 2; k++) {
            const double a = -(2 * s + k) * CH_PI / SHOES;
            const ChQuaternion<> q = QuatFromAngleY(a);
            const ChVector3d d = q.GetAxisX() * (k ? l1 : l0);
            at.push_back(ChCoordsys<>(point + 0.5 * d, q));
            point += d;
        }
        auto t = std::static_pointer_cast<TrackShoeBandANCF>(shoes[s]);
        t->m_element_type = type;
        t->m_num_elements_length = nx;
        t->m_num_elements_width = ny;
        shoes[s]->SetIndex(s);
        shoes[s]->SetWebMesh(mesh);
        shoes[s]->SetWebMeshProperties(rubber, steel, 0.3, -0.2, 0.7, track->m_alpha);
        shoes[s]->Initialize(chassis, at);
        shoes[s]->GetShoeBody()->EnableCollision(false);
    }
    for (int s = 0; s < SHOES; s++)
        shoes[s]->Connect(shoes[(s + 1) % SHOES], track.get(), chassis.get(), true);
    shoes[0]->GetShoeBody()->SetFixed(true);
    Head(which, *shoes[0], 0, ChCoordsys<>(), VNULL);
    Belt(which, shoes, {0, 1, 2, 5, SHOES - 1});
    auto solver = chrono_types::make_shared<ChSolverSparseLU>();
    sys.SetSolver(solver);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    const int edge = int(shoes[0]->m_connections.size()) / 4;
    for (int i = 1; i <= 10; i++) {
        sys.DoStepDynamics(1e-3);
        Row(9, which); Put(i);
        for (auto& s : shoes) {
            Vec(s->GetShoeBody()->GetPos());
            Rot(s->GetShoeBody()->GetRot());
            ChVector3d sum(0);
            for (int k = 0; k < edge; k++) {
                const ChVector3d force = s->m_connections[2 * k]->GetReaction2().force;
                sum += force;
                Vec(force);
            }
            if ((s->GetTension() - sum).Length() != 0)
                throw std::runtime_error("GetTension is not the sum of the forces of the edge");
        }
        End();
    }
    for (unsigned k = 0; k < mesh->GetNumNodes(); k++) {
        Row(10, which); Put(k); Node(mesh->GetNode(k)); End();
    }
}

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[2]) + "/");
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const ChCoordsys<> first(ChVector3d(0, 0, 0), QUNIT);
    const ChCoordsys<> second(ChVector3d(1.5, -2, 0.7), QuatFromAngleZ(0.4) * QuatFromAngleY(-0.15));
    const auto four = Shoe::ElementType::ANCF_4, eight = Shoe::ElementType::ANCF_8;
    Vehicle(0, LEFT, four, 3, 4, false, 2, first, false);
    Vehicle(1, RIGHT, four, 2, 3, false, 1, second, true);
    Vehicle(2, LEFT, eight, 2, 3, true, 2, first, false);
    Ring(3, four, 2, 3);
    Ring(4, eight, 2, 1);
    Vehicle(5, LEFT, eight, 1, 1, false, 0, first, false);
    if (!csv)
        throw std::runtime_error("failed to write the output");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -I"$root/src" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/main.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/record"
"$tmp/record" "$out/track-ancf.csv" "$repo/data"
