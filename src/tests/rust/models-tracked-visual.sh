#!/usr/bin/env bash
# Usage: bash models-tracked-visual.sh BUILD OUT
# Reads what the tracked part classes of the M113 and Marder models hold besides the numbers of models-tracked.sh,
# from the compiled classes, and writes into OUT:
#  - tracked-visual.tsv: per part description of rust/src/vehicle_models/tracked.tsv, the keys that the classes
#    give through their own methods (see models-doc.h for the columns): "Visualization|Mesh" (GetMeshFile of the
#    sprockets and track wheels, the m_meshFile of the band shoes, the vis_model_file of the pin shoes and chassis, relative to the vehicle data directory, the key of
#    the C++ JSON templates), "Visualization|Primitives" (vis_boxes and vis_cylinders of the pin shoes and chassis, in the
#    layout of the templates), "Visualization|Gear Mesh" (radius, width and delta of the
#    ChSprocket::CreateVisualizationMesh call of the sprocket classes that build their mesh instead of reading the file,
#    found by comparing the two meshes), "Vehicle Side" (GetVehicleSide of the track wheels: LEFT or RIGHT), "Guide Pin Type"
#    (GetType of the track shoes: CENTRAL_PIN or LATERAL_PIN), "Tread Visualization Mesh Name"
#    (GetTreadVisualizationMeshName of the band shoe) and "Arm Bushing Data" (getArmBushingData of M113_Suspension
#    built with use_bushings, in the layout of the "Bushing Data" of the templates). This is
#    rust/src/vehicle_models/tracked-visual.tsv.
#  - visual.csv: the visualization shapes that the part classes add, one row per shape: vehicle (0
#    M113_Vehicle_SinglePin, 1 M113_Vehicle_DoublePin, 2 M113_Vehicle_BandBushing, 3 Marder_Vehicle, 4
#    M113_Vehicle_BandANCF, initialized at the origin), visualization type (0 NONE, 1 PRIMITIVES, 2 MESH, set with the Set*VisualizationType methods of the
#    vehicle), side (0 left, 1 right), body kind (1 sprocket gear, 3 idler wheel, 5 road wheel 0, 6 roller 0, 7 shoe
#    0, 10 web segment of shoe 0, then its index), body index, shape index in the visual model of the body (-1 for a
#    body without shapes), shape type (0 triangle mesh, 1 cylinder, 2 box, 3 line, 4 sphere, 9 other, -1 none),
#    vertex count and face count of a mesh (0 for a mesh whose file does not load, and for other shapes), the
#    cylinder radius or 0, then the shape name (text, possibly empty).
# The build needs Chrono_vehicle; the model sources are compiled here.
set -euo pipefail
here=$(dirname "$(realpath "$0")")
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/models-tracked-visual.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <stdexcept>
#include "models-doc.h"

#include "chrono/assets/ChVisualShapeBox.h"
#include "chrono/assets/ChVisualShapeCylinder.h"
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/assets/ChVisualShapeSphere.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/ChTrackShoeBandBushing.h"
#include "chrono_models/vehicle/m113/M113_Chassis.h"
#include "chrono_models/vehicle/m113/M113_IdlerWheel.h"
#include "chrono_models/vehicle/m113/M113_RoadWheel.h"
#include "chrono_models/vehicle/m113/M113_Suspension.h"
#include "chrono_models/vehicle/m113/M113_Vehicle.h"
#include "chrono_models/vehicle/m113/sprocket/M113_SprocketBand.h"
#include "chrono_models/vehicle/m113/sprocket/M113_SprocketDoublePin.h"
#include "chrono_models/vehicle/m113/sprocket/M113_SprocketSinglePin.h"
#include "chrono_models/vehicle/m113/track_shoe/M113_TrackShoeBandANCF.h"
#include "chrono_models/vehicle/m113/track_shoe/M113_TrackShoeBandBushing.h"
#include "chrono_models/vehicle/m113/track_shoe/M113_TrackShoeDoublePin.h"
#include "chrono_models/vehicle/m113/track_shoe/M113_TrackShoeSinglePin.h"
#include "chrono_models/vehicle/marder/Marder_Chassis.h"
#include "chrono_models/vehicle/marder/Marder_IdlerWheel.h"
#include "chrono_models/vehicle/marder/Marder_RoadWheel.h"
#include "chrono_models/vehicle/marder/Marder_SprocketSinglePin.h"
#include "chrono_models/vehicle/marder/Marder_SupportRoller.h"
#include "chrono_models/vehicle/marder/Marder_TrackShoeSinglePin.h"
#include "chrono_models/vehicle/marder/Marder_Vehicle.h"

using namespace chrono;
using namespace chrono::vehicle;
using namespace chrono::vehicle::m113;
using namespace chrono::vehicle::marder;
using modeldoc::Doc;

static std::ofstream table, csv;
static std::string data;

// A path below the vehicle data directory.
static std::string relative(const std::string& path) {
    if (path.compare(0, data.size(), data) != 0)
        throw std::runtime_error("mesh file outside the data directory: " + path);
    return path.substr(data.size());
}

static const char* side_text(VehicleSide s) { return s == LEFT ? "LEFT" : "RIGHT"; }

static void header(Doc& d, const std::string& vehicle, const std::string& name) {
    d.vehicle = vehicle;
    d.name = name;
}

// The mesh file and side of a part class (protected methods, reached with -fno-access-control).
template <class T>
static void wheel(const std::string& vehicle, const std::string& name, T& w) {
    Doc d;
    header(d, vehicle, name);
    d.s("Visualization|Mesh", relative(w.GetMeshFile()));
    d.s("Vehicle Side", side_text(w.GetVehicleSide()));
    d.tsv(table);
}

// The mesh that AddVisualizationAssets(MESH) of a sprocket class adds, on a gear body of its own.
template <class T>
static std::shared_ptr<ChTriangleMeshConnected> sprocket_mesh(T& s) {
    s.m_gear = chrono_types::make_shared<ChBody>();
    s.AddVisualizationAssets(VisualizationType::MESH);
    auto shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.m_gear->GetVisualModel()->GetShape(0));
    s.m_gear->GetVisualModel()->Clear();
    return shape ? shape->GetMesh() : nullptr;
}

// A sprocket class that builds its mesh with ChSprocket::CreateVisualizationMesh in place of reading its mesh
// file gets the key "Visualization|Gear Mesh" with the radius, width and delta of the call: the mesh of the class
// equals the mesh of the call, vertex for vertex.
template <class T>
static void sprocket(const std::string& vehicle, const std::string& name, T& s) {
    Doc d;
    header(d, vehicle, name);
    d.s("Visualization|Mesh", relative(s.GetMeshFile()));
    auto mesh = sprocket_mesh(s);
    const double radius = 0.15, width = 0.03, delta = 0.02;
    auto gear = s.CreateVisualizationMesh(radius, width, delta);
    if (mesh && mesh->GetCoordsVertices() == gear->GetCoordsVertices() &&
        mesh->GetIndicesVertices() == gear->GetIndicesVertices())
        d.v("Visualization|Gear Mesh", {radius, width, delta});
    d.tsv(table);
}

static const char* pin_text(GuidePinType t) { return t == GuidePinType::CENTRAL_PIN ? "CENTRAL_PIN" : "LATERAL_PIN"; }

// The boxes and cylinders of a ChBodyGeometry and its mesh file, with the keys of the C++ JSON templates.
static void geometry(Doc& d, const utils::ChBodyGeometry& g) {
    if (!g.vis_spheres.empty() || !g.vis_meshes.empty())
        throw std::runtime_error("shapes without a key");
    size_t n = 0;
    auto key = [&] { return "Visualization|Primitives[" + std::to_string(n++) + "]|"; };
    for (auto& b : g.vis_boxes) {
        const auto k = key();
        d.s(k + "Type", "BOX");
        d.v3(k + "Location", b.pos);
        d.v(k + "Orientation", {b.rot.e0(), b.rot.e1(), b.rot.e2(), b.rot.e3()});
        d.v3(k + "Dimensions", b.dims);
    }
    for (auto& c : g.vis_cylinders) {
        const auto k = key();
        d.s(k + "Type", "CYLINDER");
        d.v3(k + "Location", c.pos);
        d.v3(k + "Axis", c.rot.GetAxisZ());
        d.n(k + "Radius", c.radius);
        d.n(k + "Length", c.length);
    }
    d.s("Visualization|Mesh", relative(g.vis_model_file));
}

static void chassis(const std::string& vehicle, const std::string& name, ChRigidChassis& c) {
    Doc d;
    header(d, vehicle, name);
    geometry(d, c.m_geometry);
    d.tsv(table);
}

static void shoe(const std::string& vehicle, const std::string& name, ChTrackShoe& s) {
    Doc d;
    header(d, vehicle, name);
    d.s("Guide Pin Type", pin_text(s.GetType()));
    if (auto b = dynamic_cast<ChTrackShoeSegmented*>(&s))
        geometry(d, b->m_geometry);
    if (auto b = dynamic_cast<M113_TrackShoeBandBushing*>(&s)) {
        d.s("Visualization|Mesh", M113_TrackShoeBandBushing::m_meshFile);
        d.s("Tread Visualization Mesh Name", b->GetTreadVisualizationMeshName());
    }
    if (auto b = dynamic_cast<M113_TrackShoeBandANCF*>(&s)) {
        d.s("Visualization|Mesh", M113_TrackShoeBandANCF::m_meshFile);
        d.s("Tread Visualization Mesh Name", b->GetTreadVisualizationMeshName());
    }
    d.tsv(table);
}

static void arm_bushing(const std::string& name, VehicleSide side) {
    auto& without = *new M113_Suspension("s", side, 0, false, true);
    if (without.getArmBushingData())
        throw std::runtime_error("bushing data without use_bushings");
    auto& with = *new M113_Suspension("s", side, 0, true, true);
    auto b = with.getArmBushingData();
    if (!b)
        throw std::runtime_error("no bushing data with use_bushings");
    if (b->K_lin_dof != 0 || b->D_lin_dof != 0 || b->K_rot_dof != 0 || b->D_rot_dof != 0)
        throw std::runtime_error("arm bushing with free-axis coefficients");
    Doc d;
    header(d, "m113", name);
    d.n("Arm Bushing Data|Stiffness Linear", b->K_lin);
    d.n("Arm Bushing Data|Damping Linear", b->D_lin);
    d.n("Arm Bushing Data|Stiffness Rotational", b->K_rot);
    d.n("Arm Bushing Data|Damping Rotational", b->D_rot);
    d.tsv(table);
}

static void shapes(int vehicle, int vis, int side, int kind, size_t index, ChBody& body) {
    auto put = [&](int position, int type, size_t nv, size_t nf, double radius, const std::string& name) {
        csv << vehicle << ',' << vis << ',' << side << ',' << kind << ',' << index << ',' << position << ',' << type
            << ',' << nv << ',' << nf << ',' << radius << ',' << name << '\n';
    };
    auto model = body.GetVisualModel();
    const size_t n = model ? model->GetNumShapes() : 0;
    if (n == 0)
        put(-1, -1, 0, 0, 0, "");
    for (size_t i = 0; i < n; i++) {
        auto s = model->GetShape(i);
        if (auto m = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s)) {
            auto mesh = m->GetMesh();
            put(int(i), 0, mesh ? mesh->GetNumVertices() : 0, mesh ? mesh->GetNumTriangles() : 0, 0, m->GetName());
        } else if (auto c = std::dynamic_pointer_cast<ChVisualShapeCylinder>(s)) {
            put(int(i), 1, 0, 0, c->GetRadius(), "");
        } else if (std::dynamic_pointer_cast<ChVisualShapeBox>(s)) {
            put(int(i), 2, 0, 0, 0, "");
        } else if (std::dynamic_pointer_cast<ChVisualShapeLine>(s)) {
            put(int(i), 3, 0, 0, 0, "");
        } else if (std::dynamic_pointer_cast<ChVisualShapeSphere>(s)) {
            put(int(i), 4, 0, 0, 0, "");
        } else {
            put(int(i), 9, 0, 0, 0, "");
        }
    }
}

static void visuals(int vehicle, ChTrackedVehicle& t) {
    t.Initialize(ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT));
    const VisualizationType types[] = {VisualizationType::NONE, VisualizationType::PRIMITIVES, VisualizationType::MESH};
    for (int vis = 0; vis < 3; vis++) {
        t.SetSprocketVisualizationType(types[vis]);
        t.SetIdlerWheelVisualizationType(types[vis]);
        t.SetRoadWheelVisualizationType(types[vis]);
        t.SetRollerVisualizationType(types[vis]);
        // M113_TrackShoeDoublePin names a mesh file that data/vehicle does not hold
        // (M113_TrackShoeDoublePin.cpp:115), and ChBodyGeometry then crashes with MESH: only the band shoes, whose
        // shapes are compared, get a visualization type.
        if (vehicle == 2 || vehicle == 4)
            t.SetTrackShoeVisualizationType(types[vis]);
        for (auto side : {LEFT, RIGHT}) {
            auto a = t.GetTrackAssembly(side);
            shapes(vehicle, vis, side, 1, 0, *a->GetSprocket()->GetGearBody());
            shapes(vehicle, vis, side, 3, 0, *a->GetIdler()->GetWheelBody());
            shapes(vehicle, vis, side, 5, 0, *a->GetTrackSuspension(0)->GetWheelBody());
            if (a->GetNumRollers() > 0)
                shapes(vehicle, vis, side, 6, 0, *a->GetRoller(0)->GetBody());
            auto s = a->GetTrackShoe(0);
            if (auto bb = std::dynamic_pointer_cast<ChTrackShoeBandBushing>(s)) {
                shapes(vehicle, vis, side, 7, 0, *bb->GetShoeBody());
                for (size_t k = 0; k < bb->m_web_segments.size(); k++)
                    shapes(vehicle, vis, side, 10, k, *bb->m_web_segments[k]);
            } else if (std::dynamic_pointer_cast<ChTrackShoeBandANCF>(s)) {
                shapes(vehicle, vis, side, 7, 0, *s->GetShoeBody());
            }
        }
    }
}

// The parts are leaked: ChSprocket::~ChSprocket and the other part destructors dereference the bodies of a part
// that was never initialized.
int main(int, char** argv) {
    const std::string dir = argv[1];
    SetChronoDataPath(std::string(argv[2]) + "/");
    data = std::string(argv[2]) + "/vehicle/";
    SetVehicleDataPath(data);
    table.open(dir + "/tracked-visual.tsv");
    csv.open(dir + "/visual.csv");
    csv << std::setprecision(17);
    {
        auto& l = *new M113_SprocketSinglePinLeft();
        auto& r = *new M113_SprocketSinglePinRight();
        sprocket("m113", "M113_SprocketSinglePinLeft", l);
        sprocket("m113", "M113_SprocketSinglePinRight", r);
        auto& il = *new M113_IdlerWheelLeft();
        auto& ir = *new M113_IdlerWheelRight();
        wheel("m113", "M113_IdlerWheelLeft", il);
        wheel("m113", "M113_IdlerWheelRight", ir);
        auto& wl = *new M113_RoadWheelLeft(0);
        auto& wr = *new M113_RoadWheelRight(0);
        wheel("m113", "M113_RoadWheelLeft", wl);
        wheel("m113", "M113_RoadWheelRight", wr);
        arm_bushing("M113_Suspension_Left", LEFT);
        arm_bushing("M113_Suspension_Right", RIGHT);
        auto& s1 = *new M113_TrackShoeSinglePin("s");
        shoe("m113", "M113_TrackShoeSinglePin", s1);
        auto& dl = *new M113_SprocketDoublePinLeft();
        auto& dr = *new M113_SprocketDoublePinRight();
        sprocket("m113", "M113_SprocketDoublePinLeft", dl);
        sprocket("m113", "M113_SprocketDoublePinRight", dr);
        auto& s2 = *new M113_TrackShoeDoublePin("s", DoublePinTrackShoeType::ONE_CONNECTOR);
        shoe("m113", "M113_TrackShoeDoublePin", s2);
        auto& bl = *new M113_SprocketBandLeft();
        auto& br = *new M113_SprocketBandRight();
        sprocket("m113", "M113_SprocketBandLeft", bl);
        sprocket("m113", "M113_SprocketBandRight", br);
        auto& s3 = *new M113_TrackShoeBandBushing("s");
        shoe("m113", "M113_TrackShoeBandBushing", s3);
        auto& s4 = *new M113_TrackShoeDoublePin("s", DoublePinTrackShoeType::TWO_CONNECTORS);
        shoe("m113", "M113_TrackShoeDoublePinTwoConnectors", s4);
    }
    {
        auto& l = *new Marder_SprocketSinglePinLeft();
        auto& r = *new Marder_SprocketSinglePinRight();
        sprocket("marder", "Marder_SprocketSinglePinLeft", l);
        sprocket("marder", "Marder_SprocketSinglePinRight", r);
        auto& il = *new Marder_IdlerWheelLeft();
        auto& ir = *new Marder_IdlerWheelRight();
        wheel("marder", "Marder_IdlerWheelLeft", il);
        wheel("marder", "Marder_IdlerWheelRight", ir);
        auto& wl = *new Marder_RoadWheelLeft(0);
        auto& wr = *new Marder_RoadWheelRight(0);
        wheel("marder", "Marder_RoadWheelLeft", wl);
        wheel("marder", "Marder_RoadWheelRight", wr);
        auto& rl = *new Marder_SupportRollerLeft(0);
        auto& rr = *new Marder_SupportRollerRight(0);
        wheel("marder", "Marder_SupportRollerLeft", rl);
        wheel("marder", "Marder_SupportRollerRight", rr);
        auto& s = *new Marder_TrackShoeSinglePin("s");
        shoe("marder", "Marder_TrackShoeSinglePin", s);
    }
    {
        auto& s = *new M113_TrackShoeBandANCF("s", ChTrackShoeBandANCF::ElementType::ANCF_4, false);
        shoe("m113", "M113_TrackShoeBandANCF", s);
        auto& cm = *new M113_Chassis("Chassis", false, CollisionType::NONE);
        chassis("m113", "M113_Chassis", cm);
        auto& cr = *new Marder_Chassis("Chassis", false, CollisionType::NONE);
        chassis("marder", "Marder_Chassis", cr);
    }
    {
        M113_Vehicle_SinglePin m(false, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, false, false, false, ChContactMethod::NSC);
        visuals(0, m);
    }
    {
        M113_Vehicle_DoublePin m(false, DoublePinTrackShoeType::ONE_CONNECTOR, DrivelineTypeTV::BDS, BrakeType::SIMPLE, false,
                                 false, false, ChContactMethod::NSC);
        visuals(1, m);
    }
    {
        M113_Vehicle_BandBushing m(false, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, false, ChContactMethod::NSC);
        visuals(2, m);
    }
    {
        Marder_Vehicle m(false, TrackShoeType::SINGLE_PIN, DrivelineTypeTV::SIMPLE, BrakeType::SIMPLE, ChContactMethod::NSC);
        visuals(3, m);
    }
    {
        // The contact surface of the belt needs a collision system (ChTrackAssemblyBandANCF::Assemble).
        ChSystemSMC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        M113_Vehicle_BandANCF m(false, ChTrackShoeBandANCF::ElementType::ANCF_4, false, 1, 1, DrivelineTypeTV::SIMPLE,
                                BrakeType::SIMPLE, false, &sys);
        visuals(4, m);
    }
    if (!table || !csv)
        throw std::runtime_error("failed to write the outputs");
}
CPP
models="$root/src/chrono_models/vehicle"
sources=()
for f in "$models"/m113/*.cpp "$models"/m113/*/*.cpp "$models"/marder/*.cpp "$models"/marder/*/*.cpp; do
    case "$f" in */M113.cpp | */Marder.cpp) ;; *) sources+=("$f") ;; esac
done
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control \
    -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "${sources[@]}" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
mkdir -p "$tmp/files"
"$tmp/reference" "$tmp/files" "$root/data" > "$tmp/log.txt" 2>&1 || { cat "$tmp/log.txt"; exit 1; }
mv "$tmp/files/tracked-visual.tsv" "$tmp/files/visual.csv" "$out/"
