#!/usr/bin/env bash
# Usage: bash track-outputs.sh BUILD OUT
# (shared Chrono_core and Chrono_vehicle; the sources of the M113 and Marder models are compiled here)
# What the parts of a tracked vehicle draw and write, from the real classes. Headerless cpp.csv, the kind first:
#   0, case, radius, width, delta, points, vertices, faces, normals: ChSprocket::CreateVisualizationMesh of a gear.
#      Cases: 0 M113_SprocketSinglePin_Left.json, 1 M113_SprocketDoublePin_Left.json, 2 M113_SprocketBand_Left.json, 3 the
#      mesh that Marder_SprocketSinglePinLeft adds with VisualizationType::MESH, 4 that of M113_SprocketDoublePinLeft.
#   1, case, vertex xyz        2, case, face vertices, face normals        3, case, normal xyz
#   4, shoe, tread mass, web mass, mass of InitializeInertiaProperties, the box of AddWebContact on the last web segment
#      (centre xyz, size xyz), its collision family. Shoes: 0 M113_TrackShoeBandBushing.json, 1 the M113 class.
#   5, index, r, g, b: ChTrackShoeBand::GetColor
#   6, shoe, name: GetTreadVisualizationMeshName
#   7, shoe, line: a line of the file of WriteTreadVisualizationMesh
#   8, shoe, line: a line of the file of ExportTreadVisualizationMeshPovray
#   9, time after the step, whether the driver has started, sprocket xyz, idler wheel xyz, road wheels xyz: 60 steps of
#      1 ms of the M113 single-pin ChTrackTestRig without a track, with the data driver, a displacement delay of 15 ms and
#      ChSolverSparseLU, SetPlotOutput(0.0035)
#   10, line: a line of the file of PlotOutput of that rig
#   11, message: ChTrackTestRigRoadDriver::GetInfoMessage
# Private and protected members are reached with -fno-access-control.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/outputs.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
#include "chrono/collision/ChCollisionShapeBox.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_models/vehicle/m113/sprocket/M113_SprocketDoublePin.h"
#include "chrono_models/vehicle/m113/track_shoe/M113_TrackShoeBandBushing.h"
#include "chrono_models/vehicle/marder/Marder_SprocketSinglePin.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketBand.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketSinglePin.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRig.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigDataDriver.h"
#include "chrono_vehicle/tracked_vehicle/test_rig/ChTrackTestRigRoadDriver.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeBandBushing.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;
static void Vec(const ChVector3d& v) { csv << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

static void Lines(const std::string& head, const std::string& path) {
    std::ifstream in(path);
    std::string line;
    if (!in)
        throw std::runtime_error("no file " + path);
    while (std::getline(in, line))
        csv << head << ',' << line << '\n';
}

static void Mesh(int id, double radius, double width, double delta, ChTriangleMeshConnected& m) {
    csv << 0 << ',' << id << ',' << radius << ',' << width << ',' << delta << ',' << m.GetCoordsVertices().size() / 8 << ','
        << m.GetCoordsVertices().size() << ',' << m.GetIndicesVertices().size() << ',' << m.GetCoordsNormals().size() << '\n';
    for (const auto& v : m.GetCoordsVertices()) {
        csv << 1 << ',' << id;
        Vec(v);
        csv << '\n';
    }
    for (size_t i = 0; i < m.GetIndicesVertices().size(); i++) {
        const auto &f = m.GetIndicesVertices()[i], &n = m.GetIndicesNormals()[i];
        csv << 2 << ',' << id << ',' << f.x() << ',' << f.y() << ',' << f.z() << ',' << n.x() << ',' << n.y() << ',' << n.z()
            << '\n';
    }
    for (const auto& v : m.GetCoordsNormals()) {
        csv << 3 << ',' << id;
        Vec(v);
        csv << '\n';
    }
}

// The mesh that a sprocket class adds to a gear body of its own.
static void Added(int id, ChSprocket& s) {
    s.m_gear = chrono_types::make_shared<ChBody>();
    s.AddVisualizationAssets(VisualizationType::MESH);
    auto shape = std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.m_gear->GetVisualModel()->GetShape(0));
    Mesh(id, 0.15, 0.03, 0.02, *shape->GetMesh());
}

static void Shoe(int id, ChTrackShoeBandBushing& s, std::shared_ptr<ChChassis> chassis, const std::string& dir) {
    s.ChTrackShoe::Initialize(chassis, VNULL, QUNIT);
    s.InitializeInertiaProperties();
    auto model = s.m_web_segments.back()->GetCollisionModel();
    const auto& shape = model->GetShapeInstance(0);
    auto box = std::dynamic_pointer_cast<ChCollisionShapeBox>(shape.shape);
    csv << 4 << ',' << id << ',' << s.GetTreadMass() << ',' << s.GetWebMass() << ',' << s.m_mass;
    Vec(shape.frame.GetPos());
    Vec(box->GetLengths());
    csv << ',' << model->GetFamily() << '\n';
    const std::string name = s.GetTreadVisualizationMeshName();
    csv << 6 << ',' << id << ',' << name << '\n';
    s.WriteTreadVisualizationMesh(dir);
    s.ExportTreadVisualizationMeshPovray(dir);
    Lines("7," + std::to_string(id), dir + "/" + name + ".obj");
    Lines("8," + std::to_string(id), dir + "/" + name + ".inc");
}

static void Rig(const std::string& data, const std::string& dir) {
    auto& rig = *new ChTrackTestRig(GetVehicleDataFile("M113/track_assembly/M113_TrackAssemblySinglePin_Left.json"), false,
                       ChContactMethod::NSC);
    rig.SetDriver(chrono_types::make_shared<ChTrackTestRigDataDriver>(data + "/vehicle/M113/test_rig/TTR_inputs.dat"));
    rig.SetInitialRideHeight(0.55);
    rig.SetDisplacementLimit(0.15);
    rig.SetDisplacementDelay(0.015);
    rig.SetMaxTorque(5000);
    rig.SetPlotOutput(0.0035);
    rig.Initialize();
    rig.GetSystem()->SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    auto track = rig.GetTrackAssembly();
    for (int k = 0; k < 60; k++) {
        rig.Advance(1e-3);
        csv << 9 << ',' << rig.GetChTime() << ',' << int(rig.m_driver->Started());
        Vec(track->GetSprocket()->GetGearBody()->GetPos());
        Vec(track->GetIdler()->GetWheelBody()->GetPos());
        for (auto s : track->GetTrackSuspensions())
            Vec(s->GetRoadWheel()->GetBody()->GetPos());
        csv << '\n';
    }
    rig.PlotOutput(dir, "rig");
    Lines("10", dir + "/rig.txt");
    // Band shoes on the chassis of the rig.
    auto chassis = rig.GetChassis();
    Shoe(0, *new TrackShoeBandBushing(GetVehicleDataFile("M113/track_shoe/M113_TrackShoeBandBushing.json")), chassis, dir);
    Shoe(1, *new m113::M113_TrackShoeBandBushing("shoe"), chassis, dir);
}

// The parts are leaked: their destructors dereference the bodies of a part that was never initialized.
int main(int, char** argv) {
    const std::string dir = argv[1], data = argv[2];
    SetChronoDataPath(data + "/");
    SetVehicleDataPath(data + "/vehicle/");
    csv.open(dir + "/cpp.csv");
    csv << std::setprecision(17);
    const std::string gears = "M113/sprocket/M113_Sprocket";
    auto& single = *new SprocketSinglePin(GetVehicleDataFile(gears + "SinglePin_Left.json"));
    auto& pair = *new SprocketDoublePin(GetVehicleDataFile(gears + "DoublePin_Left.json"));
    auto& band = *new SprocketBand(GetVehicleDataFile(gears + "Band_Left.json"));
    Mesh(0, 0.15, 0.03, 0.05, *single.CreateVisualizationMesh(0.15, 0.03, 0.05));
    Mesh(1, 0.12, 0.05, 0.06, *pair.CreateVisualizationMesh(0.12, 0.05, 0.06));
    Mesh(2, 0.1, 0.02, 0.07, *band.CreateVisualizationMesh(0.1, 0.02, 0.07));
    Added(3, *new marder::Marder_SprocketSinglePinLeft);
    Added(4, *new m113::M113_SprocketDoublePinLeft);
    for (size_t i : {0, 1, 2, 3, 126}) {
        auto c = ChTrackShoeBand::GetColor(i);
        csv << 5 << ',' << i << ',' << c.R << ',' << c.G << ',' << c.B << '\n';
    }
    Rig(data, dir);
    std::ofstream(dir + "/road.txt") << "0 0\n1 0.1\n2 0\n";
    csv << 11 << ',' << ChTrackTestRigRoadDriver(dir + "/road.txt", 1.0).GetInfoMessage() << '\n';
    return 0;
}
CPP
CPP_FLAGS="-std=c++17 -O2 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS -fno-access-control $abi"
"$compiler" $CPP_FLAGS -I"$root/src" -I"$build" -isystem "$eigen" "$out/outputs.cpp" \
    "$root"/src/chrono_models/vehicle/m113/sprocket/*.cpp \
    "$root"/src/chrono_models/vehicle/m113/track_shoe/M113_TrackShoeBandBushing.cpp \
    "$root"/src/chrono_models/vehicle/marder/Marder_SprocketSinglePin.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/outputs"
"$out/outputs" "$out" "$repo/data"
