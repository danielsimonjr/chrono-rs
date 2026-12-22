#!/usr/bin/env bash
# Usage: bash track-parts.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Loads the track shoe, sprocket and track assembly description files of the tracked vehicles with the real
# Chrono file constructors (TrackShoeSinglePin, TrackShoeDoublePin, SprocketSinglePin, SprocketDoublePin,
# TrackAssemblySinglePin, TrackAssemblyDoublePin) and prints what each object holds.
# Headerless cpp.csv. Every row starts with: group (0 shoe, 1 sprocket, 2 assembly, 3 brake), file index in the list
# below, then the numbers that the Rust to_numbers methods return:
#   shoe:     kind (0 single pin, 1 double pin), height, mass, inertia xyz, guide pin xyz, then for a single
#             pin: pitch, cylinder radius, front, rear, cylinder material; for a double pin: topology (0 one
#             connector, 1 two), width, length, connector length, radius, width, mass, inertia xyz, connector
#             material. Then the material count, 4 numbers per material (friction, restitution, normal
#             stiffness, normal damping, as the floats of ChContactMaterialData), the shape count and 13
#             numbers per shape (kind 0 sphere or 1 box, material, ground flag, centre xyz, rotation wxyz,
#             size xyz or radius).
#   sprocket: kind (0 single pin, 1 double pin), teeth, mass, inertia xyz, axle inertia, separation, backlash,
#             material (4), addendum radius, arc radius, assembly radius, arc centers radius or arc center
#             height, arc center offset (0 for a single pin).
#   assembly: kind, shoe count, suspension count, roller count, sprocket and idler locations, RSDA flag with
#             stiffness and damping, bushing flag with the eight bushing values, suspension locations, roller
#             locations, sprocket teeth, sprocket assembly radius, idler wheel radius, road wheel radii and
#             roller radii.
#   brake:    kind (0 TrackBrakeSimple, 1 TrackBrakeShafts), maximum torque, shaft inertia (0 for a simple brake).
#   sprocket kind 2 (SprocketBand): addendum radius, arc radius, assembly radius, outer radius, base width, tip width,
#             tooth depth in place of the five profile numbers.
# The list of files is the same as in rust/tests/track_parts.rs and rust/tests/track_parts.mjs.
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
abi=${CH_REF_ABI_FLAGS:-}
cat > "$out/parts.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>
#include "chrono/input_output/ChUtilsJSON.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/tracked_vehicle/brake/TrackBrakeShafts.h"
#include "chrono_vehicle/tracked_vehicle/brake/TrackBrakeSimple.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketBand.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/sprocket/SprocketSinglePin.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyBandBushing.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblyDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/TrackAssemblySinglePin.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeDoublePin.h"
#include "chrono_vehicle/tracked_vehicle/track_shoe/TrackShoeSinglePin.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;
static void Put(double v) { csv << ',' << v; }
static void Vec(const ChVector3d& v) { Put(v.x()); Put(v.y()); Put(v.z()); }
static void Mat(const ChContactMaterialData& m) { Put(m.mu); Put(m.cr); Put(m.kn); Put(m.gn); }
static void Head(int group, int file) { csv << group << ',' << file; }
static void Step(const char* what, const std::string& path) { std::cerr << what << ' ' << path << std::endl; }

struct ShoeSingle : public TrackShoeSinglePin {
    using TrackShoeSinglePin::TrackShoeSinglePin;
    const utils::ChBodyGeometry& Geo() const { return m_geometry; }
    const ChContactMaterialData& Sprk() const { return m_shoe_sprk_minfo; }
};
struct ShoeDouble : public TrackShoeDoublePin {
    using TrackShoeDoublePin::TrackShoeDoublePin;
    const utils::ChBodyGeometry& Geo() const { return m_geometry; }
    const ChContactMaterialData& Sprk() const { return m_shoe_sprk_minfo; }
    double Topology() const { return m_topology == DoublePinTrackShoeType::ONE_CONNECTOR ? 0 : 1; }
};

static void Geometry(const utils::ChBodyGeometry& g, const utils::ChBodyGeometry& ground) {
    if (!g.coll_cylinders.empty() || !g.coll_hulls.empty() || !g.coll_meshes.empty())
        throw std::runtime_error("only sphere and box collision shapes are compared");
    Put(g.materials.size());
    for (const auto& m : g.materials)
        Mat(m);
    Put(g.coll_spheres.size() + g.coll_boxes.size());
    for (const auto& s : g.coll_spheres) {
        bool on = false;
        for (const auto& t : ground.coll_spheres)
            on = on || (t.pos == s.pos && t.radius == s.radius && t.matID == s.matID);
        Put(0); Put(s.matID); Put(on); Vec(s.pos); Put(0); Put(0); Put(0); Put(0); Put(s.radius); Put(0); Put(0);
    }
    for (const auto& b : g.coll_boxes) {
        bool on = false;
        for (const auto& t : ground.coll_boxes)
            on = on || (t.pos == b.pos && t.dims == b.dims && t.matID == b.matID);
        Put(1); Put(b.matID); Put(on); Vec(b.pos);
        Put(b.rot.e0()); Put(b.rot.e1()); Put(b.rot.e2()); Put(b.rot.e3());
        Vec(b.dims);
    }
}

static void Shoe(int file, const std::string& path, bool single) {
    Step("shoe", path);
    Head(0, file);
    if (single) {
        ShoeSingle s(GetVehicleDataFile(path));
        Put(0); Put(s.GetHeight()); Put(s.GetShoeMass()); Vec(s.GetShoeInertia()); Vec(s.GetLateralContactPoint());
        Put(s.GetPitch()); Put(s.GetCylinderRadius()); Put(s.GetFrontCylinderLoc()); Put(s.GetRearCylinderLoc());
        Mat(s.Sprk());
        Geometry(s.Geo(), s.GetGroundContactGeometry());
    } else {
        ShoeDouble s(GetVehicleDataFile(path));
        Put(1); Put(s.GetHeight()); Put(s.GetShoeMass()); Vec(s.GetShoeInertia()); Vec(s.GetLateralContactPoint());
        Put(s.Topology()); Put(s.GetShoeWidth()); Put(s.GetShoeLength()); Put(s.GetConnectorLength());
        Put(s.GetConnectorRadius()); Put(s.GetConnectorWidth()); Put(s.GetConnectorMass());
        Vec(s.GetConnectorInertia());
        Mat(s.Sprk());
        Geometry(s.Geo(), s.GetGroundContactGeometry());
    }
    csv << '\n';
}

static ChContactMaterialData SprocketMaterial(const std::string& path) {
    rapidjson::Document d;
    ReadFileJSON(GetVehicleDataFile(path), d);
    return ReadMaterialInfoJSON(d["Contact Material"]);
}

static void Sprocket(int file, const std::string& path, int kind) {
    Step("sprocket", path);
    Head(1, file);
    if (kind == 0) {
        // ChSprocket::~ChSprocket dereferences the null gear body of a sprocket that was never initialised:
        // the objects are leaked on purpose.
        SprocketSinglePin& s = *new SprocketSinglePin(GetVehicleDataFile(path));
        Put(0); Put(s.GetNumTeeth()); Put(s.GetGearMass()); Vec(s.GetGearInertia()); Put(s.GetAxleInertia());
        Put(s.GetSeparation()); Put(s.GetLateralBacklash()); Mat(SprocketMaterial(path));
        Put(s.GetAddendumRadius()); Put(s.GetArcRadius()); Put(s.GetAssemblyRadius()); Put(s.GetArcCentersRadius());
        Put(0);
    } else if (kind == 2) {
        SprocketBand& s = *new SprocketBand(GetVehicleDataFile(path));
        Put(2); Put(s.GetNumTeeth()); Put(s.GetGearMass()); Vec(s.GetGearInertia()); Put(s.GetAxleInertia());
        Put(s.GetSeparation()); Put(s.GetLateralBacklash()); Mat(SprocketMaterial(path));
        Put(s.GetAddendumRadius()); Put(s.GetArcRadius()); Put(s.GetAssemblyRadius()); Put(s.GetOuterRadius());
        Put(s.GetBaseWidth()); Put(s.GetTipWidth()); Put(s.GetToothDepth());
    } else {
        SprocketDoublePin& s = *new SprocketDoublePin(GetVehicleDataFile(path));
        Put(1); Put(s.GetNumTeeth()); Put(s.GetGearMass()); Vec(s.GetGearInertia()); Put(s.GetAxleInertia());
        Put(s.GetSeparation()); Put(s.GetLateralBacklash()); Mat(SprocketMaterial(path));
        Put(s.GetAddendumRadius()); Put(s.GetArcRadius()); Put(s.GetAssemblyRadius()); Put(s.GetArcCenterHeight());
        Put(s.GetArcCenterOffset());
    }
    csv << '\n';
}

static void Brake(int file, const std::string& path, bool simple) {
    Step("brake", path);
    Head(3, file);
    if (simple) {
        TrackBrakeSimple& b = *new TrackBrakeSimple(GetVehicleDataFile(path));
        Put(0); Put(b.GetMaxBrakingTorque()); Put(0);
    } else {
        TrackBrakeShafts& b = *new TrackBrakeShafts(GetVehicleDataFile(path));
        Put(1); Put(b.GetMaxBrakingTorque()); Put(b.GetShaftInertia());
    }
    csv << '\n';
}

template <typename A>
static void Assembly(int file, const std::string& path, int kind) {
    Step("assembly", path);
    A& a = *new A(GetVehicleDataFile(path));
    Head(2, file);
    Put(kind); Put(a.GetNumTrackShoes()); Put(a.GetTrackSuspensions().size()); Put(a.GetNumRollers());
    Vec(a.GetSprocketLocation()); Vec(a.GetIdlerLocation());
    // Only the pin assemblies are segmented; a band assembly has no functor and no bushing data.
    if constexpr (std::is_base_of<ChTrackAssemblySegmented, A>::value) {
        if (auto f = a.GetTorqueFunctor()) {
            ChLinkRSDA link;
            Put(1); Put(f->evaluate(0, 0, -1, 0, link)); Put(f->evaluate(0, 0, 0, -1, link));
        } else {
            Put(0); Put(0); Put(0);
        }
        if (auto b = a.GetBushingData()) {
            Put(1); Put(b->K_lin); Put(b->D_lin); Put(b->K_rot); Put(b->D_rot);
            Put(b->K_lin_dof); Put(b->D_lin_dof); Put(b->K_rot_dof); Put(b->D_rot_dof);
        } else {
            for (int i = 0; i < 9; i++) Put(0);
        }
    } else {
        for (int i = 0; i < 12; i++) Put(0);
    }
    for (size_t i = 0; i < a.GetTrackSuspensions().size(); i++) Vec(a.GetRoadWhelAssemblyLocation(int(i)));
    for (size_t i = 0; i < a.GetNumRollers(); i++) Vec(a.GetRollerLocation(int(i)));
    Put(a.GetSprocket()->GetNumTeeth()); Put(a.GetSprocket()->GetAssemblyRadius());
    Put(a.GetIdler()->GetWheelRadius());
    for (size_t i = 0; i < a.GetTrackSuspensions().size(); i++) Put(a.GetTrackSuspension(i)->GetWheelRadius());
    for (size_t i = 0; i < a.GetNumRollers(); i++) Put(a.GetRoller(i)->GetRadius());
    csv << '\n';
}

int main(int argc, char** argv) {
    if (argc < 3) throw std::runtime_error("usage: parts CSV DATA_ROOT");
    csv.open(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    SetChronoDataPath(data + "/");
    SetVehicleDataPath(data + "/vehicle/");
    const std::vector<std::pair<std::string, bool>> shoes = {
        {"M113/track_shoe/M113_TrackShoeSinglePin.json", true},
        {"M113/track_shoe/M113_TrackShoeDoublePin.json", false},
        {"M113_RS/track_shoe/M113_TrackShoeSinglePin.json", true},
        {"Marder/track_shoe/singlePin.json", true}};
    const std::vector<std::pair<std::string, int>> sprockets = {
        {"M113/sprocket/M113_SprocketSinglePin_Left.json", 0},
        {"M113/sprocket/M113_SprocketSinglePin_Right.json", 0},
        {"M113/sprocket/M113_SprocketDoublePin_Left.json", 1},
        {"M113/sprocket/M113_SprocketDoublePin_Right.json", 1},
        {"M113_RS/sprocket/M113_SprocketSinglePin_Left.json", 0},
        {"M113_RS/sprocket/M113_SprocketSinglePin_Right.json", 0},
        {"Marder/sprocket/sprocketSingle0.json", 0},
        {"Marder/sprocket/sprocketSingle1.json", 0},
        {"M113/sprocket/M113_SprocketBand_Left.json", 2},
        {"M113/sprocket/M113_SprocketBand_Right.json", 2}};
    const std::vector<std::pair<std::string, bool>> brakes = {
        {"M113/brake/M113_TrackBrakeSimple.json", true},
        {"M113/brake/M113_TrackBrakeShafts.json", false},
        {"M113_RS/brake/M113_TrackBrakeSimple.json", true},
        {"M113_RS/brake/M113_TrackBrakeShafts.json", false},
        {"Marder/brake/brake_simple.json", true},
        {"Marder/brake/brake_shafts.json", false}};
    const std::vector<std::pair<std::string, bool>> assemblies = {
        {"M113/track_assembly/M113_TrackAssemblySinglePin_Left.json", true},
        {"M113/track_assembly/M113_TrackAssemblySinglePin_Right.json", true},
        {"M113/track_assembly/M113_TrackAssemblyDoublePin_Left.json", false},
        {"M113/track_assembly/M113_TrackAssemblyDoublePin_Right.json", false},
        {"M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Left.json", true},
        {"M113_RS/track_assembly/M113_TrackAssemblySinglePin_Distance_Right.json", true},
        {"M113_RS/track_assembly/M113_TrackAssemblySinglePin_Translational_Left.json", true},
        {"M113_RS/track_assembly/M113_TrackAssemblySinglePin_Translational_Right.json", true},
        {"Marder/track_assembly/assembly_sp_bushings_shafts_0.json", true},
        {"Marder/track_assembly/assembly_sp_bushings_shafts_1.json", true},
        {"Marder/track_assembly/assembly_sp_bushings_simple_0.json", true},
        {"Marder/track_assembly/assembly_sp_bushings_simple_1.json", true},
        {"Marder/track_assembly/assembly_sp_joints_shafts_0.json", true},
        {"Marder/track_assembly/assembly_sp_joints_shafts_1.json", true}};
    for (size_t i = 0; i < shoes.size(); i++) Shoe(int(i), shoes[i].first, shoes[i].second);
    for (size_t i = 0; i < sprockets.size(); i++) Sprocket(int(i), sprockets[i].first, sprockets[i].second);
    for (size_t i = 0; i < brakes.size(); i++) Brake(int(i), brakes[i].first, brakes[i].second);
    for (size_t i = 0; i < assemblies.size(); i++) {
        if (assemblies[i].second)
            Assembly<TrackAssemblySinglePin>(int(i), assemblies[i].first, 0);
        else
            Assembly<TrackAssemblyDoublePin>(int(i), assemblies[i].first, 1);
    }
    const std::vector<std::string> band_assemblies = {"M113/track_assembly/M113_TrackAssemblyBandBushing_Left.json",
                                                       "M113/track_assembly/M113_TrackAssemblyBandBushing_Right.json"};
    for (size_t i = 0; i < band_assemblies.size(); i++)
        Assembly<TrackAssemblyBandBushing>(int(assemblies.size() + i), band_assemblies[i], 2);
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG $abi -ffunction-sections -fdata-sections -I"$root/src" -I"$here" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -I"$out" -isystem "$eigen" "$out/parts.cpp" \
    "$root/src/chrono_vehicle/ChWorldFrame.cpp" -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/parts"
# The file constructors print one line each to standard output. The CSV goes to its own file.
"$out/parts" "$out/cpp.csv" "$repo/data" > "$out/log.txt"
