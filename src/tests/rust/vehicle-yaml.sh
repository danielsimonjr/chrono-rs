#!/usr/bin/env bash
# Usage: bash vehicle-yaml.sh BUILD OUT [--mixed] (shared Chrono_core, Chrono_vehicle and Chrono_parsers with YAML and FEA)
# CreateVehicle, GetVehicle, GetTerrain, HasModelData and PrintOutputFileInfo of the real ChParserVehicleYAML. The YAML files
# are the sections of rust/tests/vehicle-yaml-scenes.txt; a JSON file has a name relative to data/. The vehicle is stepped
# as in demo_YAML_vehicle.cpp: Synchronize(time, inputs, terrain), without the terrain if there is none, then Advance and
# DoStepDynamics of the system, which the vehicle does not own.
# Cases (N.yaml):
#   0 Polaris of data/yaml/vehicle with SPARSE_LU, 200 steps    1 HMMWV with 4WD shafts on two patches of RigidObstacle1, NSC, 200 steps
#   2 Marder of data/yaml/vehicle with SPARSE_LU, 40 steps      3 M113 with BDS driveline and shafts, no terrain, 40 steps
#   4 generic vehicle with three axles on a mesh, 100 steps     5 as 0 with 4000 iterations of BARZILAI_BORWEIN
# All part collisions of a tracked vehicle are off (EnableCollision(0)) after CreateVehicle.
#   6 the vehicle of case 1 with a sudden steering input, 60 steps    7 the vehicle of case 0 on the height map bump64.bmp, 200 steps
# Driver inputs of step n of N, u = n / N: throttle min(1, 4 u), steering 0.6 sin(2 pi u), braking max(0, 3.2 (u - 0.75)). Case 6:
# throttle 0.8, steering 0.3 before step 50 and then -0.6, no braking.
# vehicle-yaml.csv, headerless, padded with zeros to 26 numbers, the kind first:
#   0, case, HasModelData, GetVehicle null before CreateVehicle, tracked,
#      GetTerrain null after, OutputEnabled, time step, count of bodies of the vehicle, count of shafts
#   1, case, step, time, GetPos xyz, GetRot e0..e3, GetSpeed, powertrain output torque, engine motor speed, transmission
#      motorshaft speed, gear, driveshaft speed, mass
#   2, case, step, wheel or body (order of the system for a tracked vehicle, every fourth one), position xyz, rotation
#      e0..e3, velocity xyz, angular velocity in world axes xyz
#   3, case, group (0 chassis, 1 suspension, 2 steering, 3 wheel, 4 tire, 5 sprocket, 6 idler wheel, 7 road wheel, 8 shoe),
#      count of the mesh shapes and of the other visual shapes that CreateVehicle adds to the first part of the group
#   4, case, point xyz, GetHeight, GetNormal xyz, GetCoefficientFriction after the last step (a mesh patch
#      answers from the first step on)
#   5, case, whether chassis, each axle or track assembly, each steering and the driveline give output, as counts
# vehicle-yaml-mixed.csv uses rows 0, 1 and 2 of the same format for two 200-step variants of case 1:
#   8 shaft engine and map transmission, 9 map engine and shaft transmission. --mixed runs only these.
# vehicle-yaml-band.csv uses rows 1 and 2 of scene 3 with the BandANCF vehicle, zero driver inputs and two
# 10 microsecond steps with SMC. The case column is 10 * web elements along the belt + elements across it.
# Every fourth body is sampled before stepping and after each step.
# vehicle-yaml.txt: "=== N" and the text of PrintOutputFileInfo after SetOutputDir("OUT").
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-yaml.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/car.cpp" <<'CPP'
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include "chrono_parsers/yaml/ChParserVehicleYAML.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblySegmented.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"
#include "chrono/fea/ChMesh.h"
#include "chrono/assets/ChVisualShapeModelFile.h"
#include "chrono/assets/ChVisualShapeTriangleMesh.h"
using namespace chrono;
using namespace chrono::vehicle;
using chrono::parsers::ChParserVehicleYAML;

static std::FILE* numbers;
static std::ofstream texts;

static void row(std::vector<double> v) {
    v.resize(26, 0.0);
    for (size_t i = 0; i < v.size(); i++)
        std::fprintf(numbers, i ? ",%.17g" : "%.17g", v[i]);
    std::fprintf(numbers, "\n");
}

static void add(std::vector<double>& v, const ChVector3d& p) {
    v.insert(v.end(), {p.x(), p.y(), p.z()});
}

static void body(int c, int step, int index, const ChBody& b) {
    std::vector<double> v = {2, double(c), double(step), double(index)};
    add(v, b.GetPos());
    for (int i = 0; i < 4; i++)
        v.push_back(b.GetRot()[i]);
    add(v, b.GetPosDt());
    add(v, b.GetAngVelParent());
    row(v);
}

static void record(int c, int step, int steps, ChVehicle& vehicle) {
    std::vector<double> v = {1, double(c), double(step), vehicle.GetSystem()->GetChTime()};
    add(v, vehicle.GetPos());
    for (int i = 0; i < 4; i++)
        v.push_back(vehicle.GetRot()[i]);
    auto* w = dynamic_cast<ChWheeledVehicle*>(&vehicle);
    auto* t = dynamic_cast<ChTrackedVehicle*>(&vehicle);
    v.insert(v.end(), {vehicle.GetSpeed(), vehicle.GetPowertrainAssembly()->GetOutputTorque(), vehicle.GetEngine()->GetMotorSpeed(),
                       vehicle.GetTransmission()->GetOutputMotorshaftSpeed(), double(vehicle.GetTransmission()->GetCurrentGear()),
                       w ? w->GetDriveline()->GetOutputDriveshaftSpeed() : t->GetDriveline()->GetOutputDriveshaftSpeed(), vehicle.GetMass()});
    row(v);
    if (step % (steps / 2))
        return;
    int i = 0;
    if (w) {
        for (auto& axle : w->GetAxles())
            for (auto& wheel : axle->GetWheels())
                body(c, step, i++, *wheel->GetSpindle());
        return;
    }
    for (auto& b : vehicle.GetSystem()->GetBodies()) {
        // The last body is the terrain.
        if (i % 4 == 0 && !b->IsFixed())
            body(c, step, i, *b);
        i++;
    }
}

static void shapes(int c, int group, std::shared_ptr<ChBody> b) {
    int mesh = 0, other = 0;
    if (auto model = b->GetVisualModel())
        for (auto& s : model->GetShapeInstances()) {
            bool is_mesh = std::dynamic_pointer_cast<ChVisualShapeModelFile>(s.shape) || std::dynamic_pointer_cast<ChVisualShapeTriangleMesh>(s.shape);
            (is_mesh ? mesh : other)++;
        }
    row({3, double(c), double(group), double(mesh), double(other)});
}

static void run(const std::string& scenes, int c, int steps) {
    ChParserVehicleYAML parser(scenes + "/" + std::to_string(c == 6 ? 1 : c) + ".yaml", true);
    parser.SetOutputDir(scenes);
    parser.m_output_dir = "OUT";
    std::ostringstream info;
    auto* old = std::cout.rdbuf(info.rdbuf());
    std::cout.clear();
    parser.PrintOutputFileInfo();
    std::cout.rdbuf(old);
    std::cout.setstate(std::ios_base::failbit);
    texts << "=== " << c << "\n" << info.str();
    auto sys = parser.CreateSystem();
    bool null = !parser.GetVehicle();
    parser.CreateVehicle(*sys);
    auto vehicle = parser.GetVehicle();
    auto terrain = parser.GetTerrain();
    auto w = std::dynamic_pointer_cast<ChWheeledVehicle>(vehicle);
    auto t = std::dynamic_pointer_cast<ChTrackedVehicle>(vehicle);
    size_t bodies = 0;
    for (auto& b : sys->GetBodies())
        bodies += !b->IsFixed();
    row({0, double(c), double(parser.HasModelData()), double(null), double(!w), double(!terrain), double(parser.OutputEnabled()),
         parser.GetTimestep(), double(bodies), double(sys->GetShafts().size())});
    shapes(c, 0, vehicle->GetChassisBody());
    double groups[4] = {double(vehicle->GetChassis()->OutputEnabled())};
    if (w) {
        shapes(c, 3, w->GetAxle(0)->GetWheel(LEFT)->GetSpindle());
        for (auto& a : w->GetAxles())
            groups[1] += a->m_suspension->OutputEnabled();
        for (auto& s : w->GetSteerings())
            groups[2] += s->OutputEnabled();
        groups[3] = w->GetDriveline()->OutputEnabled();
    } else {
        auto a = t->GetTrackAssembly(LEFT);
        shapes(c, 1, a->GetTrackSuspension(0)->GetCarrierBody());
        shapes(c, 5, a->GetSprocket()->GetGearBody());
        shapes(c, 6, a->GetIdlerWheel()->GetBody());
        shapes(c, 7, a->GetRoadWheel(0)->GetBody());
        shapes(c, 8, a->GetTrackShoe(0)->GetShoeBody());
        for (auto s : {LEFT, RIGHT})
            groups[1] += t->GetTrackAssembly(s)->OutputEnabled();
        groups[3] = t->GetDriveline()->OutputEnabled();
        t->EnableCollision(0);
    }
    row({5, double(c), groups[0], groups[1], groups[2], groups[3]});
    double step = parser.GetTimestep();
    for (int n = 0;; n++) {
        if (n % (steps / 10) == 0)
            record(c, n, steps, *vehicle);
        if (n == steps)
            break;
        DriverInputs in;
        in.m_clutch = 0;
        double u = double(n) / steps;
        in.m_throttle = c == 6 ? 0.8 : std::min(1.0, 4 * u);
        in.m_steering = c == 6 ? (n < 50 ? 0.3 : -0.6) : 0.6 * std::sin(CH_2PI * u);
        in.m_braking = c == 6 ? 0 : std::max(0.0, 3.2 * (u - 0.75));
        double time = sys->GetChTime();
        if (terrain) {
            vehicle->Synchronize(time, in, *terrain);
            terrain->Synchronize(time);
        } else {
            vehicle->Synchronize(time, in);
        }
        vehicle->Advance(step);
        sys->DoStepDynamics(step);
        if (terrain)
            terrain->Advance(step);
    }
    if (terrain)
        for (int i = 0; i < 12; i++) {
            ChVector3d p((c % 5 == 1 ? 90 : -21) + 3.7 * i, 0.8 * i - 4, 5);
            std::vector<double> v = {4, double(c)};
            add(v, p);
            v.push_back(terrain->GetHeight(p));
            add(v, terrain->GetNormal(p));
            v.push_back(terrain->GetCoefficientFriction(p));
            row(v);
        }
}

int main(int argc, char** argv) {
    std::string scenes = argv[1], out = argv[2];
    SetChronoDataPath("");
    SetVehicleDataPath("vehicle/");
    if (argc == 4 && std::string(argv[3]) == "--mixed") {
        numbers = std::fopen((out + "/vehicle-yaml-mixed.csv").c_str(), "w");
        std::cout.setstate(std::ios_base::failbit);
        run(scenes, 8, 200);
        run(scenes, 9, 200);
        std::fclose(numbers);
        return 0;
    }
    if (argc == 4) {
        int resolution = std::stoi(argv[3]);
        size_t length = resolution / 10;
        size_t width = resolution % 10;
        numbers = std::fopen((out + "/vehicle-yaml-band.csv").c_str(), resolution == 11 ? "w" : "a");
        ChParserVehicleYAML parser(scenes + "/3.yaml", false);
        auto sys = parser.CreateSystem();
        parser.CreateVehicle(*sys);
        auto vehicle = std::dynamic_pointer_cast<ChTrackedVehicle>(parser.GetVehicle());
        vehicle->EnableCollision(0);
        if (sys->GetBodies().size() != 238 || sys->GetMeshes().size() != 2)
            return 1;
        size_t shoes = 105;
        for (auto& mesh : sys->GetMeshes()) {
            if (mesh->GetNumNodes() != (length + 1) * (width + 1) * shoes ||
                mesh->GetNumElements() != length * width * shoes)
                return 1;
            ++shoes;
        }
        for (int step = 0; step <= 2; ++step) {
            record(resolution, step, 2, *vehicle);
            if (step < 2) {
                vehicle->Synchronize(sys->GetChTime(), DriverInputs{});
                vehicle->Advance(parser.GetTimestep());
                sys->DoStepDynamics(parser.GetTimestep());
            }
        }
        std::fclose(numbers);
        return 0;
    }
    numbers = std::fopen((out + "/vehicle-yaml.csv").c_str(), "w");
    texts.open(out + "/vehicle-yaml.txt");
    std::cout.setstate(std::ios_base::failbit);
    const int steps[] = {200, 200, 40, 40, 100, 200, 60, 200};
    for (int c = 0; c < 8; c++)
        run(scenes, c, steps[c]);
    std::fclose(numbers);
    return 0;
}
CPP
mkdir "$tmp/scenes"
awk -v dir="$tmp/scenes" '/^=== /{file = dir "/" $2; next} {print > file}' "$root/rust/tests/vehicle-yaml-scenes.txt"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DCHRONO_HAS_YAML -fno-access-control -w \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/car.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_parsers -lChrono_vehicle \
    -lChrono_core -lyaml-cpp -o "$tmp/car"
cd "$root/data"
# In case 1 change exactly one component file name. Keep the shafts driveline and the driver trace.
for n in 8 9; do
    sed "s/hmmwv.yaml/hmmwv-$n.yaml/" "$tmp/scenes/1.yaml" > "$tmp/scenes/$n.yaml"
done
sed 's/AutomaticTransmissionShafts/AutomaticTransmissionSimpleMap/' "$tmp/scenes/hmmwv.yaml" > "$tmp/scenes/hmmwv-8.yaml"
sed 's/EngineShafts/EngineSimpleMap/' "$tmp/scenes/hmmwv.yaml" > "$tmp/scenes/hmmwv-9.yaml"
OMP_NUM_THREADS=1 "$tmp/car" "$tmp/scenes" "$tmp" --mixed
grep -E '^[012],' "$tmp/vehicle-yaml-mixed.csv" > "$out/vehicle-yaml-mixed.csv"
test "$(wc -l < "$out/vehicle-yaml-mixed.csv")" = 48
if [[ ${3:-} == --mixed ]]; then exit 0; fi
"$tmp/car" "$tmp/scenes" "$out"

# Keep the shipped geometry intact. Change only the shell resolution in a temporary data directory.
mkdir -p "$tmp/data/vehicle"
cp -R "$root/data/vehicle/M113" "$tmp/data/vehicle/"
ln -s "$root/data/colormaps" "$tmp/data/colormaps"
cd "$tmp/data"
sed -i 's/SinglePin_BDS/BandANCF/' "$tmp/scenes/m113.yaml"
# The C++ ANCF assembly asserts SMC. With collisions disabled a Release NSC run gave byte-identical rows.
sed -i -e 's/contact_method: NSC/contact_method: SMC/' -e 's/1e-3/1e-5/' "$tmp/scenes/lu_nsc.yaml"
shoe=vehicle/M113/track_shoe/M113_TrackShoeBandANCF.json
for resolution in 11 21 12 22 31 41 13 14 34; do
    sed -e 's/"Number Elements Length": 3/"Number Elements Length": '"${resolution:0:1}"'/' \
        -e 's/"Number Elements Width": 4/"Number Elements Width": '"${resolution:1:1}"'/' "$root/data/$shoe" > "$shoe"
    OMP_NUM_THREADS=1 "$tmp/car" "$tmp/scenes" "$out" "$resolution"
done
