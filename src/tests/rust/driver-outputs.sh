#!/usr/bin/env bash
# Usage: bash driver-outputs.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# OUT/outputs.csv: the data collection of the steering and speed controllers and the path line of the drivers, from
# the real classes on the path of 7 knots below (OUT/path.txt, nine columns). Headerless, 17 significant digits, the
# record kind first:
#   0, controller, step, collecting, time, position xyz, rotation wxyz, velocity xyz: the input of Advance (0.05 s).
#      Controllers: 1 PID, 2 XT, 3 SR, 4 Stanley, 5 pure pursuit, 6 the adaptive speed controller (target speed 12 m/s,
#      following time 2 s, minimum distance 3 m, distance 30 m).
#   1, controller, line, the fields of that line of the WriteOutputFile text as written (7, or 3 for controller 6).
#   2, driver, render point count, colour rgb of the line that the driver adds. Drivers: 0 ChPathFollowerDriver with
#      SetColor(0.25, 0.5, 0.75), 1 ChPathFollowerACCDriver, 2 ChHumanDriver.
#   3, driver, render point, ChLineBezier::Evaluate there (every 19th point).
#   4, step, time, reference frame position xyz, rotation wxyz, velocity xyz, steering, throttle, braking after Advance
#      (0.05 s) of the ACC driver on a vehicle that does not move, with gains set through GetSteeringController and
#      GetSpeedController and SetThresholdThrottle(0.1); target speed 12 m/s, 2 s, 7 m and the distance 40 - 8 step m.
#   5, step, target speed, throttle, braking: ChPathFollowerDriver on the same vehicle with the speed gains (0.4, 0, 0),
#      SetThresholdThrottle(0.4) and SetDesiredSpeed of the row before each Advance.
#   6, group, the values of the enumeration in the order of ChSubsysDefs.h: 0 VehicleSide, 1 WheelLocation,
#      2 VehiclePartTag, 3 TrackedCollisionFlag, 4 VehicleCollisionFamily, 5 OutputInformation.
# OUT/path.inc: ExportPathPovray, the same text for the three drivers.
# OUT/functors.csv: RigidTerrain with one tilted patch and the registered functors of the bits of a mask (1 height,
#   2 point, 4 normal, 8 friction): mask, location xyz, height, point xyz, normal xyz, friction. GetProperties and the
#   four single queries must agree. The functors at (x, y, z): 0.1 x + 0.2 y; (x + 1, y - 1, 0.5 z);
#   (0.6, 0, 0.8); 0.25f + 0.125f |x|.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/driver-outputs.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include "chrono/assets/ChVisualShapeLine.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/driver/ChHumanDriver.h"
#include "chrono_vehicle/driver/ChPathFollowerACCDriver.h"
#include "chrono_vehicle/driver/ChPathFollowerDriver.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static FILE* csv;
static std::string dir;
static void V(const ChVector3d& v) { std::fprintf(csv, ",%.17g,%.17g,%.17g", v.x(), v.y(), v.z()); }
static void Q(const ChQuaternion<>& q) { std::fprintf(csv, ",%.17g,%.17g,%.17g,%.17g", q.e0(), q.e1(), q.e2(), q.e3()); }

static ChFrameMoving<> Pose(int i) {
    double x = -14 + 1.5 * i, yaw = 0.1 * std::sin(0.4 * i);
    ChFrameMoving<> f(ChVector3d(x, 0.5 * std::sin(0.2 * i), 0.6), QuatFromAngleZ(yaw));
    f.SetPosDt(ChVector3d(8 * std::cos(yaw), 8 * std::sin(yaw), 0.1));
    return f;
}

template <class C, class F>
void Collect(int id, C& c, F advance) {
    c.Reset(Pose(0));
    if (c.IsDataAvailable() || c.IsDataCollectionEnabled())
        throw std::runtime_error("collection at the start");
    for (int i = 0; i < 30; i++) {
        if (i == 3 || i == 5 || i == 20) c.StartDataCollection();
        if (i == 11) c.StopDataCollection();
        auto f = Pose(i);
        double t = 0.05 * i;
        std::fprintf(csv, "0,%d,%d,%d,%.17g", id, i, (int)c.IsDataCollectionEnabled(), t);
        V(f.GetPos()); Q(f.GetRot()); V(f.GetPosDt());
        std::fprintf(csv, "\n");
        advance(f, t);
    }
    if (!c.IsDataAvailable()) throw std::runtime_error("no data");
    c.WriteOutputFile(dir + "/log.txt");
    std::ifstream in(dir + "/log.txt");
    std::string line;
    for (int n = 0; std::getline(in, line); n++) {
        line.pop_back();
        for (auto& ch : line) if (ch == '\t') ch = ',';
        std::fprintf(csv, "1,%d,%d,%s\n", id, n, line.c_str());
    }
}

static size_t created[3];
template <class D>
std::string Line(int id, D& driver, ChVehicle& vehicle) {
    // ChPathFollowerACCDriver and ChHumanDriver add the line in the constructor, ChClosedLoopDriver in Initialize.
    size_t before = id > 0 ? created[id] : vehicle.GetSystem()->GetBodies().size();
    driver.Initialize();
    auto road = vehicle.GetSystem()->GetBodies().at(before);
    auto line = std::dynamic_pointer_cast<ChVisualShapeLine>(road->GetVisualShape(0));
    if (line->GetName() != "test_path" || !road->IsFixed()) throw std::runtime_error("line");
    auto n = line->GetNumRenderPoints();
    auto c = line->GetColor();
    std::fprintf(csv, "2,%d,%d,%.17g,%.17g,%.17g\n", id, (int)n, c.R, c.G, c.B);
    for (unsigned i = 0; i < n; i += 19) {
        std::fprintf(csv, "3,%d,%u", id, i);
        V(line->GetLineGeometry()->Evaluate(i / double(n - 1)));
        std::fprintf(csv, "\n");
    }
    driver.ExportPathPovray(dir);
    std::ifstream in(dir + "/test_path.inc");
    return std::string(std::istreambuf_iterator<char>(in), {});
}

struct Height : ChTerrain::HeightFunctor { double operator()(const ChVector3d& p) override { return 0.1 * p.x() + 0.2 * p.y(); } };
struct Point : ChTerrain::PointFunctor { ChVector3d operator()(const ChVector3d& p) override { return ChVector3d(p.x() + 1, p.y() - 1, 0.5 * p.z()); } };
struct Normal : ChTerrain::NormalFunctor { ChVector3d operator()(const ChVector3d& p) override { return ChVector3d(0.6, 0, 0.8); } };
struct Friction : ChTerrain::FrictionFunctor { float operator()(const ChVector3d& p) override { return 0.25f + 0.125f * (float)std::abs(p.x()); } };

int main(int argc, char** argv) {
    dir = argv[2];
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    csv = std::fopen((dir + "/outputs.csv").c_str(), "w");
    std::vector<ChVector3d> knots, in, out;
    for (int i = 0; i < 7; i++) {
        ChVector3d p(-20 + 12 * i, 2 * std::sin(0.9 * i), 0.1), d(4, 0.75 * std::cos(0.9 * i), 0);
        knots.push_back(p); in.push_back(p - d); out.push_back(p + d);
    }
    auto path = std::make_shared<ChBezierCurve>(knots, in, out);
    {
        FILE* f = std::fopen((dir + "/path.txt").c_str(), "w");
        std::fprintf(f, "7 9\n");
        for (int i = 0; i < 7; i++)
            std::fprintf(f, "%.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g %.17g\n", knots[i].x(), knots[i].y(), knots[i].z(),
                         in[i].x(), in[i].y(), in[i].z(), out[i].x(), out[i].y(), out[i].z());
        std::fclose(f);
    }
    const double dt = 0.05;
    auto steer = [&](int id, auto* c) {  // never deleted
        c->SetLookAheadDistance(5);
        if (c->GetPath() != path) throw std::runtime_error("path");
        Collect(id, *c, [&](const ChFrameMoving<>& f, double t) { c->Advance(f, t, dt); });
    };
    steer(1, new ChPathSteeringControllerPID(path));
    steer(2, new ChPathSteeringControllerXT(path, 0.5));
    steer(3, new ChPathSteeringControllerSR(path, false, 0.5, 2.5));
    steer(4, new ChPathSteeringControllerStanley(path, 0.5));
    steer(5, new ChPathSteeringControllerPP(path, 0.5, 2.5));
    auto speed = new ChAdaptiveSpeedController;
    Collect(6, *speed, [&](const ChFrameMoving<>& f, double t) { speed->Advance(f, 12, 2, 3, 30, t, dt); });

    WheeledVehicle vehicle(GetVehicleDataFile("hmmwv/vehicle/HMMWV_Vehicle_4WD.json"), ChContactMethod::SMC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(-10, 1, 0.5), QuatFromAngleZ(0.05)), 5);
    ChPathFollowerDriver a(vehicle, path, "test_path", 12);
    a.SetColor(ChColor(0.25f, 0.5f, 0.75f));
    created[1] = vehicle.GetSystem()->GetBodies().size();
    ChPathFollowerACCDriver b(vehicle, path, "test_path", 12, 2, 7, 40);
    created[2] = vehicle.GetSystem()->GetBodies().size();
    ChHumanDriver c(vehicle, path, "test_path", 5.0, 0.5, 2.5);
    auto ta = Line(0, a, vehicle), tb = Line(1, b, vehicle), tc = Line(2, c, vehicle);
    if (ta != tb || ta != tc) throw std::runtime_error("PovRay texts differ");
    std::ofstream(dir + "/path.inc") << ta;
    b.GetSteeringController().SetGains(0.5, 0.1, 0.02);
    b.GetSteeringController().SetLookAheadDistance(6);
    b.GetSpeedController().SetGains(0.3, 0.05, 0.01);
    b.SetThresholdThrottle(0.1);
    b.Reset();
    for (int i = 0; i < 6; i++) {
        b.SetCurrentDistance(40 - 8 * i);
        const auto& f = vehicle.GetRefFrame();
        std::fprintf(csv, "4,%d,%.17g", i, vehicle.GetChTime());
        V(f.GetPos()); Q(f.GetRot()); V(f.GetPosDt());
        b.Advance(dt);
        std::fprintf(csv, ",%.17g,%.17g,%.17g\n", b.GetSteering(), b.GetThrottle(), b.GetBraking());
    }
    a.GetSpeedController().SetGains(0.4, 0, 0);
    a.SetThresholdThrottle(0.4);
    a.Reset();
    const double targets[] = {7, 6.8, 4.9, 4.8, 6.1, 5.9, 4.5, 4.2, 5.5, 4};
    for (int i = 0; i < 10; i++) {
        a.SetDesiredSpeed(targets[i]);
        a.Advance(dt);
        std::fprintf(csv, "5,%d,%.17g,%.17g,%.17g\n", i, targets[i], a.GetThrottle(), a.GetBraking());
    }
    std::fprintf(csv, "6,0,%d,%d\n6,1,%d,%d,%d\n", LEFT, RIGHT, SINGLE, INNER, OUTER);
    std::fprintf(csv, "6,2");
    for (int tag : {CHASSIS, CHASSIS_REAR, SUBCHASSIS, SUSPENSION, STEERING, ANTIROLLBAR, WHEEL, TIRE, SPROCKET, IDLER, TRACK_WHEEL, SHOE,
                    TRACK_SUSPENSION})
        std::fprintf(csv, ",%d", tag);
    std::fprintf(csv, "\n6,3");
    using namespace TrackedCollisionFlag;
    for (int f : {TrackedCollisionFlag::NONE, TrackedCollisionFlag::CHASSIS, SPROCKET_LEFT, SPROCKET_RIGHT, IDLER_LEFT, IDLER_RIGHT,
                  WHEELS_LEFT, WHEELS_RIGHT, SHOES_LEFT, SHOES_RIGHT, ROLLERS_LEFT, ROLLERS_RIGHT, TrackedCollisionFlag::ALL})
        std::fprintf(csv, ",%d", f);
    using namespace VehicleCollisionFamily;
    std::fprintf(csv, "\n6,4,%d,%d,%d,%d,%d,%d,%d\n", CHASSIS_FAMILY, TIRE_FAMILY, WHEEL_FAMILY, IDLER_FAMILY, TRACK_WHEEL_FAMILY,
                 ROLLER_FAMILY, SHOE_FAMILY);
    std::fprintf(csv, "6,5,%d,%d,%d,%d\n", OUT_SPRINGS, OUT_SHOCKS, OUT_CONSTRAINTS, OUT_TESTRIG);
    std::fclose(csv);

    csv = std::fopen((dir + "/functors.csv").c_str(), "w");
    for (int mask = 0; mask < 16; mask++) {
        ChSystemSMC sys;
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
        RigidTerrain terrain(&sys);
        auto mat = chrono_types::make_shared<ChContactMaterialSMC>();
        mat->SetFriction(0.7f);
        terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0.3), QuatFromAngleY(0.1)), 20, 20);
        if (mask & 1) terrain.RegisterHeightFunctor(std::make_shared<Height>());
        if (mask & 2) terrain.RegisterPointFunctor(std::make_shared<Point>());
        if (mask & 4) terrain.RegisterNormalFunctor(std::make_shared<Normal>());
        if (mask & 8) terrain.RegisterFrictionFunctor(std::make_shared<Friction>());
        terrain.Initialize();
        for (ChVector3d p : {ChVector3d(1, 2, 3), ChVector3d(-4, 3, 5), ChVector3d(60, 1, 2)}) {
            ChVector3d point, normal;
            double height;
            float mu;
            terrain.GetProperties(p, point, height, normal, mu);
            if (height != terrain.GetHeight(p) || !(point == terrain.GetPoint(p)) || !(normal == terrain.GetNormal(p)) ||
                mu != terrain.GetCoefficientFriction(p))
                throw std::runtime_error("queries differ");
            std::fprintf(csv, "%d", mask);
            V(p);
            std::fprintf(csv, ",%.17g", height);
            V(point); V(normal);
            std::fprintf(csv, ",%.17g\n", (double)mu);
        }
    }
    std::fclose(csv);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" \
    -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lChrono_vehicle -lChrono_core -o "$tmp/outputs"
"$tmp/outputs" "$repo" "$out" > "$out/log.out"
