#!/usr/bin/env bash
# Usage: bash tracked-terrain.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The tracked wrapper marder::Marder on a RigidTerrain, stepped by ChTrackedVehicle::Synchronize and Advance with 0.5 ms,
# the Bullet collision system and the solver of ChVehicle (ChSolverBB, 150 iterations): contacts of the shoes with the
# ground, the sprockets (the custom contacts of ChTrackAssembly), the wheels, the rollers and each other. Shaft brakes and
# the simple map powertrain.
# Cases:
#   0 from Initialize, 1 step
#   1 1 step from state 400 and 2 steps in a row from state 600 of one run
# Driver inputs by step n: throttle 0.8, steering 0.3, braking 0 (n < 390); 0.4, -0.5, 0 (n < 590); 0, 0.2, 0.6 later.
# SetMinBounceSpeed(0.15), the documented default: ChContactContainerNSC.h:149 leaves the member without a value.
# Environment: MOVE=u moves the chassis by u units in the last place along X at state MOVE_AT (0, 400 or 600), which gives
# the sensitivity of the compiled steps to rounding. KEEP=1 keeps the program as OUT/record. The table has neither.
# OUT/tracked-terrain.csv, headerless, 17 significant digits, rows by kind:
#   0, case, step n, throttle, steering, braking, axle speed of the left and right sprocket before the step, 1 when the
#     step has rows 2 and starts from or continues a listed state (0 for the six steps before a restart)
#   1, case, state n (before step n), body (sys->GetBodies() order, the terrain last), COM position xyz, rotation e0..e3,
#     velocity xyz, angular velocity in world axes xyz
#   2, case, step n, body A, body B, point A xyz, point B xyz, normal xyz, distance, effective radius: the contacts of
#     the step
#   3, case, state n, axle speeds left and right, GetSprocketTorque left and right, GetOutputDriveshaftSpeed, powertrain
#     GetOutputTorque, engine GetMotorSpeed, transmission GetCurrentGear
#   5, case, state n, speeds of the shafts of the system: axle and brake shaft of the left, then of the right track
#   4, case, 0, height of the reference frame at Initialize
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tracked-terrain.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/vehicle/marder/Marder.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static void put(const ChVector3d& v) {
    csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

static void put(const ChQuaterniond& q) {
    csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

struct Report : public ChContactContainer::ReportContactCallback {
    std::map<ChContactable*, int> index;
    std::string head;
    int count = 0;
    bool OnReportContact(const ChVector3d& pA, const ChVector3d& pB, const ChMatrix33<>& plane, double distance,
                         double radius, const ChVector3d&, const ChVector3d&, ChContactable* a, ChContactable* b,
                         int) override {
        csv << head << index.at(a) << ',' << index.at(b);
        put(pA);
        put(pB);
        put(plane.GetAxisX());
        csv << ',' << distance << ',' << radius << '\n';
        count++;
        return true;
    }
};

static double axle(ChTrackedVehicle& v, VehicleSide s) {
    return v.GetTrackAssembly(s)->GetSprocket()->GetAxleSpeed();
}

static void state(int c, int n, ChTrackedVehicle& v) {
    int i = 0;
    for (auto& b : v.GetSystem()->GetBodies()) {
        csv << "1," << c << ',' << n << ',' << i++;
        put(b->GetPos());
        put(b->GetRot());
        put(b->GetPosDt());
        put(b->GetAngVelParent());
        csv << '\n';
    }
    csv << "5," << c << ',' << n;
    for (auto& s : v.GetSystem()->GetShafts())
        csv << ',' << s->GetPosDt();
    csv << '\n';
    auto line = v.GetDriveline();
    csv << "3," << c << ',' << n << ',' << axle(v, LEFT) << ',' << axle(v, RIGHT) << ',' << line->GetSprocketTorque(LEFT)
        << ',' << line->GetSprocketTorque(RIGHT) << ',' << line->GetOutputDriveshaftSpeed() << ','
        << v.GetPowertrainAssembly()->GetOutputTorque() << ',' << v.GetEngine()->GetMotorSpeed() << ','
        << v.GetTransmission()->GetCurrentGear() << '\n';
}

// Steps in a row with rows from each state of `starts`, which maps a state to the number of its steps.
static void run(int c, ChTrackedVehicle& v, const std::map<int, int>& starts) {
    auto sys = v.GetSystem();
    static_cast<ChSystemNSC*>(sys)->SetMinBounceSpeed(0.15);
    RigidTerrain terrain(sys);
    ChContactMaterialData info;
    info.mu = 0.9f;
    info.cr = 0.01f;
    auto patch = terrain.AddPatch(info.CreateMaterial(ChContactMethod::NSC), CSYSNORM, 100, 100);
    terrain.Initialize();
    if (sys->GetBodies().back() != patch->GetGroundBody())
        throw std::runtime_error("the terrain is not the last body");
    auto report = std::make_shared<Report>();
    for (auto& b : sys->GetBodies())
        report->index.emplace(b.get(), int(report->index.size()));
    const char* move = std::getenv("MOVE");
    const int at = std::getenv("MOVE_AT") ? std::atoi(std::getenv("MOVE_AT")) : 0;
    const int last = starts.rbegin()->first + starts.rbegin()->second;
    for (int n = 0; n <= last; n++) {
        bool rows = false, prime = false, end = false;
        for (auto [s, steps] : starts) {
            rows |= n >= s && n < s + steps;
            end |= n == s + steps;
            prime |= n < s && n >= s - 6;
        }
        if (move && n == at) {
            auto p = v.GetChassisBody()->GetPos();
            for (int u = std::atoi(move); u > 0; u--)
                p.x() = std::nextafter(p.x(), 1e9);
            v.GetChassisBody()->SetPos(p);
        }
        if (rows || end)
            state(c, n, v);
        if (n == last)
            break;
        DriverInputs in;
        in.m_clutch = 0;
        in.m_throttle = n < 390 ? 0.8 : n < 590 ? 0.4 : 0;
        in.m_steering = n < 390 ? 0.3 : n < 590 ? -0.5 : 0.2;
        in.m_braking = n < 590 ? 0 : 0.6;
        if (rows || prime)
            csv << "0," << c << ',' << n << ',' << in.m_throttle << ',' << in.m_steering << ',' << in.m_braking << ','
                << axle(v, LEFT) << ',' << axle(v, RIGHT) << ',' << (rows ? 1 : 0) << '\n';
        double time = sys->GetChTime();
        terrain.Synchronize(time);
        v.Synchronize(time, in, terrain);
        terrain.Advance(5e-4);
        v.Advance(5e-4);
        if (rows) {
            report->head = "2," + std::to_string(c) + "," + std::to_string(n) + ",";
            report->count = 0;
            sys->GetContactContainer()->ReportAllContacts(report);
            std::cout << "case " << c << " step " << n << ": " << report->count << " contacts, chassis at "
                      << v.GetChassisBody()->GetPos() << ", speed " << v.GetChassisBody()->GetPosDt().Length() << '\n';
        }
    }
}

static void place(int c, marder::Marder& m, double z) {
    csv << "4," << c << ",0," << z << '\n';
    m.SetEngineType(EngineModelType::SIMPLE_MAP);
    m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
    m.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    m.SetInitPosition(ChCoordsys<>(ChVector3d(0, 0, z), QUNIT));
    m.Initialize();
}

int main(int argc, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    double height[2] = {std::atof(argv[3]), std::atof(argv[4])};
    {
        marder::Marder m;
        m.SetBrakeType(BrakeType::SHAFTS);
        place(0, m, height[0]);
        run(0, m.GetVehicle(), {{0, 1}});
    }
    {
        marder::Marder m;
        m.SetBrakeType(BrakeType::SHAFTS);
        place(1, m, height[1]);
        run(1, m.GetVehicle(), {{400, 1}, {600, 2}});
    }
}
CPP
flags=(-std=c++17 -O1 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -DCH_API_COMPILE_MODELS -I"$root/src"
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
models=$repo/src/chrono_models/vehicle
# The sources of the vehicle are compiled here, four at a time.
i=0
for source in "$tmp/main.cpp" "$models"/marder/*.cpp "$models"/marder/*/*.cpp; do
    printf '%s\0%s\0' "$source" "$tmp/$((i++)).o"
done | xargs -0 -n 2 -P 4 bash -c 'n=$#; exec "${@:1:n-2}" -c "${@:n-1:1}" -o "${@:n}"' compile "${CXX:-$compiler}" "${flags[@]}"
"${CXX:-$compiler}" "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/record"
# The heights of the reference frames, at which the lowest shoes are some millimetres in the ground; case 1 drops.
"$tmp/record" "$out/tracked-terrain.csv" "$repo/data" ${HEIGHTS:-0.80 0.81}
if [ -n "${KEEP:-}" ]; then cp "$tmp/record" "$out/record"; fi
