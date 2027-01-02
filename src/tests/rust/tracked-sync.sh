#!/usr/bin/env bash
# Usage: bash tracked-sync.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The tracked wrappers m113::M113 and marder::Marder stepped by ChTrackedVehicle::Synchronize and Advance, 60 steps of
# 0.5 ms with ChSolverSparseLU and every part collision off (EnableCollision(0)): no contact, a converged solution.
# Driver inputs by step n: throttle 0.8, steering 0.3, braking 0 (n < 15); 0.5, -0.6, 0.2 (n < 30); 0.1, 0.5, 0.9
# (n < 45); 1, -0.2, 0 (n < 60).
# Cases:
#   0 M113 defaults (single pin, simple driveline and brakes, shaft powertrain) at 5 m/s with aerodynamic drag, and with
#     the shoe forces of forces() below at every step but steps 25 to 34, which call Synchronize(time, inputs)
#   1 M113 double pin with the BDS driveline and the simple map powertrain, fixed chassis; LockDifferential(true)
#     before step 20, DisconnectDriveline before step 45. The archived rows after it are historical: the C++ before
#     #989 kept the last sprocket torques, the driveshaft load and the locking clutch. It now gives zero torques and
#     releases the clutch, so those rows of a new file differ. Rust replays them with compiled_quirks
#   2 Marder with its shafts brakes and shaft powertrain, without the track, at a yaw of 0.4 rad;
#     DisconnectDriveline before step 45
#   3 M113 without the track, simple driveline in gyration mode, EngineSimple; drive mode reverse before step 30
#   4 M113 without the track, BDS driveline and shaft powertrain; LockDifferential(true) before step 40
#   5 M113_Vehicle_SinglePin without the track, BDS driveline with SetMotorBlockDirection(0, 1, 0), the simple map
#     powertrain; free chassis
#   6 M113 without the track, with SetSuspensionBushings(true)
#   7 M113 with SetTrackStiffness(true) and the shoe forces, 20 steps; EnableTrackBendingStiffness(false) for the left
#     track before step 3, (true) for both before step 10
#   8 M113 double pin with one connector as case 7
#   9 M113 double pin with two connectors and SetTrackBushings(true) as case 7
# OUT/tracked-sync.csv, headerless, 17 significant digits, rows by kind:
#   0, case, step, chassis reference position xyz, sprocket axle speed left and right, GetSprocketTorque left and right,
#     GetSprocketSpeed left and right, GetBrakeTorque left and right, GetBrakeSpeed left and right (-1 for shaft
#     brakes), GetOutputDriveshaftSpeed, powertrain GetOutputTorque, engine GetMotorSpeed, GetOutputMotorshaftTorque,
#     transmission GetOutputMotorshaftSpeed, GetCurrentGear: after Initialize (step 0) and after every step
#   1, case, step, body (sys->GetBodies() order), mass, COM position xyz, rotation e0..e3, velocity xyz, angular
#     velocity in world axes xyz: at steps 0, 20, 40 and 60, without step 0 for cases 7 to 9
#   2, case, step, GetMass, GetCOMFrame position xyz and rotation e0..e3, GetInertia (row-major 3x3) of the vehicle: at steps 20, 40 and 60
#   3, case, step, side, suspension, ReportSuspensionForce (spring_ft, spring_displ, spring_velocity, shock_ft, shock_displ,
#     shock_velocity): at steps 20, 40 and 60. The links have no torque before
#     the first Update.
#   4, 0, 0, side, suspension, angle and rate given to the arm about the suspension Y axis, ReportSuspensionForce: the
#     TranslationalDamperSuspension of M113_Vehicle_SinglePin.json at rest, on a chassis at the origin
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tracked-sync.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_models/vehicle/m113/M113.h"
#include "chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionSimpleMap.h"
#include "chrono_models/vehicle/m113/powertrain/M113_EngineSimpleMap.h"
#include "chrono_models/vehicle/marder/Marder.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/ChPowertrainAssembly.h"
#include "chrono_vehicle/tracked_vehicle/brake/ChTrackBrakeSimple.h"
#include "chrono_vehicle/tracked_vehicle/driveline/ChTrackDrivelineBDS.h"
#include "chrono_vehicle/tracked_vehicle/track_assembly/ChTrackAssemblySegmented.h"
#include "chrono_vehicle/tracked_vehicle/vehicle/TrackedVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static std::ofstream csv;

static void put(const ChVector3d& v) {
    csv << ',' << v.x() << ',' << v.y() << ',' << v.z();
}

static void put(const ChQuaterniond& q) {
    csv << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
}

static void put(const ChTrackSuspension::ForceTorque& f) {
    csv << ',' << f.spring_ft << ',' << f.spring_displ << ',' << f.spring_velocity << ',' << f.shock_ft << ','
        << f.shock_displ << ',' << f.shock_velocity << '\n';
}

static void record(int c, int step, ChTrackedVehicle& v) {
    auto line = v.GetDriveline();
    csv << "0," << c << ',' << step;
    put(v.GetPos());
    for (auto s : {LEFT, RIGHT})
        csv << ',' << v.GetTrackAssembly(s)->GetSprocket()->GetAxleSpeed();
    for (auto s : {LEFT, RIGHT})
        csv << ',' << line->GetSprocketTorque(s);
    for (auto s : {LEFT, RIGHT})
        csv << ',' << line->GetSprocketSpeed(s);
    for (auto s : {LEFT, RIGHT})
        csv << ',' << v.GetTrackAssembly(s)->GetBrake()->GetBrakeTorque();
    for (auto s : {LEFT, RIGHT}) {
        auto simple = std::dynamic_pointer_cast<ChTrackBrakeSimple>(v.GetTrackAssembly(s)->GetBrake());
        csv << ',' << (simple ? simple->GetBrakeSpeed() : -1);
    }
    csv << ',' << line->GetOutputDriveshaftSpeed() << ',' << v.GetPowertrainAssembly()->GetOutputTorque() << ','
        << v.GetEngine()->GetMotorSpeed() << ',' << v.GetEngine()->GetOutputMotorshaftTorque() << ','
        << v.GetTransmission()->GetOutputMotorshaftSpeed() << ',' << v.GetTransmission()->GetCurrentGear();
    for (auto s : {LEFT, RIGHT})
        csv << ',' << v.GetTrackAssembly(s)->GetSprocket()->GetRevolute()->GetRelativeAngVel().z();
    csv << '\n';
    if (step % 20 || (c > 6 && step == 0))
        return;
    int i = 0;
    for (auto& b : v.GetSystem()->GetBodies()) {
        csv << "1," << c << ',' << step << ',' << i++ << ',' << b->GetMass();
        put(b->GetPos());
        put(b->GetRot());
        put(b->GetPosDt());
        put(b->GetAngVelParent());
        csv << '\n';
    }
    if (step == 0)
        return;
    for (auto s : {LEFT, RIGHT})
        for (int k = 0; k < (int)v.GetTrackAssembly(s)->GetNumTrackSuspensions(); k++) {
            csv << "3," << c << ',' << step << ',' << (s == LEFT ? 0 : 1) << ',' << k;
            put(v.GetTrackAssembly(s)->GetTrackSuspension(k)->ReportSuspensionForce());
        }
    csv << "2," << c << ',' << step << ',' << v.GetMass();
    put(v.GetCOMFrame().GetPos());
    put(v.GetCOMFrame().GetRot());
    for (int r = 0; r < 3; r++)
        for (int k = 0; k < 3; k++)
            csv << ',' << v.GetInertia()(r, k);
    csv << '\n';
}

// The terrain force of a shoe: from the index i, the step n and the shoe position.
static TerrainForce force(ChTrackedVehicle& v, VehicleSide side, int i, int n) {
    TerrainForce f;
    double s = side == LEFT ? 1 : -1;
    f.point = v.GetTrackShoe(side, i)->GetShoeBody()->GetPos() + ChVector3d(0.01, 0.02 * s, -0.03);
    f.force = ChVector3d(40 * (i % 3), 25 * s, 10 * (i % 7) + 2 * n);
    f.moment = ChVector3d(0.5 * (i % 5), -0.25 * n, s);
    return f;
}

static void run(int c, ChTrackedVehicle& v, bool forces, std::function<void(int)> event, int steps = 60) {
    v.EnableCollision(0);
    v.GetSystem()->SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
    record(c, 0, v);
    for (int n = 0; n < steps; n++) {
        event(n);
        DriverInputs in;
        in.m_clutch = 0;
        in.m_throttle = n < 15 ? 0.8 : n < 30 ? 0.5 : n < 45 ? 0.1 : 1;
        in.m_steering = n < 15 ? 0.3 : n < 30 ? -0.6 : n < 45 ? 0.5 : -0.2;
        in.m_braking = n < 15 ? 0 : n < 30 ? 0.2 : n < 45 ? 0.9 : 0;
        double time = v.GetSystem()->GetChTime();
        if (forces && (n < 25 || n >= 35)) {
            TerrainForces left, right;
            for (int i = 0; i < (int)v.GetNumTrackShoes(LEFT); i++)
                left.push_back(force(v, LEFT, i, n));
            for (int i = 0; i < (int)v.GetNumTrackShoes(RIGHT); i++)
                right.push_back(force(v, RIGHT, i, n));
            v.Synchronize(time, in, left, right);
        } else {
            v.Synchronize(time, in);
        }
        v.Advance(5e-4);
        record(c, n + 1, v);
    }
}

int main(int argc, char** argv) {
    csv.open(argv[1]);
    csv << std::setprecision(17);
    SetVehicleDataPath(std::string(argv[2]) + "/vehicle/");
    {
        m113::M113 m;
        m.SetInitFwdVel(5);
        m.SetAerodynamicDrag(0.6, 6, 1.25);
        m.Initialize();
        run(0, m.GetVehicle(), true, [](int) {});
    }
    {
        m113::M113 m;
        m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
        m.SetDrivelineType(DrivelineTypeTV::BDS);
        m.SetEngineType(EngineModelType::SIMPLE_MAP);
        m.SetTransmissionType(TransmissionModelType::AUTOMATIC_SIMPLE_MAP);
        m.SetChassisFixed(true);
        m.Initialize();
        auto& v = m.GetVehicle();
        run(1, v, false, [&](int n) {
            if (n == 20)
                v.LockDifferential(true);
            if (n == 45)
                v.DisconnectDriveline();
        });
    }
    {
        marder::Marder m;
        m.SetBrakeType(BrakeType::SHAFTS);
        m.CreateTrack(false);
        m.SetInitPosition(ChCoordsys<>(ChVector3d(1, -2, 1.5), QuatFromAngleZ(0.4)));
        m.Initialize();
        auto& v = m.GetVehicle();
        run(2, v, false, [&](int n) {
            if (n == 45)
                v.DisconnectDriveline();
        });
    }
    {
        m113::M113 m;
        m.CreateTrack(false);
        m.SetGyrationMode(true);
        m.SetEngineType(EngineModelType::SIMPLE);
        m.Initialize();
        auto& v = m.GetVehicle();
        run(3, v, false, [&](int n) {
            if (n == 30)
                v.GetTransmission()->asAutomatic()->SetDriveMode(ChAutomaticTransmission::DriveMode::REVERSE);
        });
    }
    {
        m113::M113 m;
        m.CreateTrack(false);
        m.SetDrivelineType(DrivelineTypeTV::BDS);
        m.Initialize();
        auto& v = m.GetVehicle();
        run(4, v, false, [&](int n) {
            if (n == 40)
                v.LockDifferential(true);
        });
    }
    {
        m113::M113_Vehicle_SinglePin v(false, DrivelineTypeTV::BDS, BrakeType::SIMPLE, false, false, false, ChContactMethod::NSC);
        v.CreateTrack(false);
        std::static_pointer_cast<ChTrackDrivelineBDS>(v.GetDriveline())->SetMotorBlockDirection(ChVector3d(0, 1, 0));
        v.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT));
        v.InitializePowertrain(chrono_types::make_shared<ChPowertrainAssembly>(
            chrono_types::make_shared<m113::M113_EngineSimpleMap>("Engine"),
            chrono_types::make_shared<m113::M113_AutomaticTransmissionSimpleMap>("Transmission")));
        run(5, v, false, [](int) {});
    }
    {
        m113::M113 m;
        m.CreateTrack(false);
        m.SetSuspensionBushings(true);
        m.Initialize();
        run(6, m.GetVehicle(), false, [](int) {});
    }
    for (int c : {7, 8, 9}) {
        m113::M113 m;
        if (c > 7)
            m.SetTrackShoeType(TrackShoeType::DOUBLE_PIN);
        m.SetDoublePinTrackShoeType(c == 9 ? DoublePinTrackShoeType::TWO_CONNECTORS : DoublePinTrackShoeType::ONE_CONNECTOR);
        m.SetTrackBushings(c == 9);
        m.SetTrackStiffness(true);
        m.Initialize();
        auto& v = m.GetVehicle();
        auto enable = [&](VehicleSide side, bool val) {
            std::static_pointer_cast<ChTrackAssemblySegmented>(v.GetTrackAssembly(side))->EnableTrackBendingStiffness(val);
        };
        run(c, v, true, [&](int n) {
            if (n == 3)
                enable(LEFT, false);
            if (n == 10) {
                enable(LEFT, true);
                enable(RIGHT, true);
            }
        }, 20);
    }
    {
        TrackedVehicle v(GetVehicleDataFile("M113/vehicle/M113_Vehicle_SinglePin.json"), ChContactMethod::NSC);
        v.Initialize(ChCoordsys<>());
        for (auto s : {LEFT, RIGHT})
            for (int k = 0; k < (int)v.GetTrackAssembly(s)->GetNumTrackSuspensions(); k++) {
                auto arm = v.GetTrackAssembly(s)->GetTrackSuspension(k)->GetCarrierBody();
                double angle = 0.06 * (k - 1), rate = 0.4 * (k - 2) + (s == LEFT ? 0.1 : -0.3);
                arm->SetRot(QuatFromAngleY(angle) * arm->GetRot());
                arm->SetAngVelParent(ChVector3d(0, rate, 0));
                csv << "4,0,0," << (s == LEFT ? 0 : 1) << ',' << k << ',' << angle << ',' << rate;
                v.GetSystem()->Update(0.0, UpdateFlags::UPDATE_ALL);
                put(v.GetTrackAssembly(s)->GetTrackSuspension(k)->ReportSuspensionForce());
            }
    }
}
CPP
flags=(-std=c++17 -O0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS -I"$here" -I"$root/src"
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen")
models=$repo/src/chrono_models/vehicle
# The sources of the two vehicles are compiled here, four at a time.
i=0
for source in "$tmp/main.cpp" "$models"/m113/*.cpp "$models"/m113/*/*.cpp "$models"/marder/*.cpp "$models"/marder/*/*.cpp; do
    printf '%s\0%s\0' "$source" "$tmp/$((i++)).o"
done | xargs -0 -n 2 -P 4 bash -c 'n=$#; exec "${@:1:n-2}" -c "${@:n-1:1}" -o "${@:n}"' compile "${CXX:-$compiler}" "${flags[@]}"
# Archived cases 1 and 8 retain the one-connector inertia used by compiled_quirks.
source "$here/legacy-double-pin.bash"
legacy_double_pin "$root" "$tmp"
"${CXX:-$compiler}" "${flags[@]}" -UCH_API_COMPILE_MODELS -DCH_API_COMPILE_VEHICLE \
    -c "$tmp/legacy-shoe.cpp" -o "$tmp/legacy-shoe.o"
"${CXX:-$compiler}" -rdynamic "$tmp"/*.o -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/record"
"$tmp/record" "$out/tracked-sync.csv" "$repo/data"
