#!/usr/bin/env bash
# Usage: bash wheeled-brake-lock.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# ChWheeledVehicle::EnableBrakeLocking with ChBrakeSimple on the JSON Sedan (Sedan_Vehicle.json: double wishbones,
# rack and pinion, Sedan_BrakeSimple.json, rear 2WD shaft driveline), with Sedan_TMeasyTire.json on every wheel and no
# powertrain, initialized at rest at (0, 0, 1) with the wheel angular velocities (10, 12, 8, 9) rad/s set as
# ChDoubleWishbone::InitializeSide sets them (spindle SetAngVelLocal(0, omega, 0), axle shaft SetPosDt(-omega); see
# wheeled-wheel-spin.sh), in the air above a flat RigidTerrain patch. Steps of 1 ms with the ChVehicle solver
# (Barzilai-Borwein) converged: 3000 iterations and tolerance 0.
# Before the Synchronize of step k: EnableBrakeLocking(true) at k = 0, EnableBrakeLocking(false) at k = 8 and
# EnableBrakeLocking(true) at k = 14; braking 0.5 for k < 3, 1 for 3 <= k < 11 and 0.5 from k = 11 to the end at
# k = 20. The hubs lock at step 3; locking disabled at step 8 leaves them locked, also when the braking falls to 0.5 at
# step 11 (ChBrakeSimple::Synchronize returns before it reads m_locked); locking enabled at step 14 releases them.
# OUT/brake-lock.csv, headerless, 17 significant digits:
#   kind 0, once: number of bodies, then per body (sys->GetBodies() order) mass, fixed flag; number of shafts, then per
#     shaft (sys->GetShafts() order) its inertia.
#   kind 1, the state before the Synchronize of step k, for k in [0, 20]: k, time, the braking input of step k, then per
#     brake (front left to rear right) GetBrakeTorque and GetBrakeSpeed, then per body the COM position (3), the COM
#     rotation e0..e3 (4), the COM velocity (3) and the angular velocity in world axes (3), then per shaft its angle
#     and speed, then per brake the Z component of the relative angular velocity of its ChLinkLockBrake as the last
#     Update left it (GetRelativeAngVel, in marker 2 axes): UpdateForces turns the brake torque against its sign
#     (ChLinkLockBrake.cpp:66-82), which decides the direction of the step that releases a locked hub.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-brake-lock.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <string>
#include "chrono/physics/ChLinkLockBrake.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    WheeledVehicle vehicle(GetVehicleDataFile("sedan/vehicle/Sedan_Vehicle.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT), 0);
    const double omega[4] = {10, 12, 8, 9};
    std::shared_ptr<ChBrakeSimple> brakes[4];
    for (int i = 0; i < 2; i++)
        for (auto side : {LEFT, RIGHT}) {
            auto suspension = vehicle.GetAxle(i)->m_suspension;
            double w = omega[2 * i + side];
            suspension->GetSpindle(side)->SetAngVelLocal(ChVector3d(0, w, 0));
            suspension->GetAxle(side)->SetPosDt(-w);
            brakes[2 * i + side] = std::dynamic_pointer_cast<ChBrakeSimple>(vehicle.GetBrake(i, side));
        }
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = ReadTireJSON(GetVehicleDataFile("sedan/tire/Sedan_TMeasyTire.json"));
            vehicle.InitializeTire(tire, wheel, VisualizationType::NONE);
        }
    auto sys = vehicle.GetSystem();
    // The ChLinkLockBrake of each brake: ChBrakeSimple builds it on the bodies of the hub, the spindle first.
    std::shared_ptr<ChLinkLockBrake> links[4];
    for (int i = 0; i < 2; i++)
        for (auto side : {LEFT, RIGHT}) {
            auto spindle = vehicle.GetAxle(i)->m_suspension->GetSpindle(side);
            for (auto& link : sys->GetLinks())
                if (auto brake = std::dynamic_pointer_cast<ChLinkLockBrake>(link); brake && brake->GetBody1() == spindle.get())
                    links[2 * i + side] = brake;
            if (!links[2 * i + side])
                return 1;
        }
    std::static_pointer_cast<ChIterativeSolverVI>(sys->GetSolver())->SetMaxIterations(3000);
    std::static_pointer_cast<ChIterativeSolverVI>(sys->GetSolver())->SetTolerance(0);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 400, 400);
    terrain.Initialize();

    std::printf("0,%zu", sys->GetBodies().size());
    for (auto& body : sys->GetBodies())
        std::printf(",%.17g,%d", body->GetMass(), body->IsFixed() ? 1 : 0);
    std::printf(",%zu", sys->GetShafts().size());
    for (auto& shaft : sys->GetShafts())
        std::printf(",%.17g", shaft->GetInertia());
    std::printf("\n");
    const double step = 1e-3;
    for (int k = 0; k <= 20; k++) {
        double t = sys->GetChTime();
        double braking = (k >= 3 && k < 11) ? 1.0 : 0.5;
        if (k == 0 || k == 14)
            vehicle.EnableBrakeLocking(true);
        if (k == 8)
            vehicle.EnableBrakeLocking(false);
        std::printf("1,%d,%.17g,%.17g", k, t, braking);
        for (auto& brake : brakes)
            std::printf(",%.17g,%.17g", brake->GetBrakeTorque(), brake->GetBrakeSpeed());
        for (auto& body : sys->GetBodies()) {
            const auto& f = body->GetFrameCOMToAbs();
            const auto& p = f.GetPos();
            const auto& q = f.GetRot();
            const auto& v = f.GetPosDt();
            auto w = f.GetAngVelParent();
            std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", p.x(), p.y(),
                        p.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z());
        }
        for (auto& shaft : sys->GetShafts())
            std::printf(",%.17g,%.17g", shaft->GetPos(), shaft->GetPosDt());
        for (auto& link : links)
            std::printf(",%.17g", link->GetRelativeAngVel().z());
        std::printf("\n");
        if (k == 20)
            break;
        DriverInputs in;
        in.m_throttle = 0;
        in.m_braking = braking;
        in.m_steering = 0;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$repo" | grep -v '^Loaded' > "$out/brake-lock.csv"
