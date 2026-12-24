#!/usr/bin/env bash
# Usage: bash wheeled-wheel-spin.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The JSON Sedan (Sedan_Vehicle.json: double wishbones, rack and pinion, simple brakes, rear 2WD shaft driveline), with
# Sedan_TMeasyTire.json on every wheel and no powertrain, initialized at (0, 0, 1) with the initial wheel angular
# velocities OMEGA = (10, 12, 8, 9) rad/s (front left, front right, rear left, rear right), in two cases: case 0 with
# chassis forward speed 0, case 1 with 3 m/s.
# WheeledVehicle (the JSON class) has no SetInitWheelAngVel: right after Initialize the program sets what
# ChDoubleWishbone::InitializeSide sets from the angular velocity argument that a model class passes
# (SetInitWheelAngVel to ChAxle::Initialize to ChSuspension::Initialize): the spindle angular velocity
# SetAngVelLocal(0, omega, 0) (ChDoubleWishbone.cpp line 131) and the axle shaft speed SetPosDt(-omega) (line 310).
# The tires are initialized after it, as in a model class. The wheels are 0.7 m above a flat RigidTerrain patch and
# do not touch it in the printed steps. Steps of 1 ms with zero driver inputs and the ChVehicle solver
# (Barzilai-Borwein) converged: 3000 iterations and tolerance 0 in place of the default 150, so that the first step,
# whose impulses take up the spin in the driveline, does not depend on how far the iterations got.
# OUT/wheel-spin.csv, headerless, 17 significant digits:
#   kind 0, once: number of bodies, then per body (sys->GetBodies() order) mass, fixed flag; number of shafts, then per
#     shaft (sys->GetShafts() order) its inertia.
#   kind 1, the state before the Synchronize of step k, for k in [0, 10] of each case: case, k, time, then per body the COM position (3),
#     the COM rotation e0..e3 (4), the COM velocity (3) and the angular velocity in world axes (3), then per shaft its
#     angle and speed.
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheeled-wheel-spin.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cstdio>
#include <string>
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/vehicle/WheeledVehicle.h"

using namespace chrono;
using namespace chrono::vehicle;

static void run(int c) {
    WheeledVehicle vehicle(GetVehicleDataFile("sedan/vehicle/Sedan_Vehicle.json"), ChContactMethod::NSC);
    vehicle.Initialize(ChCoordsys<>(ChVector3d(0, 0, 1), QUNIT), c == 0 ? 0 : 3);
    const double omega[4] = {10, 12, 8, 9};
    for (int i = 0; i < 2; i++)
        for (auto side : {LEFT, RIGHT}) {
            auto suspension = vehicle.GetAxle(i)->m_suspension;
            double w = omega[2 * i + side];
            suspension->GetSpindle(side)->SetAngVelLocal(ChVector3d(0, w, 0));
            suspension->GetAxle(side)->SetPosDt(-w);
        }
    for (auto& axle : vehicle.GetAxles())
        for (auto& wheel : axle->GetWheels()) {
            auto tire = ReadTireJSON(GetVehicleDataFile("sedan/tire/Sedan_TMeasyTire.json"));
            vehicle.InitializeTire(tire, wheel, VisualizationType::NONE);
        }
    auto sys = vehicle.GetSystem();
    std::static_pointer_cast<ChIterativeSolverVI>(sys->GetSolver())->SetMaxIterations(3000);
    std::static_pointer_cast<ChIterativeSolverVI>(sys->GetSolver())->SetTolerance(0);
    RigidTerrain terrain(sys);
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0.9f);
    terrain.AddPatch(mat, ChCoordsys<>(ChVector3d(0, 0, 0), QUNIT), 400, 400);
    terrain.Initialize();

    if (c == 0) {
        std::printf("0,%zu", sys->GetBodies().size());
        for (auto& body : sys->GetBodies())
            std::printf(",%.17g,%d", body->GetMass(), body->IsFixed() ? 1 : 0);
        std::printf(",%zu", sys->GetShafts().size());
        for (auto& shaft : sys->GetShafts())
            std::printf(",%.17g", shaft->GetInertia());
        std::printf("\n");
    }
    const double step = 1e-3;
    for (int k = 0; k <= 10; k++) {
        double t = sys->GetChTime();
        std::printf("1,%d,%d,%.17g", c, k, t);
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
        std::printf("\n");
        if (k == 10)
            break;
        DriverInputs in;
        in.m_throttle = 0;
        in.m_braking = 0;
        in.m_steering = 0;
        in.m_clutch = 0;
        terrain.Synchronize(t);
        vehicle.Synchronize(t, in, terrain);
        terrain.Advance(step);
        vehicle.Advance(step);
    }
}

int main(int argc, char** argv) {
    SetVehicleDataPath(std::string(argv[1]) + "/data/vehicle/");
    run(0);
    run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/run"
"$tmp/run" "$repo" | grep -v '^Loaded' > "$out/wheel-spin.csv"
