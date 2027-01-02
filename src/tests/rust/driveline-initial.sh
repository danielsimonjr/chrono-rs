#!/usr/bin/env bash
# Usage: bash driveline-initial.sh BUILD OUT
# Initial shaft speeds of the chrono_vehicle shaft drivelines on spinning wheels. One to four generic RigidSuspension axles
# sit on a fixed generic chassis (no gravity) with initial wheel speeds left 3 + 2 i and right 5 + i rad/s on axle i; the
# driveline then initializes its shafts from the axle shaft speeds (ChShaftsDriveline*WD::Initialize) and the system takes one
# step of 1 ms with the sparse QR solver and the linearized implicit Euler stepper.
# Variants: 0 HMMWV_Driveline2WD.json, 1 HMMWV_Driveline4WD.json, 2 mrole_Driveline6WD, 3 mrole_Driveline8WD.
# Output OUT/initial.csv, one row per variant and phase (0 after Initialize, 1 after the first step, 2 after 200 steps):
#   variant, phase, axle count, then the axle shaft speeds (left, right per axle), the driveshaft, the axle input shafts
#   (not for 2WD), the differential boxes, and for 8WD the two group input shafts [rad/s].
# Each bevel gearbox gets the ratio -R (SetTransmissionRatio(-GetConicalGearRatio())). Before #970 the input shaft of the 4WD,
# 6WD and 8WD drivelines started at box / R, which breaks the gear constraint unless the wheels are at rest. The committed rows
# of variants 1 to 3 are historical: they check `compiled_quirks`. This script now writes the start at -box / R. Keep the
# committed rows when you regenerate the file. ChShaftsDriveline2WD sets no initial speed, so the step projects the speeds.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/driveline-initial.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChAxle.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline2WD.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChShaftsDriveline4WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline6WD.h"
#include "chrono_models/vehicle/mrole/driveline/mrole_Driveline8WD.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

static std::vector<std::shared_ptr<ChShaft>> shafts(ChDrivelineWV& line, int n) {
    std::vector<std::shared_ptr<ChShaft>> out;
    if (auto* d = dynamic_cast<ChShaftsDriveline2WD*>(&line)) {
        out.insert(out.end(), {d->m_driveshaft, d->m_differentialbox});
    } else if (auto* d = dynamic_cast<ChShaftsDriveline4WD*>(&line)) {
        out.insert(out.end(), {d->m_driveshaft, d->m_front_shaft, d->m_rear_shaft, d->m_front_differentialbox, d->m_rear_differentialbox});
    } else if (auto* d = dynamic_cast<ChShaftsDriveline6WD*>(&line)) {
        out.insert(out.end(), {d->m_driveshaft, d->m_front_shaft, d->m_rear1_shaft, d->m_rear2_shaft, d->m_front_differentialbox,
                               d->m_rear1_differentialbox, d->m_rear2_differentialbox});
    } else if (auto* d = dynamic_cast<ChShaftsDriveline8WD*>(&line)) {
        out.push_back(d->m_driveshaft);
        for (int i = 0; i < 4; i++) out.push_back(d->m_AD_inshaft[i]);
        for (int i = 0; i < 4; i++) out.push_back(d->m_AD_differentialbox[i]);
        out.insert(out.end(), {d->m_GD_inshaft[0], d->m_GD_inshaft[1]});
    }
    return out;
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    for (int variant = 0; variant < 4; variant++) {
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto& bench = *new Bench(&sys);
        auto chassis = ReadChassisJSON(data + "generic/chassis/Chassis.json");
        new std::shared_ptr<ChChassis>(chassis);
        chassis->Initialize(&bench, ChCoordsys<>(ChVector3d(0, 0, 0.5), QUNIT), 0.0);
        chassis->SetFixed(true);
        std::shared_ptr<ChDrivelineWV> line;
        switch (variant) {
            case 0: line = ReadDrivelineWVJSON(data + "hmmwv/driveline/HMMWV_Driveline2WD.json"); break;
            case 1: line = ReadDrivelineWVJSON(data + "hmmwv/driveline/HMMWV_Driveline4WD.json"); break;
            case 2: line = std::make_shared<mrole::mrole_Driveline6WD>("6WD"); break;
            default: line = std::make_shared<mrole::mrole_Driveline8WD>("8WD"); break;
        }
        new std::shared_ptr<ChDrivelineWV>(line);
        const int n = variant + 1;
        ChAxleList axles;
        std::vector<int> driven;
        for (int i = 0; i < n; i++) {
            auto axle = std::make_shared<ChAxle>();
            axle->m_suspension = ReadSuspensionJSON(data + "generic/suspension/RigidSuspension.json");
            // ChAxle::Initialize also needs wheels; the driveline reads only the suspension.
            axle->m_suspension->Initialize(chassis, nullptr, nullptr, ChVector3d(1.5 - 1.2 * i, 0, 0), 3.0 + 2 * i, 5.0 + i);
            axles.push_back(axle);
            driven.push_back(i);
        }
        line->Initialize(chassis, axles, driven);
        for (int phase = 0; phase < 3; phase++) {
            if (phase == 1) sys.DoStepDynamics(1e-3);
            if (phase == 2)
                for (int k = 1; k < 200; k++) sys.DoStepDynamics(1e-3);
            csv << variant << ',' << phase << ',' << n;
            for (auto& axle : axles)
                for (auto side : {LEFT, RIGHT}) csv << ',' << axle->m_suspension->GetAxleSpeed(side);
            for (auto& shaft : shafts(*line, n)) csv << ',' << shaft->GetPosDt();
            csv << '\n';
        }
    }
}
CPP
models="$root/src/chrono_models/vehicle/mrole/driveline"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" "$models/mrole_Driveline6WD.cpp" "$models/mrole_Driveline8WD.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/initial.csv" "$root/data/vehicle/"
