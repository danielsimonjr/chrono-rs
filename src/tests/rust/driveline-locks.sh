#!/usr/bin/env bash
# Usage: bash driveline-locks.sh BUILD OUT
# LockAxleDifferential, LockCentralDifferential, Disconnect and GetSpindleTorque of the chrono_vehicle shaft drivelines, on
# the bench of driveline-initial.sh: one to four generic RigidSuspension axles on a fixed chassis without gravity, initial
# wheel speeds left 3 + 2 i and right 5 + i rad/s on axle i. The torque 60 N m acts on the drive shaft. 300 steps of 1 ms,
# Barzilai-Borwein with 3000 iterations, linearized implicit Euler. The driven axles are the axles in order.
# Variants: 0 HMMWV_Driveline2WD.json, 1 HMMWV_Driveline4WD.json, 2 mrole_Driveline6WD, 3 mrole_Driveline8WD.
# Commands before the step: 30 LockAxleDifferential(variant, true), 60 LockCentralDifferential(0, true), 90
# LockCentralDifferential(1, true), 120 LockCentralDifferential(2, true), 150 LockAxleDifferential(-1, true), 180
# LockCentralDifferential(-1, false), 200 LockAxleDifferential(-1, false), 210 LockCentralDifferential(-1, true), 220
# LockCentralDifferential(-1, false), 230 LockAxleDifferential(9, true) and LockCentralDifferential(7, true), 250 Disconnect.
# OUT/locks.csv, headerless, one row per variant and every 5th step after it, 17 significant digits:
#   variant, step, the modulation of each clutch (the longitudinal ones in the order of LockCentralDifferential, then one per
#   axle), the axle shaft speeds (left, right per axle), the driveshaft speed [rad/s], GetSpindleTorque left and right per
#   axle, and the same torque as minus the reactions of the axle differential and of its locking clutch [N m].
#   ChShaftsDriveline8WD::GetSpindleTorque adds a second reaction of the differential instead of that of the clutch.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/driveline-locks.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/solver/ChIterativeSolverVI.h"
#include "chrono/solver/ChSolverBB.h"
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

struct Parts {
    std::shared_ptr<ChShaft> drive;
    std::vector<std::shared_ptr<ChShaftsClutch>> central, locks;
    std::vector<std::shared_ptr<ChShaftsPlanetary>> differentials;
};

static Parts parts(ChDrivelineWV& line) {
    if (auto* d = dynamic_cast<ChShaftsDriveline2WD*>(&line))
        return {d->m_driveshaft, {}, {d->m_clutch}, {d->m_differential}};
    if (auto* d = dynamic_cast<ChShaftsDriveline4WD*>(&line))
        return {d->m_driveshaft, {d->m_central_clutch}, {d->m_front_clutch, d->m_rear_clutch}, {d->m_front_differential, d->m_rear_differential}};
    if (auto* d = dynamic_cast<ChShaftsDriveline6WD*>(&line))
        return {d->m_driveshaft, {d->m_hang_on_clutch, d->m_central_clutch}, {d->m_front_clutch, d->m_rear1_clutch, d->m_rear2_clutch},
                {d->m_front_differential, d->m_rear1_differential, d->m_rear2_differential}};
    auto* d = dynamic_cast<ChShaftsDriveline8WD*>(&line);
    return {d->m_driveshaft, {d->m_GD_clutch[0], d->m_GD_clutch[1], d->m_central_clutch},
            {d->m_AD_clutch[0], d->m_AD_clutch[1], d->m_AD_clutch[2], d->m_AD_clutch[3]},
            {d->m_AD_differential[0], d->m_AD_differential[1], d->m_AD_differential[2], d->m_AD_differential[3]}};
}

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    for (int variant = 0; variant < 4; variant++) {
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        auto solver = std::make_shared<ChSolverBB>();
        solver->SetMaxIterations(3000);
        solver->SetTolerance(1e-14);
        sys.SetSolver(solver);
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
        auto p = parts(*line);
        for (int k = 0; k < 300; k++) {
            switch (k) {
                case 30: line->LockAxleDifferential(variant, true); break;
                case 60: line->LockCentralDifferential(0, true); break;
                case 90: line->LockCentralDifferential(1, true); break;
                case 120: line->LockCentralDifferential(2, true); break;
                case 150: line->LockAxleDifferential(-1, true); break;
                case 180: line->LockCentralDifferential(-1, false); break;
                case 200: line->LockAxleDifferential(-1, false); break;
                case 210: line->LockCentralDifferential(-1, true); break;
                case 220: line->LockCentralDifferential(-1, false); break;
                case 230: line->LockAxleDifferential(9, true); line->LockCentralDifferential(7, true); break;
                case 250: line->Disconnect(); break;
            }
            p.drive->SetAppliedLoad(60);
            sys.DoStepDynamics(1e-3);
            if (k % 5) continue;
            csv << variant << ',' << k;
            for (auto& c : p.central) csv << ',' << c->GetModulation();
            for (auto& c : p.locks) csv << ',' << c->GetModulation();
            for (auto& axle : axles)
                for (auto side : {LEFT, RIGHT}) csv << ',' << axle->m_suspension->GetAxleSpeed(side);
            csv << ',' << p.drive->GetPosDt();
            for (int i = 0; i < n; i++)
                for (auto side : {LEFT, RIGHT}) csv << ',' << line->GetSpindleTorque(i, side);
            for (int i = 0; i < n; i++)
                csv << ',' << -p.differentials[i]->GetReaction2() - p.locks[i]->GetReaction1() << ','
                    << -p.differentials[i]->GetTorqueReactionOn3() - p.locks[i]->GetReaction2();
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
"$tmp/reference" "$out/locks.csv" "$root/data/vehicle/"
