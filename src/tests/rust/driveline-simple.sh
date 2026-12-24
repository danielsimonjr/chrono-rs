#!/usr/bin/env bash
# Usage: bash driveline-simple.sh BUILD OUT
# The run-time interface of ChSimpleDriveline and ChSimpleDrivelineXWD on the bench of driveline-simple.sh (generic
# RigidSuspension axles on a fixed chassis, wheels starting at left 3 + 2 i and right 5 + i rad/s on axle i, sparse QR
# solver, linearized implicit Euler, steps of 1 ms). Variants: 0 HMMWV_DrivelineSimple.json, 1 MAN_5t_DrivelineSimple.json
# (two axles each), 2 to 5 MAN_5t_DrivelineSimpleXWD.json with one to four axles. Each takes 200 steps with
# Synchronize(torque) before each: 300 N·m (steps 0-49), 15 N·m (50-79), 200 N·m (80-149) and 400 N·m (150-199). Before
# step 65 SetZeroTorqueBand(10) on the SimpleDriveline variants; before step 170 Disconnect.
# Negative torques stay in the probes: they drive the wheels of an axle apart on the bias ramp, at a rate that would
# amplify the round-off of the run tenfold every five steps.
# The rigid axles turn both wheels at one speed, so eight probes before the run exercise the differential: probe k sets
# the axle shaft speeds of axle i to left 4 + i and right 4 + i + d (sign flipped for odd k) with d = 0.0625 k (i + 1) and
# calls Synchronize(240), or -240 when k & 2; its row has step -1 - k. The starting speeds are restored afterwards.
# Output OUT/driveline-simple.csv:
#   variant, GetTemplateName (first row of a variant), the probes, then every 5 steps
#   variant, step, GetNumDrivenAxles, GetOutputDriveshaftSpeed [rad/s], then per driven axle the left and right axle
#   speeds [rad/s] and GetSpindleTorque(axle, LEFT) and (axle, RIGHT) [N·m], then GetDifferentialMaxBias of the XWD
#   variants or the front and rear biases.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/driveline-simple.XXXXXXXX")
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
#include "chrono_vehicle/wheeled_vehicle/driveline/ChSimpleDriveline.h"
#include "chrono_vehicle/wheeled_vehicle/driveline/ChSimpleDrivelineXWD.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

int main(int argc, char** argv) {
    std::ofstream csv(argv[1]);
    csv << std::setprecision(17);
    const std::string data = argv[2];
    for (int variant = 0; variant < 6; variant++) {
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
        const std::string files[] = {"hmmwv/driveline/HMMWV_DrivelineSimple", "MAN/driveline/MAN_5t_DrivelineSimple",
                                     "MAN/driveline/MAN_5t_DrivelineSimpleXWD"};
        line = ReadDrivelineWVJSON(data + files[variant < 2 ? variant : 2] + ".json");
        new std::shared_ptr<ChDrivelineWV>(line);
        const int n = variant < 2 ? 2 : variant - 1;
        auto simple = std::dynamic_pointer_cast<ChSimpleDriveline>(line);
        auto xwd = std::dynamic_pointer_cast<ChSimpleDrivelineXWD>(line);
        ChAxleList axles;
        std::vector<int> driven;
        for (int i = 0; i < n; i++) {
            auto axle = std::make_shared<ChAxle>();
            axle->m_suspension = ReadSuspensionJSON(data + "generic/suspension/RigidSuspension.json");
            axle->m_suspension->Initialize(chassis, nullptr, nullptr, ChVector3d(1.5 - 1.2 * i, 0, 0), 3.0 + 2 * i, 5.0 + i);
            axles.push_back(axle);
            driven.push_back(i);
        }
        line->Initialize(chassis, axles, driven);
        csv << variant << ',' << line->GetTemplateName() << '\n';
        DriverInputs inputs = {0, 0, 0, 0};
        auto row = [&](int step) {
            csv << variant << ',' << step << ',' << line->GetNumDrivenAxles() << ',' << line->GetOutputDriveshaftSpeed();
            for (int i = 0; i < n; i++) {
                for (auto side : {LEFT, RIGHT}) csv << ',' << axles[i]->m_suspension->GetAxleSpeed(side);
                for (auto side : {LEFT, RIGHT}) csv << ',' << line->GetSpindleTorque(i, side);
            }
            if (simple) csv << ',' << simple->GetFrontDifferentialMaxBias() << ',' << simple->GetRearDifferentialMaxBias();
            else csv << ',' << xwd->GetDifferentialMaxBias();
            csv << '\n';
        };
        std::vector<std::shared_ptr<ChShaft>> shafts;
        std::vector<double> start;
        for (auto& axle : axles)
            for (auto side : {LEFT, RIGHT}) shafts.push_back(axle->m_suspension->GetAxle(side));
        for (auto& shaft : shafts) start.push_back(shaft->GetPosDt());
        for (int k = 0; k < 8; k++) {
            for (int i = 0; i < n; i++) {
                const double sign = k % 2 ? -1 : 1, base = 4.0 + i;
                shafts[2 * i]->SetPosDt(sign * base);
                shafts[2 * i + 1]->SetPosDt(sign * (base + 0.0625 * k * (i + 1)));
            }
            line->Synchronize(0, inputs, k & 2 ? -240 : 240);
            row(-1 - k);
        }
        for (size_t i = 0; i < shafts.size(); i++) shafts[i]->SetPosDt(start[i]);
        for (int step = 0; step < 200; step++) {
            if (step == 65 && simple) simple->SetZeroTorqueBand(10);
            if (step == 170) line->Disconnect();
            const double torque = step < 50 ? 300 : step < 80 ? 15 : step < 150 ? 200 : 400;
            line->Synchronize(sys.GetChTime(), inputs, torque);
            sys.DoStepDynamics(1e-3);
            if ((step + 1) % 5) continue;
            row(step + 1);
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -fno-access-control -DCH_API_COMPILE_MODELS \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" \
    "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/driveline-simple.csv" "$root/data/vehicle/"
