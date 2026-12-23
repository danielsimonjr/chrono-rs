#!/usr/bin/env bash
# Usage: bash src/tests/rust/pitman-solvers.sh BUILD OUT   (shared Chrono_core and Chrono_vehicle)
# One step of 10 ms of the HMMWV Pitman arm (ChPitmanArm read with ReadSteeringJSON from HMMWV_PitmanArm.json) on a
# fixed chassis at the origin, mounted at (1.24498, 0, 0.101322) with the unit rotation (0.9869963675381692, 0,
# 0.16074255959906542, 0) (Chrono does not normalize it, Rust does), no
# gravity, steering input 0.01, with the linearized implicit Euler step of ChSystemNSC and each of the solvers:
#   0 ChSolverSparseQR, 1 ChSolverMINRES (default settings), 2 ChSolverAPGD (50 iterations), 3 ChSolverAPGD (1000),
#   4 ChSolverPSOR (50), 5 ChSolverBB (50).
# Output OUT/pitman-solvers.csv, headerless: solver, motor angle (rad), motor angle rate (rad/s), then the steering link
# and the Pitman arm (in system order), each with position xyz (m), velocity xyz (m/s) and angular velocity xyz (rad/s).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/pitman-solvers.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/solver/ChIterativeSolverLS.h"
#include "chrono/solver/ChSolverAPGD.h"
#include "chrono/solver/ChSolverBB.h"
#include "chrono/solver/ChSolverPSOR.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

static void v3(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int solver = 0; solver < 6; ++solver) {
        // Systems are leaked on purpose: destroying an assembly can crash inside the library.
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, 0));
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        if (solver == 0) {
            sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        } else if (solver == 1) {
            sys.SetSolver(std::make_shared<ChSolverMINRES>());
        } else if (solver <= 3) {
            auto apgd = std::make_shared<ChSolverAPGD>();
            apgd->SetMaxIterations(solver == 2 ? 50 : 1000);
            sys.SetSolver(apgd);
        } else if (solver == 4) {
            auto psor = std::make_shared<ChSolverPSOR>();
            psor->SetMaxIterations(50);
            sys.SetSolver(psor);
        } else {
            auto bb = std::make_shared<ChSolverBB>();
            bb->SetMaxIterations(50);
            sys.SetSolver(bb);
        }
        auto& bench = *new Bench(&sys);
        auto chassis = ReadChassisJSON(argv[1]);
        chassis->Initialize(&bench, ChCoordsys<>(), 0.0);
        chassis->SetFixed(true);
        auto steering = ReadSteeringJSON(argv[2]);
        new std::shared_ptr<ChSteering>(steering);
        new std::shared_ptr<ChChassis>(chassis);
        steering->Initialize(chassis, ChVector3d(1.24498, 0, 0.101322), ChQuaternion<>(0.9869963675381692, 0, 0.16074255959906542, 0));
        sys.Update();
        DriverInputs inputs;
        inputs.m_steering = 0.01;
        steering->Synchronize(sys.GetChTime(), inputs);
        sys.DoStepDynamics(0.01);
        std::shared_ptr<ChLinkMotorRotationAngle> motor;
        for (auto& l : sys.GetLinks())
            if (auto m = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(l)) motor = m;
        std::cout << solver << ',' << motor->GetMotorAngle() << ',' << motor->GetMotorAngleDt();
        for (auto& b : sys.GetBodies()) {
            if (b->IsFixed()) continue;
            v3(b->GetPos());
            v3(b->GetPosDt());
            v3(b->GetAngVelParent());
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$data/generic/chassis/Chassis.json" "$data/hmmwv/steering/HMMWV_PitmanArm.json" > "$out/pitman-solvers.csv"
