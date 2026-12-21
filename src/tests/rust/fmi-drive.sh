#!/usr/bin/env bash
# Usage: bash fmi-drive.sh BUILD OUT
# Fixed housing HMMWV 4WD assembly using the same shaft components as ChShaftsDriveline4WD.cpp.
# Columns: time after step, drive input, four wheel moment inputs, drive output,
# four wheel speed outputs. Wheel order FL FR RL RR, SI. Does not load an external FMU.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fmi-drive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <array>
#include <iomanip>
#include <iostream>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.cpp"
#include "chrono/solver/ChSolverPSOR.h"

using namespace chrono;
int main() {
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto solver=chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(500);
    solver->SetTolerance(1e-13);
    sys.SetSolver(solver);
    auto housing=chrono_types::make_shared<ChBody>();
    housing->SetFixed(true);
    sys.AddBody(housing);
    auto shaft=[&](double inertia) {
        auto s=chrono_types::make_shared<ChShaft>();
        s->SetInertia(inertia);
        sys.AddShaft(s);
        return s;
    };
    auto differential=[&](auto input, auto left, auto right) {
        auto d=chrono_types::make_shared<ChShaftsPlanetary>();
        d->Initialize(input,left,right);
        d->SetTransmissionRatioOrdinary(-1);
        sys.Add(d);
    };
    // HMMWV_DoubleWishbone{Front,Rear}.json axle and spindle plus HMMWV_Wheel.json.
    std::array<std::shared_ptr<ChShaft>,4> axles;
    std::array<std::shared_ptr<vehicle::ChSpindle>,4> wheels;
    for (int i=0;i<4;i++) {
        axles[i]=shaft(.4);
        auto wheel=chrono_types::make_shared<vehicle::ChSpindle>();
        wheel->SetInertiaXX({.04117+.4634,.07352+.6243,.04117+.4634});
        sys.AddBody(wheel);
        wheels[i]=wheel;
        auto rotation=chrono_types::make_shared<ChShaftBodyRotation>();
        rotation->Initialize(axles[i],wheel,-VECT_Y);
        sys.Add(rotation);
    }
    // HMMWV_Driveline4WD.json. Locking clutches remain open.
    auto drive=shaft(.5);
    auto front=shaft(.5);
    auto rear=shaft(.5);
    differential(drive,rear,front);
    for (int i : {2,0}) {
        auto carrier=shaft(.6);
        auto gear=chrono_types::make_shared<ChShaftsGearboxAngled>();
        ChVector3d x=VECT_X, y=VECT_Y;
        gear->Initialize(i==0 ? front : rear,carrier,housing,x,y);
        gear->SetTransmissionRatio(-.2);
        sys.Add(gear);
        differential(carrier,axles[i],axles[i+1]);
    }
    std::cout << std::setprecision(17);
    for (int i=0;i<64;i++) {
        const double torque=i<16 ? 80 : i<32 ? 160 : i<40 ? 0 : -200;
        std::array<double,4> moment{};
        if (i>=8 && i<40) moment={-6,-2,-3,-5};
        // Same pre-step wheel and driveshaft inputs as FMU_WheeledVehicle::SynchronizeVehicle.
        for (int j=0;j<4;j++) {
            vehicle::TerrainForce load{};
            load.moment=moment[j]*VECT_Y;
            wheels[j]->EmptyTireAccumulator();
            wheels[j]->AccumulateTireForce(load);
        }
        drive->SetAppliedLoad(torque);
        sys.DoStepDynamics(.001);
        std::cout << sys.GetChTime() << ',' << torque;
        for (double m : moment) std::cout << ',' << m;
        std::cout << ',' << drive->GetPosDt();
        for (auto w : wheels) std::cout << ',' << w->GetAngVelParent().y();
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
