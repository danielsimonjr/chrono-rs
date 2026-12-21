#!/usr/bin/env bash
# Usage: bash fmi-drive.sh BUILD OUT [--vehicle]
# Fixed housing HMMWV 4WD assembly using the same shaft components as ChShaftsDriveline4WD.cpp.
# Columns: time after step, drive input, four wheel moment inputs, drive output,
# four wheel speed outputs. Wheel order FL FR RL RR, SI. Does not load an external FMU.
# With --vehicle, free the housing, add steering knuckles and attach spindles
# with revolute bearings. Columns: time, drive torque, steering, then each wheel
# point/force/moment XYZ, drive speed, then chassis and wheel full states
# (XYZ position, WXYZ orientation, XYZ world velocity, then WXYZ rotation derivative for chassis or XYZ world spin for wheels).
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
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.cpp"
#include "chrono/solver/ChSolverPSOR.h"

using namespace chrono;
void vec(ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }

void state(const ChBody& b, bool chassis = false) {
    vec(b.GetPos());
    auto q = b.GetRot();
    std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
    vec(b.GetPosDt());
    if (chassis) {
        auto r = b.GetRotDt();
        std::cout << ',' << r.e0() << ',' << r.e1() << ',' << r.e2() << ',' << r.e3();
    } else vec(b.GetAngVelParent());
}

int main(int argc, char**) {
    const bool mobile = argc > 1;
    ChSystemSMC sys;
    sys.SetGravitationalAcceleration(VNULL);
    auto solver=chrono_types::make_shared<ChSolverPSOR>();
    solver->SetMaxIterations(500);
    solver->SetTolerance(1e-13);
    sys.SetSolver(solver);
    auto housing=chrono_types::make_shared<ChBody>();
    housing->SetFixed(!mobile);
    std::array<std::shared_ptr<ChBody>,2> knuckles;
    std::array<int,2> actuator;
    int reaction = housing->AddAccumulator();
    if (mobile) {
        sys.SetGravitationalAcceleration({0,0,-9.81});
        housing->SetMass(1100);
        housing->SetInertiaXX({550,1500,1600});
        housing->SetPos({0,0,.625});
    }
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
        if (mobile) {
            ChVector3d p(i<2 ? 1.5 : -1.5, i%2 ? -.875 : .875, .375);
            wheel->SetPos(p);
            wheel->SetMass(20.);
            auto mount = housing;
            if (i<2) {
                mount = chrono_types::make_shared<ChBody>();
                knuckles[i] = mount;
                mount->SetPos(p);
                mount->SetMass(10.);
                mount->SetInertiaXX({.25,.25,.25});
                actuator[i] = mount->AddAccumulator();
                sys.AddBody(mount);
                auto kingpin = chrono_types::make_shared<ChLinkLockRevolute>();
                kingpin->Initialize(mount,housing,ChFrame<>(p,QUNIT));
                sys.Add(kingpin);
            }
            auto spindle = chrono_types::make_shared<ChLinkLockRevolute>();
            spindle->Initialize(wheel,mount,ChFrame<>(p,QuatFromAngleX(-CH_PI_2)));
            sys.Add(spindle);
        }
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
        if (mobile) {
            const double steering = i<16 ? .75 : i<48 ? -.5 : .25;
            ChVector3d t = housing->GetRot().Rotate(40 * steering * VECT_Z);
            housing->EmptyAccumulator(reaction);
            housing->AccumulateTorque(reaction, -2 * t, false);
            for (int j=0;j<2;j++) {
                knuckles[j]->EmptyAccumulator(actuator[j]);
                knuckles[j]->AccumulateTorque(actuator[j], t, false);
            }
            std::array<vehicle::TerrainForce,4> loads;
            for (int j=0;j<4;j++) {
                auto& load = loads[j];
                load.point = wheels[j]->GetPos() + ChVector3d(.002*j,.003*(j-1),-.375);
                load.force = {(i<32 ? 80. : -60.)+7*j, steering*(30.-5*j), 2700.+150*j};
                load.moment = {2.-j,-3.-j, 1.+j};
                wheels[j]->EmptyTireAccumulator();
                wheels[j]->AccumulateTireForce(load);
            }
            drive->SetAppliedLoad(torque);
            sys.DoStepDynamics(.001);
            // Reuse the sampled spindle loads through an occasional fractional interval.
            if (i % 4 == 3) { sys.DoStepDynamics(.001); sys.DoStepDynamics(.0005); }
            std::cout << sys.GetChTime() << ',' << torque << ',' << steering;
            for (const auto& load : loads) {
                vec(load.point);
                vec(load.force);
                vec(load.moment);
            }
            std::cout << ',' << drive->GetPosDt();
            state(*housing, true);
            for (auto w : wheels) state(*w);
            std::cout << '\n';
            continue;
        }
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
case ${3:-} in
    "") "$tmp/reference" > "$out/cpp.csv" ;;
    --vehicle) "$tmp/reference" vehicle > "$out/fmi-vehicle.csv" ;;
    *) echo "Expected --vehicle" >&2; exit 1 ;;
esac
