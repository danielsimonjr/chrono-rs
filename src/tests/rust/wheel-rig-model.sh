#!/usr/bin/env bash
# Usage: bash wheel-rig-model.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Step the real ChWheelTestRig with the sparse QR solver, the linearized implicit Euler stepper, SMC contacts and
# multibody steps of 1 ms, two for each call of Advance. Private members are read with -fno-access-control. Cases:
#   0 HMMWV wheel and TMeasy tire, TEST, constant slip 0.2, slip angle, camber, delay, rigid terrain
#   1 HMMWV wheel and coarse mesh tire, TEST, constant slip 0.3, SCM terrain
#   2 HMMWV wheel and cylinder tire, DROP, camber, rigid terrain
#   3 HMMWV front double wishbone and TMeasy tire, TEST, steering angle with feedback, rigid terrain
#   4 HMMWV three-link IRS (not steerable) and TMsimple tire, TEST, constant slip, a steering input that is dropped
#   5 generic multi-link and coarse mesh tire, TEST, steering actuator function, SCM terrain
#   6 HMMWV front double wishbone and TMeasy tire, SUSPEND
#   7 HMMWV wheel and TMeasy tire, SUSPEND, camber
#   8 generic solid axle (not independent) and TMeasy tire, DROP
# and as case 9 a SteeringActuatorRotational that turns an arm.
# Headerless wheel-rig-model.csv, the kind first:
#   0, case, radius, total mass, chassis mass, assembly mass, terrain height and offset, hub position xyz and rotation
#      wxyz, initial hub yaw, travel motor position and force (0 without the motor), number of points of the steering map,
#      whether the steering input is kept
#   1, case, actuator coordinate, steering angle (the points of GetSteeringMap)
#   2, case, step, time, output enabled, time delay, drop motor disabled, GetWheelPos xyz, hub rotation wxyz, velocity xyz,
#      local angular velocity xyz, GetPos xyz, chassis height, steering coordinate and angle, feedback offset, carrier
#      motor force, wheel motor load, ReportForces of the wheel assembly
#      (force xyz, moment xyz), GetDBP, longitudinal slip, slip angle,
#      camber angle, suspension travel
#   3, step, time, GetCoordinate, angle of the arm
#   5, normal load, travel motor position and force, hub position xyz, number of points of the steering map: the
#      rig of case 3 after Initialize with loads inside and outside the range of the suspension
#   6, camber, step of 1 ms, number of contacts, hub height: case 2 with a camber of at most 1e-15, the cylinder flat
#      on the patch
#   4, the default TerrainParamsRigid (3), TerrainParamsSCM (8) and TerrainParamsGranular (5)
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/rig.cpp" <<'CPP'
#include <cstdio>
#include <initializer_list>
#include <iostream>
#include <memory>
#include <string>
#include "chrono/core/ChDataPath.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h"
using namespace chrono;
using namespace chrono::vehicle;
using Rig = ChWheelTestRig;

static void p(double v) { std::printf(",%.17g", v); }
static void V(const ChVector3d& v) { p(v.x()); p(v.y()); p(v.z()); }
static void Q(const ChQuaterniond& q) { p(q.e0()); p(q.e1()); p(q.e2()); p(q.e3()); }

static void run(int k, Rig::Mode mode, int steps, int every, double drop = 0.5) {
    const char* tires[] = {"TMeasyTire", "RigidMeshTire_Coarse", "RigidTire", "TMeasyTire", "TMsimpleTire", "RigidMeshTire_Coarse", "TMeasyTire", "TMeasyTire", "TMeasyTire"};
    const char* suspensions[] = {"", "", "", "hmmwv/suspension/HMMWV_DoubleWishboneFront.json", "hmmwv/suspension/HMMWV_ThreeLinkIRS.json",
                                 "generic/suspension/MultiLink.json", "hmmwv/suspension/HMMWV_DoubleWishboneFront.json", "", "generic/suspension/SolidAxle.json"};
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    auto tire = ReadTireJSON(GetVehicleDataFile(std::string("hmmwv/tire/HMMWV_") + tires[k] + ".json"));
    std::shared_ptr<Rig> rig;
    if (suspensions[k][0])
        rig = std::make_shared<Rig>(sys, wheel, tire, ReadSuspensionJSON(GetVehicleDataFile(suspensions[k])));
    else
        rig = std::make_shared<Rig>(sys, wheel, tire);
    rig->SetStepsize(1e-3);
    Rig::TerrainPatchSize size(6, k == 1 || k == 5 ? 1 : 4);
    if (k == 1 || k == 5) {
        Rig::TerrainParamsSCM soil;
        soil.Bekker_Kphi = 1.5e6;
        soil.Mohr_cohesion = 1300;
        soil.Mohr_friction = 31.1;
        soil.grid_spacing = 0.04;
        rig->SetTerrainSCM(size, soil);
    } else {
        Rig::TerrainParamsRigid road;
        road.mu = 0.7f;
        rig->SetTerrainRigid(size, road);
    }
    rig->SetNormalLoad(k < 3 || k == 7 ? 3500 : 9000);
    switch (k) {
        case 0:
            rig->SetCamberAngle(0.05);
            rig->SetTimeDelay(0.02);
            rig->SetConstantLongitudinalSlip(0.2, 2.0);
            rig->SetSlipAngleFunction(std::make_shared<ChFunctionSine>(0.1, 1.0));
            break;
        case 1:
            rig->SetConstantLongitudinalSlip(0.3, 1.5);
            break;
        case 2:
            rig->SetCamberAngle(0.1);
            break;
        case 3:
            rig->SetLongSpeedFunction(std::make_shared<ChFunctionConst>(2.0));
            rig->SetAngSpeedFunction(std::make_shared<ChFunctionConst>(4.4));
            rig->SetSteeringAngleFunction(std::make_shared<ChFunctionSine>(0.15, 2.0));
            rig->EnableSteeringFeedback(true, 0.05);
            break;
        case 4:
            rig->SetConstantLongitudinalSlip(-0.1, 2.0);
            rig->SetSteeringAngleFunction(std::make_shared<ChFunctionConst>(0.1));
            break;
        case 5:
            rig->SetTimeDelay(0.05);
            rig->SetLongSpeedFunction(std::make_shared<ChFunctionRamp>(0, 2.0));
            rig->SetAngSpeedFunction(std::make_shared<ChFunctionRamp>(0, 5.0));
            rig->SetSteeringActuatorFunction(std::make_shared<ChFunctionRamp>(0, 0.06));
            break;
        case 7:
            rig->SetCamberAngle(-0.1);
            break;
    }
    rig->Initialize(mode, drop);
    auto hub = rig->m_wheel_assembly->GetHub();
    std::printf("0,%d", k);
    p(rig->m_wheel_assembly->GetRadius()); p(rig->GetMass()); p(rig->m_chassis_body->GetMass()); p(rig->m_wheel_assembly->GetMass());
    p(rig->m_terrain_height); p(rig->m_terrain_offset);
    V(hub->GetPos()); Q(hub->GetRot()); p(rig->m_steer_yaw0);
    p(rig->m_travel_motor ? rig->m_travel_motor->GetMotorPos() : 0); p(rig->m_travel_motor ? rig->m_travel_motor->GetMotorForce() : 0);
    p((double)rig->GetSteeringMap().GetTable().size()); p(rig->m_steer_input != Rig::SteeringInput::NONE);
    std::printf("\n");
    for (const auto& point : rig->GetSteeringMap().GetTable())
        std::printf("1,%d,%.17g,%.17g\n", k, point.first, point.second);
    for (int i = 1; i <= steps; i++) {
        rig->Advance(2e-3);
        if (i % every)
            continue;
        std::printf("2,%d,%d", k, i);
        p(sys.GetChTime()); p(rig->OutputEnabled()); p(rig->GetTimeDelay()); p(rig->m_drop_motor ? rig->m_drop_motor->IsDisabled() : 0);
        V(rig->GetWheelPos()); Q(hub->GetRot()); V(hub->GetPosDt()); V(hub->GetAngVelLocal());
        V(rig->GetPos()); p(rig->m_chassis_body->GetPos().z());
        p(rig->GetSteeringActuatorCoordinate()); p(rig->GetSteeringAngle()); p(rig->m_steer_offset);
        p(rig->m_lin_motor ? rig->m_lin_motor->GetMotorForce() : 0); p(rig->m_rot_motor ? rig->m_rot_motor->GetMotorLoad() : 0);
        auto f = rig->m_wheel_assembly->ReportForces(*rig->m_terrain);
        V(f.force); V(f.moment);
        p(rig->GetDBP()); p(rig->GetLongitudinalSlip()); p(rig->GetSlipAngle()); p(rig->GetCamberAngle());
        double travel = 0;
        for (const auto& c : rig->GetOutputChannels())
            if (c.name == "suspension_travel")
                travel = c.value;
        p(travel);
        std::printf("\n");
    }
}

static void loaded(double load) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_TMeasyTire.json"));
    Rig rig(sys, wheel, tire, ReadSuspensionJSON(GetVehicleDataFile("hmmwv/suspension/HMMWV_DoubleWishboneFront.json")));
    rig.SetStepsize(1e-3);
    rig.SetTerrainRigid(Rig::TerrainPatchSize(6, 4), Rig::TerrainParamsRigid());
    rig.SetNormalLoad(load);
    rig.SetLongSpeedFunction(std::make_shared<ChFunctionConst>(2.0));
    rig.SetAngSpeedFunction(std::make_shared<ChFunctionConst>(4.4));
    rig.SetSteeringAngleFunction(std::make_shared<ChFunctionSine>(0.15, 2.0));
    rig.Initialize(Rig::Mode::TEST, 0.5);
    std::printf("5");
    p(load), p(rig.m_travel_motor->GetMotorPos()), p(rig.m_travel_motor->GetMotorForce());
    V(rig.m_wheel_assembly->GetHub()->GetPos());
    p((double)rig.GetSteeringMap().GetTable().size());
    std::printf("\n");
}

static void flat(double camber) {
    ChSystemSMC sys;
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_RigidTire.json"));
    Rig rig(sys, wheel, tire);
    rig.SetStepsize(1e-3);
    Rig::TerrainParamsRigid road;
    road.mu = 0.7f;
    rig.SetTerrainRigid(Rig::TerrainPatchSize(6, 4), road);
    rig.SetNormalLoad(3500);
    rig.SetCamberAngle(camber);
    rig.Initialize(Rig::Mode::DROP, 0.5);
    for (int i = 1; i <= 48; i++) {
        rig.Advance(1e-3);
        std::printf("6"), p(camber), p(i), p((double)sys.GetNumContacts()), p(rig.m_wheel_assembly->GetHub()->GetPos().z());
        std::printf("\n");
    }
}

static void arm() {
    ChSystemSMC sys;
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
    auto base = std::make_shared<ChBody>();
    base->SetFixed(true);
    sys.AddBody(base);
    auto body = std::make_shared<ChBody>();
    body->SetPos(ChVector3d(0.2, 0, 0));
    body->SetMass(2);
    body->SetInertiaXX(ChVector3d(0.02, 0.05, 0.04));
    sys.AddBody(body);
    auto motor = std::make_shared<ChLinkMotorRotationAngle>();
    motor->Initialize(body, base, ChFramed(ChVector3d(0.1, 0, 0), QUNIT));
    sys.AddLink(motor);
    Rig::SteeringActuatorRotational actuator(motor);
    actuator.SetFunction(std::make_shared<ChFunctionSine>(0.6, 1.5));
    for (int i = 1; i <= 200; i++) {
        sys.DoStepDynamics(2e-3);
        if (i % 10 == 0)
            std::printf("3,%d,%.17g,%.17g,%.17g\n", i, sys.GetChTime(), actuator.GetCoordinate(), body->GetRot().GetRotVec().z());
    }
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    std::cout.setstate(std::ios_base::failbit);  // the rig reports its phases on cout
    using M = Rig::Mode;
    run(0, M::TEST, 300, 5);
    run(1, M::TEST, 250, 5);
    run(2, M::DROP, 50, 2);
    run(3, M::TEST, 250, 5);
    run(4, M::TEST, 250, 5);
    run(5, M::TEST, 250, 5);
    run(6, M::SUSPEND, 40, 2);
    run(7, M::SUSPEND, 20, 2);
    run(8, M::DROP, 60, 2);
    for (double camber : {0.0, 1e-17, -1e-17, 4e-17, 1e-15})
        flat(camber);
    for (double load : {0.0, 15000.0, 30000.0, 100000.0, 1000000.0})
        loaded(load);
    arm();
    Rig::TerrainParamsRigid r;
    Rig::TerrainParamsSCM c;
    Rig::TerrainParamsGranular g;
    std::printf("4");
    for (double v : {double(r.mu), double(r.cr), double(r.Y), c.Bekker_Kphi, c.Bekker_Kc, c.Bekker_n, c.Mohr_cohesion, c.Mohr_friction, c.Janosi_shear, c.grid_spacing, double(c.vis_mesh), g.radius, g.density, g.friction, g.cohesion, g.Young_modulus})
        p(v);
    std::printf("\n");
    return 0;
}
CPP
mkdir -p "$out/chrono_vehicle"
sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$out/chrono_vehicle/ChConfigVehicle.h"
"${CXX:-$compiler}" -std=c++17 -O1 -g0 -DNDEBUG -fno-access-control \
    -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -I"$out" \
    -isystem "$eigen" "$out/rig.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$out/rig"
"$out/rig" "$root/data" > "$out/wheel-rig-model.csv"
