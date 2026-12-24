#!/usr/bin/env bash
# Usage: bash wheel-test-rig.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON. Runs the real
# ChWheelTestRig with the HMMWV wheel and Fiala tire of data/vehicle/hmmwv on a
# rigid patch, in five scenarios: TEST with constant slip, a slip angle and
# camber; TEST with given speed functions, a settling time and no gravity; DROP;
# SUSPEND; TEST with a normal load too small for the rig. Output wheel-test-rig.csv,
# CSV without header, 17 significant digits:
#   I,case,mode,gravity,total mass,chassis mass,carrier mass,slip mass,carrier Ixx,
#     terrain height,terrain offset,hub x,y,z,radius,settling time,time delay,patch center x,
#     wheel assembly mass,wheel mass
#   S,case,step,time before,time after,output,time delay,drop disabled,
#     hub x,y,z,qw,qx,qy,qz,vx,vy,vz,local wx,wy,wz,
#     21 output channels (GetOutputChannels),patch end reached,
#     carrier motor speed,wheel motor speed,slip lock angle,drop motor speed (at time after; -1e300 without motor),
#     raw carrier motor force,raw wheel motor load,raw wheel force x,y,z,moment x,y,z
#   F,case,x,carrier speed,wheel speed   the constant-slip functions (m_ls_fun, m_rs_fun) after Initialize
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheel-test-rig.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/rig.cpp" <<'CPP'
#include <cstdio>
#include <iostream>
#include <string>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/functions/ChFunctionSine.h"
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono/core/ChFrame.h"
#include "chrono/geometry/ChGeometry.h"
#include <map>
#include <vector>
#include <memory>
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
// Read the private state of the compiled class.
#define private public
#define protected public
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h"
#undef private
#undef protected
using namespace chrono;
using namespace chrono::vehicle;
using M = ChWheelTestRig::Mode;

static void p(double v) { std::printf(",%.17g", v); }
static double fval(const std::shared_ptr<ChFunction>& f, double t) { return f ? f->GetVal(t) : -1e300; }

static void run(int k, M mode, int steps) {
    ChSystemSMC sys;
    auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_FialaTire.json"));
    ChWheelTestRig rig(sys, wheel, tire);
    double drop = 0.5;
    rig.SetTerrainRigid(ChWheelTestRig::TerrainPatchSize(1.6, 1.0), ChWheelTestRig::TerrainParamsRigid());
    switch (k) {
        case 0:
            rig.SetNormalLoad(3000);
            rig.SetCamberAngle(0.05);
            rig.SetTimeDelay(0.1);
            rig.SetConstantLongitudinalSlip(0.2, 1.0);
            rig.SetSlipAngleFunction(chrono_types::make_shared<ChFunctionSine>(0.1, 1.0));
            break;
        case 1:
            rig.SetGravitationalAcceleration(0);
            rig.SetSettlingTime(0.05);
            rig.SetLongSpeedFunction(chrono_types::make_shared<ChFunctionConst>(0.5));
            rig.SetAngSpeedFunction(chrono_types::make_shared<ChFunctionSine>(-2.0, 0.5));
            drop = -0.3;  // rising: the drop never ends
            break;
        case 2:
            rig.SetNormalLoad(2000);
            break;
        case 3:
            rig.SetConstantLongitudinalSlip(-0.5, 2.0);
            break;
        case 4:
            rig.SetNormalLoad(10);
            rig.SetTimeDelay(0.02);
            rig.SetLongSpeedFunction(chrono_types::make_shared<ChFunctionConst>(-0.4));
            break;
    }
    rig.Initialize(mode, drop);
    auto hub = rig.m_wheel_assembly->GetHub();
    std::printf("I,%d,%d", k, (int)mode);
    p(rig.m_grav); p(rig.GetMass()); p(rig.m_chassis_body->GetMass()); p(rig.m_carrier_body->GetMass());
    p(rig.m_slip_body->GetMass()); p(rig.m_carrier_body->GetInertiaXX().x());
    p(rig.m_terrain_height); p(rig.m_terrain_offset);
    p(hub->GetPos().x()); p(hub->GetPos().y()); p(hub->GetPos().z()); p(rig.m_wheel_assembly->GetRadius());
    p(rig.GetSettlingTime()); p(rig.GetTimeDelay()); p(rig.GetPatchCenterX());
    p(rig.m_wheel_assembly->GetMass()); p(rig.m_wheel_assembly->GetWheelMass());
    std::printf("\n");
    if (rig.m_long_slip_constant && mode == M::TEST) {
        for (double x : {-1.0, 0.0, 0.25, 0.2500001, 0.3, 0.5, 0.7499999, 0.75, 0.8, 2.0})
            std::printf("F,%d,%.17g,%.17g,%.17g\n", k, x, rig.m_ls_fun->GetVal(x), rig.m_rs_fun->GetVal(x));
    }
    const double step = 2e-3;
    for (int i = 0; i < steps; i++) {
        double t0 = sys.GetChTime();
        rig.Advance(step);
        double t = sys.GetChTime();
        std::printf("S,%d,%d", k, i);
        p(t0); p(t); p(rig.OutputEnabled()); p(rig.GetTimeDelay());
        p(rig.m_drop_motor ? rig.m_drop_motor->IsDisabled() : 0);
        auto pos = hub->GetPos();
        auto q = hub->GetRot();
        auto v = hub->GetPosDt();
        auto w = hub->GetAngVelLocal();
        for (double x : {pos.x(), pos.y(), pos.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()})
            p(x);
        for (const auto& c : rig.GetOutputChannels())
            p(c.value);
        p(rig.PatchEndReached());
        p(rig.m_lin_motor ? fval(rig.m_lin_motor->GetSpeedFunction(), t) : -1e300);
        p(rig.m_rot_motor ? fval(rig.m_rot_motor->GetSpeedFunction(), t) : -1e300);
        p(rig.m_slip_lock ? fval(rig.m_slip_lock->GetMotionAng1(), t) : -1e300);
        p(rig.m_drop_motor ? fval(rig.m_drop_motor->GetSpeedFunction(), t) : -1e300);
        p(rig.m_lin_motor ? rig.m_lin_motor->GetMotorForce() : 0);
        p(rig.m_rot_motor ? rig.m_rot_motor->GetMotorLoad() : 0);
        auto f = rig.m_wheel_assembly->ReportForces(*rig.m_terrain);
        for (double x : {f.force.x(), f.force.y(), f.force.z(), f.moment.x(), f.moment.y(), f.moment.z()})
            p(x);
        std::printf("\n");
    }
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    std::cout.setstate(std::ios_base::failbit);  // the rig reports its phases on cout
    run(0, M::TEST, 400);
    run(1, M::TEST, 60);
    run(2, M::DROP, 40);
    run(3, M::SUSPEND, 20);
    run(4, M::TEST, 60);
    return 0;
}
CPP

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
"$compiler" "${flags[@]}" "$tmp/rig.cpp" -lChrono_vehicle -lChrono_core -o "$tmp/rig"
"$tmp/rig" "$root/data" > "$out/wheel-test-rig.csv"
