#!/usr/bin/env bash
# Usage: bash wheel-rig-drop.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON. Runs the real ChWheelTestRig in DROP mode
# with the HMMWV wheel and rigid tire (cylinder) of data/vehicle/hmmwv on a rigid patch with the default
# TerrainParamsRigid, in its ChSystemSMC with ChCollisionSystemBullet (set as in the rig demos), the suggested
# margin, the envelope of ChSystemSMC (zero) and the default solver. The wheel starts 0.01 m above the patch and falls under gravity: 100 steps of the rig step.
# Output wheel-rig-drop.csv, CSV without header, 17 significant digits; the first field is the row kind:
#   0,step size,gravity,terrain height,patch center x,terrain offset,radius,
#     smc force model,adhesion model,tangential model,use material properties,characteristic speed,slip threshold
#   1,index,mass,Ixx,Iyy,Izz,x,y,z,qw,qx,qy,qz,envelope,margin,fixed   ground, carrier, chassis, slip, hub, patch
#   2,index,friction,restitution,Young,Poisson,kn,kt,gn,gt,adhesion,DMT adhesion   tire (0) and patch (1) materials
#   3,step,time,contacts,hub x,y,z,qw,qx,qy,qz,vx,vy,vz,wx,wy,wz (world)
set -euo pipefail
build=$(realpath "${1:?Provide a Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheel-rig-drop.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT

cat >"$tmp/rig.cpp" <<'CPP'
#include <cstdio>
#include <iostream>
#include <string>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/physics/ChContactMaterialSMC.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChShaftsMotorSpeed.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/collision/bullet/ChCollisionModelBullet.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/terrain/RigidTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
// Read the private state of the compiled class.
#define private public
#define protected public
#include "chrono_vehicle/wheeled_vehicle/test_rig/ChWheelTestRig.h"
using namespace chrono;
using namespace chrono::vehicle;

static void p(double v) { std::printf(",%.17g", v); }

static void body(int i, ChBody& b) {
    std::printf("1,%d", i);
    auto in = b.GetInertiaXX();
    auto x = b.GetPos();
    auto q = b.GetRot();
    double envelope = 0, margin = 0;
    if (auto m = b.GetCollisionModel()) {
        envelope = m->GetEnvelope();
        margin = m->GetSafeMargin();
    }
    for (double v : {b.GetMass(), in.x(), in.y(), in.z(), x.x(), x.y(), x.z(), q.e0(), q.e1(), q.e2(), q.e3(), envelope, margin,
                     double(b.IsFixed())})
        p(v);
    std::printf("\n");
}

static void material(int i, const std::shared_ptr<ChContactMaterial>& m) {
    auto s = std::static_pointer_cast<ChContactMaterialSMC>(m);
    std::printf("2,%d", i);
    for (double v : {(double)s->GetSlidingFriction(), (double)s->GetRestitution(), (double)s->GetYoungModulus(),
                     (double)s->GetPoissonRatio(), (double)s->GetKn(), (double)s->GetKt(), (double)s->GetGn(), (double)s->GetGt(),
                     (double)s->GetAdhesion(), (double)s->GetAdhesionMultDMT()})
        p(v);
    std::printf("\n");
}

int main(int argc, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    SetVehicleDataPath(std::string(argv[1]) + "/vehicle/");
    std::cout.setstate(std::ios_base::failbit);  // the rig reports its phases on cout
    ChSystemSMC sys;
    // A ChSystem has no collision system until one is set, as in the wheel rig demos.
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    auto wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
    auto tire = ReadTireJSON(GetVehicleDataFile("hmmwv/tire/HMMWV_RigidTire.json"));
    ChWheelTestRig rig(sys, wheel, tire);
    rig.SetTerrainRigid(ChWheelTestRig::TerrainPatchSize(1.6, 1.0), ChWheelTestRig::TerrainParamsRigid());
    rig.Initialize(ChWheelTestRig::Mode::DROP, 0.5);
    auto hub = rig.m_wheel_assembly->GetHub();
    auto terrain = std::static_pointer_cast<RigidTerrain>(rig.m_terrain);
    auto patch = terrain->GetPatches()[0];
    std::printf("0");
    for (double v : {rig.m_step_size, rig.m_grav, rig.m_terrain_height, rig.GetPatchCenterX(), rig.m_terrain_offset,
                     rig.m_wheel_assembly->GetRadius(), (double)sys.GetContactForceModel(), (double)sys.GetAdhesionForceModel(),
                     (double)sys.GetTangentialDisplacementModel(), (double)sys.UsingMaterialProperties(),
                     sys.GetCharacteristicImpactVelocity(), sys.GetSlipVelocityThreshold()})
        p(v);
    std::printf("\n");
    body(0, *rig.m_ground_body);
    body(1, *rig.m_carrier_body);
    body(2, *rig.m_chassis_body);
    body(3, *rig.m_slip_body);
    body(4, *hub);
    body(5, *patch->GetGroundBody());
    material(0, hub->GetCollisionModel()->GetShapeInstance(0).shape->GetMaterial());
    material(1, patch->GetGroundBody()->GetCollisionModel()->GetShapeInstance(0).shape->GetMaterial());
    for (int i = 0; i < 100; i++) {
        rig.Advance(rig.m_step_size);
        std::printf("3,%d", i);
        p(sys.GetChTime());
        p(sys.GetNumContacts());
        auto x = hub->GetPos();
        auto q = hub->GetRot();
        auto v = hub->GetPosDt();
        auto w = hub->GetAngVelParent();
        for (double c : {x.x(), x.y(), x.z(), q.e0(), q.e1(), q.e2(), q.e3(), v.x(), v.y(), v.z(), w.x(), w.y(), w.z()})
            p(c);
        std::printf("\n");
    }
    return 0;
}
CPP

flags=(-std=c++17 -O2 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen"
       -L"$build/lib" -Wl,-rpath,"$build/lib")
"$compiler" "${flags[@]}" "$tmp/rig.cpp" -lChrono_vehicle -lChrono_core -o "$tmp/rig"
"$tmp/rig" "$root/data" > "$out/wheel-rig-drop.csv"
