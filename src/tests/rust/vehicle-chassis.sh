#!/usr/bin/env bash
# Usage: bash src/tests/rust/vehicle-chassis.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# Headerless cpp.csv from the real ChChassis, ChChassisRear and ChVehicle code, first in the
# ISO world frame (world 0), then after ChWorldFrame::SetYUP (world 1). The first two columns
# are the row kind and the world.
# 0 ChChassis::Initialize: world, case, COM frame in REF (position xyz, quaternion wxyz), initial
#   position xyz, rotation wxyz, forward speed, driver position xyz; then body REF position xyz and
#   quaternion wxyz, COM position xyz and quaternion wxyz, COM velocity xyz, GetPos xyz, GetRot wxyz,
#   GetDriverPos xyz, GetSpeed, GetCOMSpeed.
# 1 Chassis motion: world, case, motion, COM velocity xyz, COM angular velocity in the parent xyz,
#   COM acceleration xyz, angular acceleration in the parent xyz, terrain normal xyz (an ISO
#   direction re-expressed with ChWorldFrame::FromISO); then
#   GetLinearVelocity xyz, GetAngularVelocity xyz, GetSpeed, GetCOMSpeed, GetRollRate, GetPitchRate,
#   GetYawRate, GetTurnRate, for points (0.7,-0.4,0.3) and (-2,1,-0.5) GetPointLocation xyz,
#   GetPointVelocity xyz, GetPointAcceleration xyz, the drag force xyz, point xyz and torque xyz of
#   SetAerodynamicDrag(0.5, 2.5, 1.2), then ChVehicle GetRoll, GetPitch, GetSlipAngle and GetRoll,
#   GetPitch on a terrain with the given normal.
# 2 ChChassisRear::Initialize behind case 1: world, rear COM frame in REF (position xyz, quaternion
#   wxyz), front rear-connector xyz, rear front-connector xyz; then REF position xyz, quaternion wxyz,
#   COM position xyz, COM velocity xyz.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono shared build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
cat > "$out/chassis.cpp" <<'CPP'
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/ChWorldFrame.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Spec {
    ChFrame<> com;
    ChMatrix33<> inertia;
    ChVector3d rear;
    ChCoordsys<> driver;
};

struct Chassis : public ChChassis {
    Spec s;
    Chassis(const Spec& spec) : ChChassis("chassis", false), s(spec) {}
    std::string GetTemplateName() const override { return "Test"; }
    ChCoordsys<> GetLocalDriverCoordsys() const override { return s.driver; }
    const ChVector3d GetLocalPosRearConnector() const override { return s.rear; }
    void EnableCollision(bool) override {}
    void OnInitialize(ChVehicle*, const ChCoordsys<>&, double, int) override {}
    double GetBodyMass() const override { return 1500; }
    ChFrame<> GetBodyCOMFrame() const override { return s.com; }
    ChMatrix33<> GetBodyInertia() const override { return s.inertia; }
    void Drag(ChVector3d& f, ChVector3d& p, ChVector3d& t) const { m_external_loads[0]->Update(0, *this, f, p, t); }
};

struct Rear : public ChChassisRear {
    Spec s;
    ChVector3d front;
    Rear(const Spec& spec, const ChVector3d& f) : ChChassisRear("rear"), s(spec), front(f) {}
    std::string GetTemplateName() const override { return "Test"; }
    const ChVector3d& GetLocalPosFrontConnector() const override { return front; }
    void EnableCollision(bool) override {}
    void OnInitialize(std::shared_ptr<ChChassis>, int) override {}
    double GetBodyMass() const override { return 400; }
    ChFrame<> GetBodyCOMFrame() const override { return s.com; }
    ChMatrix33<> GetBodyInertia() const override { return s.inertia; }
};

struct Vehicle : public ChVehicle {
    Vehicle(ChSystem* sys) : ChVehicle("vehicle", sys) {}
    std::string GetTemplateName() const override { return "Test"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
    void SetChassis(std::shared_ptr<ChChassis> c) { m_chassis = c; }
};

struct Terrain : public ChTerrain {
    ChVector3d n;
    ChVector3d GetNormal(const ChVector3d&) const override { return n; }
};

void V(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Q(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

int main(int argc, char** argv) {
    int world = argc > 1 ? std::atoi(argv[1]) : 0;
    if (world == 1)
        ChWorldFrame::SetYUP();
    std::cout << std::setprecision(17);
    ChSystemNSC sys;
    const Spec specs[] = {
        {ChFrame<>(ChVector3d(0.3, -0.1, 0.4)), ChMatrix33<>(ChVector3d(500, 2000, 2200), ChVector3d(0, 0, 0)),
         ChVector3d(-2, 0, 0), ChCoordsys<>(ChVector3d(0.5, 0.6, 1.2), QuatFromAngleZ(0.1))},
        {ChFrame<>(ChVector3d(-0.2, 0.05, 0.6), QuatFromAngleY(0.3) * QuatFromAngleX(0.2)),
         ChMatrix33<>(ChVector3d(600, 1800, 2100), ChVector3d(-12, 30, 5)), ChVector3d(-2, 0.1, 0.3),
         ChCoordsys<>(ChVector3d(-0.4, 0.5, 1.0), QUNIT)},
        {ChFrame<>(), ChMatrix33<>(1), ChVector3d(0, 0, 0), ChCoordsys<>()},
        {ChFrame<>(ChVector3d(0.1, 0, 0.2)), ChMatrix33<>(1), ChVector3d(0, 0, 0), ChCoordsys<>(ChVector3d(1, 0, 0), QUNIT)},
    };
    const ChCoordsys<> poses[] = {ChCoordsys<>(ChVector3d(1, 2, 0.5), QuatFromAngleZ(0.4)),
                                  ChCoordsys<>(ChVector3d(-3, 4, 1), QuatFromAngleZ(-2.0) * QuatFromAngleY(0.15) * QuatFromAngleX(-0.1)),
                                  ChCoordsys<>(), ChCoordsys<>(ChVector3d(0, 0, 2), QuatFromAngleY(CH_PI_2))};
    const double speeds[] = {5, -2, 0, 1};
    struct Motion {
        ChVector3d v, w, a, alpha, n;
    };
    const Motion motions[] = {
        {{4, 0.5, -0.2}, {0.1, -0.2, 0.3}, {1, -2, 0.5}, {0.4, 0.1, -0.2}, {0, 0, 1}},
        {{-3, 1, 0}, {0, 0, -0.5}, {0, 0, 0}, {0, 0, 0}, ChVector3d(0.1, -0.2, 1).GetNormalized()},
        {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {0.6, 0, 0.8}},
        {{5e-5, 1, 0}, {2, 0, 0}, {0, 3, 0}, {0, 0, 1}, ChVector3d(0.3, 0.9, 0.3).GetNormalized()},
    };
    const ChVector3d points[] = {{0.7, -0.4, 0.3}, {-2, 1, -0.5}};
    std::shared_ptr<Chassis> front;
    for (int c = 0; c < 4; ++c) {
        Vehicle vehicle(&sys);
        auto chassis = chrono_types::make_shared<Chassis>(specs[c]);
        chassis->Initialize(&vehicle, poses[c], speeds[c]);
        chassis->SetAerodynamicDrag(0.5, 2.5, 1.2);
        vehicle.SetChassis(chassis);
        auto body = chassis->GetBody();
        std::cout << 0 << ',' << world << ',' << c;
        V(specs[c].com.GetPos());
        Q(specs[c].com.GetRot());
        V(poses[c].pos);
        Q(poses[c].rot);
        std::cout << ',' << speeds[c];
        V(specs[c].driver.pos);
        V(body->GetFrameRefToAbs().GetPos());
        Q(body->GetFrameRefToAbs().GetRot());
        V(body->GetPos());
        Q(body->GetRot());
        V(body->GetPosDt());
        V(chassis->GetPos());
        Q(chassis->GetRot());
        V(chassis->GetDriverPos());
        std::cout << ',' << chassis->GetSpeed() << ',' << chassis->GetCOMSpeed() << '\n';
        for (int m = 0; m < 4; ++m) {
            const auto& mo = motions[m];
            body->SetPosDt(mo.v);
            body->SetAngVelParent(mo.w);
            body->SetPosDt2(mo.a);
            body->SetAngAccParent(mo.alpha);
            body->Update(0, UpdateFlags::UPDATE_ALL_NO_VISUAL);
            Terrain terrain;
            terrain.n = ChWorldFrame::FromISO(mo.n);
            std::cout << 1 << ',' << world << ',' << c << ',' << m;
            V(mo.v);
            V(mo.w);
            V(mo.a);
            V(mo.alpha);
            V(terrain.n);
            V(chassis->GetLinearVelocity());
            V(chassis->GetAngularVelocity());
            std::cout << ',' << chassis->GetSpeed() << ',' << chassis->GetCOMSpeed() << ',' << chassis->GetRollRate()
                      << ',' << chassis->GetPitchRate() << ',' << chassis->GetYawRate() << ',' << chassis->GetTurnRate();
            for (const auto& p : points) {
                V(chassis->GetPointLocation(p));
                V(chassis->GetPointVelocity(p));
                V(chassis->GetPointAcceleration(p));
            }
            ChVector3d f, pt, t;
            chassis->Drag(f, pt, t);
            V(f);
            V(pt);
            V(t);
            std::cout << ',' << vehicle.GetRoll() << ',' << vehicle.GetPitch() << ',' << vehicle.GetSlipAngle() << ','
                      << vehicle.GetRoll(terrain) << ',' << vehicle.GetPitch(terrain) << '\n';
        }
        if (c == 1)
            front = chassis;
    }
    const Spec rear_spec = {ChFrame<>(ChVector3d(0.4, 0, 0.1), QuatFromAngleX(0.1)), ChMatrix33<>(ChVector3d(50, 80, 90), ChVector3d(0, 0, 0)),
                            ChVector3d(0), ChCoordsys<>()};
    const ChVector3d rear_front(1.5, 0, 0.2);
    Vehicle vehicle(&sys);
    auto rear = chrono_types::make_shared<Rear>(rear_spec, rear_front);
    rear->Initialize(front);
    auto body = rear->GetBody();
    std::cout << 2 << ',' << world;
    V(rear_spec.com.GetPos());
    Q(rear_spec.com.GetRot());
    V(specs[1].rear);
    V(rear_front);
    V(body->GetFrameRefToAbs().GetPos());
    Q(body->GetFrameRefToAbs().GetRot());
    V(body->GetPos());
    V(body->GetPosDt());
    std::cout << '\n';
}
CPP
mkdir -p "$out/chrono_vehicle"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -I"$build/src" -isystem "$eigen" "$out/chassis.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" \
    -lChrono_vehicle -lChrono_core -o "$out/chassis"
{ "$out/chassis" 0; "$out/chassis" 1; } > "$out/cpp.csv"
