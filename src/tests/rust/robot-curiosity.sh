#!/usr/bin/env bash
# Usage: bash src/tests/rust/robot-curiosity.sh BUILD OUT (shared Chrono_core)
# Headerless CSV from the real Curiosity rover with the full chassis, a tilted base pose and NSC contact.
#   kind 0, one row per body in creation order: 0, variant (0 full rover, 2 only the scarecrow chassis), index, mass, REF position xyz,
#     REF rotation wxyz, COM position xyz, world inertia xx yy zz xy xz yz (about the COM).
#   kind 1, one row per link: 1, variant (0 speed driver, 1 DC motor control), index, type (0 revolute,
#     1 universal, 2 speed motor, 3 angle motor, 4 spring), body 1, body 2, then the world frame 1 position xyz
#     and rotation wxyz, or for a spring the two world points and the rest length.
#   kind 2, one row per Update call: 2, variant (2 scarecrow speed driver without ramp), call, time, then for each motor link in link order the value,
#     first and second derivative of a speed motor function or the value of an angle motor function, then
#     the applied load of the six drive shafts.
set -euo pipefail
build=$(realpath "${1:?Provide Chrono_core shared build directory}")
mkdir -p "${2:?Provide output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
data=$(cygpath -m "$root/data" 2>/dev/null || echo "$root/data")
cat > "$out/curiosity.cpp" <<'CPP'
#include <iomanip>
#include <iostream>
#include "chrono/core/ChDataPath.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChBodyAuxRef.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_models/robot/curiosity/Curiosity.h"

using namespace chrono;
using namespace chrono::curiosity;

void Put(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
void Put(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

const ChVector3d base_pos(0.25, -0.5, 0.75);
const ChQuaternion<> base_rot = QuatFromAngleZ(0.75) * QuatFromAngleX(0.125);

int Index(ChSystem& sys, const ChBodyFrame* b) {
    const auto& bodies = sys.GetBodies();
    for (size_t i = 0; i < bodies.size(); ++i)
        if (static_cast<const ChBodyFrame*>(bodies[i].get()) == b)
            return static_cast<int>(i);
    return -1;
}

void Links(ChSystem& sys, int variant) {
    int n = 0;
    for (auto& l : sys.GetLinks()) {
        int type = -1;
        if (std::dynamic_pointer_cast<ChLinkLockRevolute>(l))
            type = 0;
        else if (std::dynamic_pointer_cast<ChLinkUniversal>(l))
            type = 1;
        else if (std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(l))
            type = 2;
        else if (std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(l))
            type = 3;
        else if (std::dynamic_pointer_cast<ChLinkTSDA>(l))
            type = 4;
        auto link = std::dynamic_pointer_cast<ChLink>(l);
        std::cout << "1," << variant << ',' << n++ << ',' << type << ',' << Index(sys, link->GetBody1()) << ','
                  << Index(sys, link->GetBody2());
        if (auto s = std::dynamic_pointer_cast<ChLinkTSDA>(l)) {
            Put(s->GetPoint1Abs());
            Put(s->GetPoint2Abs());
            std::cout << ',' << s->GetRestLength();
        } else {
            auto f = link->GetFrame1Abs();
            Put(f.GetPos());
            Put(f.GetRot());
        }
        std::cout << '\n';
    }
}

void Drive(ChSystem& sys, Curiosity& rover, int variant, int call, double time) {
    sys.SetChTime(time);
    rover.Update();
    std::cout << "2," << variant << ',' << call << ',' << time;
    for (auto& l : sys.GetLinks()) {
        if (auto m = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(l)) {
            auto f = m->GetMotorFunction();
            std::cout << ',' << f->GetVal(time) << ',' << f->GetDer(time) << ',' << f->GetDer2(time);
        } else if (auto a = std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(l)) {
            std::cout << ',' << a->GetMotorFunction()->GetVal(time);
        }
    }
    for (int i = 0; i < 6; ++i)
        std::cout << ',' << rover.GetDriveshaft(static_cast<CuriosityWheelID>(i))->GetAppliedLoad();
    std::cout << '\n';
}

int main(int, char** argv) {
    SetChronoDataPath(std::string(argv[1]) + "/");
    std::cout << std::setprecision(17);
    auto parts = [](ChSystem& sys, int variant, size_t count) {
        const auto& bodies = sys.GetBodies();
        for (size_t i = 0; i < count; ++i) {
            auto b = bodies[i];
            ChMatrix33<> R(b->GetRot());
            ChMatrix33<> W = R * b->GetInertia() * R.transpose();
            auto a = std::dynamic_pointer_cast<ChBodyAuxRef>(b);
            std::cout << "0," << variant << ',' << i << ',' << b->GetMass();
            Put(a->GetFrameRefToAbs().GetPos());
            Put(a->GetFrameRefToAbs().GetRot());
            Put(b->GetPos());
            std::cout << ',' << W(0, 0) << ',' << W(1, 1) << ',' << W(2, 2) << ',' << W(0, 1) << ',' << W(0, 2) << ','
                      << W(1, 2) << '\n';
        }
    };
    {
        ChSystemNSC sys;
        auto driver = chrono_types::make_shared<CuriositySpeedDriver>(0.5, CH_PI);
        Curiosity rover(&sys);
        rover.SetDriver(driver);
        rover.Initialize(ChFrame<>(base_pos, base_rot));
        parts(sys, 0, sys.GetBodies().size());
        Links(sys, 0);
        // Ramp, hold, a repeated time and a decreasing time; steering beyond and within the limit.
        // The middle wheels ignore a steering command; the back wheels are not commanded singly, because
        // SetSteering(angle, C_LB) writes past the end of the four steering angles.
        int call = 0;
        Drive(sys, rover, 0, call++, 0.0);
        Drive(sys, rover, 0, call++, 0.125);
        driver->SetSteering(0.25);
        Drive(sys, rover, 0, call++, 0.25);
        Drive(sys, rover, 0, call++, 0.25);
        driver->SetSteering(2.0);
        driver->SetSteering(-0.75, C_RF);
        driver->SetSteering(0.5, C_LM);
        Drive(sys, rover, 0, call++, 0.5);
        driver->SetSteering(-85 * CH_DEG_TO_RAD, C_LF);
        Drive(sys, rover, 0, call++, 0.75);
        Drive(sys, rover, 0, call++, 0.375);
        Drive(sys, rover, 0, call++, 1.0);
    }
    {
        ChSystemNSC sys;
        auto driver = chrono_types::make_shared<CuriositySpeedDriver>(0.0, -2.0);
        Curiosity rover(&sys, CuriosityChassisType::Scarecrow, CuriosityWheelType::SimpleWheel);
        rover.SetDriver(driver);
        rover.Initialize(ChFrame<>(base_pos, base_rot));
        parts(sys, 2, 1);
        Drive(sys, rover, 2, 0, 0.0);
        Drive(sys, rover, 2, 1, 0.25);
    }
    {
        ChSystemNSC sys;
        auto driver = chrono_types::make_shared<CuriosityDCMotorControl>();
        driver->SetMotorStallTorque(450, C_RF);
        driver->SetMotorNoLoadSpeed(2.0, C_LB);
        Curiosity rover(&sys);
        rover.SetDriver(driver);
        rover.Initialize(ChFrame<>(base_pos, base_rot));
        Links(sys, 1);
        // Shaft speeds are the negative motor readings: above no-load, zero, inside the band and reversed.
        const double speeds[][6] = {{0, 0, 0, 0, 0, 0}, {-1, -2, -1.5, -0.5, -1.5, -4}, {-4, -CH_PI, -2.5, 1, -2.5, 0.25},
                                    {0.5, -3.5, -2, -CH_PI, -2, -3}, {-CH_PI / 2, -0.25, -1.75, 2, -1.75, -1}};
        int call = 0;
        for (auto& s : speeds) {
            for (int i = 0; i < 6; ++i)
                rover.GetDriveshaft(static_cast<CuriosityWheelID>(i))->SetPosDt(s[i]);
            driver->SetSteering(0.125 * call - 0.25);
            Drive(sys, rover, 1, call, 0.25 * call);
            ++call;
        }
    }
}
CPP
cd "$out"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/chrono/collision/bullet" -I"$build" -isystem "$eigen" -isystem "$yaml" \
    "$out/curiosity.cpp" "$root/src/chrono_models/robot/curiosity/Curiosity.cpp" \
    -Wl,--gc-sections -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$out/curiosity"
"$out/curiosity" "$data" > "$out/cpp.csv"
