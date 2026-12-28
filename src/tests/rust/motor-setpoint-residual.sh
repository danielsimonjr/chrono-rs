#!/usr/bin/env bash
# Usage: bash motor-setpoint-residual.sh BUILD OUT
# Motors driven by a ChFunctionSetpoint whose value changes between steps. ChLinkMotorRotationAngle and
# ChLinkMotorLinearPosition compute their residual C in Update, and the linearized implicit Euler step of a system
# without contacts does not update again before it loads C: the step corrects toward the setpoint of the last Update
# (the previous step) while Ct carries the rate of the new setpoint. The first step is preceded by a fresh Update.
# SetSetpoint(y, time) is called before every step, so the rate is the backward difference over the last step.
# Schedule per step k = 1..90: 0.2 (a first step whose correction is clamped at 0.6 per second), held to step 10,
# then a ramp of +0.01 per step to step 40, then -0.02 per step through zero to step 80, then held. The angle motor
# uses the schedule in radians, the linear motor half of it in metres. No gravity, PSOR with 2000 sweeps and tolerance
# zero, steps of 1 ms.
# Scene 0: ChLinkMotorRotationAngle between a rotor (body 1, mass 2, inertia 0.1, 0.1, 0.2) and a fixed truss
# (body 2), frame at the origin, axis Z. Scene 1: ChLinkMotorLinearPosition with the FREE guide between a slider
# (body 1, mass 3) and the truss, frame at the origin, axis Z.
# Headerless cpp.csv, one row per step: scene, step, time, setpoint, motor angle or position, body 1 rotation[wxyz],
# position[3], velocity[3], world angular velocity[3].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(cd "$(dirname "$0")/../../.." && pwd)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-setpoint-residual.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/collision/ChCollisionShapeSphere.h"
#include "chrono/physics/ChContactMaterialNSC.h"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace chrono;

double schedule(int k) {
    if (k <= 10)
        return 0.2;
    if (k <= 40)
        return 0.2 + 0.01 * (k - 10);
    if (k <= 80)
        return 0.5 - 0.02 * (k - 40);
    return 0.5 - 0.02 * 40;
}

// Two independent pairs isolate the system-wide NSC update rule from the motor's own motion.
// A tangential pass touches on step 1 for the first pair and step 4 for the second.
void add_pass(ChSystemNSC& sys, double x, double y) {
    auto mat = chrono_types::make_shared<ChContactMaterialNSC>();
    mat->SetFriction(0);
    for (bool fixed : {true, false}) {
        auto sphere = chrono_types::make_shared<ChBody>();
        sphere->SetFixed(fixed);
        sphere->SetPos(fixed ? ChVector3d(x, 0, 0) : ChVector3d(x + 0.98, y, 0));
        if (!fixed)
            sphere->SetPosDt({0, 600, 0});
        sphere->AddCollisionShape(chrono_types::make_shared<ChCollisionShapeSphere>(mat, 0.5));
        sphere->EnableCollision(true);
        sys.AddBody(sphere);
    }
}

void run(int scene, std::ostream* contact = nullptr) {
    constexpr double dt = 1e-3;
    ChSystemNSC sys;
    if (contact)
        sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(scene == 0 ? 2 : 3);
    body->SetInertiaXX({0.1, 0.1, 0.2});
    sys.AddBody(body);
    auto truss = chrono_types::make_shared<ChBody>();
    truss->SetFixed(true);
    sys.AddBody(truss);
    auto f = chrono_types::make_shared<ChFunctionSetpoint>();
    std::shared_ptr<ChLinkMotorRotationAngle> angle;
    std::shared_ptr<ChLinkMotorLinearPosition> linear;
    if (scene == 0) {
        angle = chrono_types::make_shared<ChLinkMotorRotationAngle>();
        angle->Initialize(body, truss, ChFramed(VNULL));
        angle->SetAngleFunction(f);
        sys.AddLink(angle);
    } else {
        linear = chrono_types::make_shared<ChLinkMotorLinearPosition>();
        linear->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::FREE);
        linear->Initialize(body, truss, ChFramed(VNULL));
        linear->SetMotionFunction(f);
        sys.AddLink(linear);
    }
    if (contact) {
        add_pass(sys, 10, 0);
        add_pass(sys, 20, -1.8);
        int step = 0;
        for (double command : {0., 0.0002, -0.0001, 0.00015, 0.00005, -0.0001}) {
            f->SetSetpoint(command, sys.GetChTime());
            if (!sys.DoStepDynamics(dt))
                throw std::runtime_error("contact step failed");
            ++step;
            if (sys.GetNumContacts() != ((step == 1 || step == 4) ? 1 : 0))
                throw std::runtime_error("unexpected contact schedule");
            *contact << scene << ',' << step << ',' << sys.GetNumContacts() << ',' << command << ','
                     << (scene == 0 ? angle->GetMotorAngle() : linear->GetMotorPos()) << ','
                     << (scene == 0 ? body->GetAngVelParent().z() : body->GetPosDt().z()) << '\n';
        }
        return;
    }
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    for (int k = 1; k <= 90; ++k) {
        const double y = scene == 0 ? schedule(k) : 0.5 * schedule(k);
        f->SetSetpoint(y, sys.GetChTime());
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("integration failed");
        const ChQuaterniond q = body->GetRot();
        std::cout << scene << ',' << k << ',' << sys.GetChTime() << ',' << y << ','
                  << (scene == 0 ? angle->GetMotorAngle() : linear->GetMotorPos()) << ',' << q.e0() << ','
                  << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(body->GetPos());
        vec(body->GetPosDt());
        vec(body->GetAngVelParent());
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc != 2)
        return 1;
    std::ofstream contact(argv[1]);
    contact.exceptions(std::ios::badbit | std::ios::failbit);
    contact << std::setprecision(17);
    for (int i = 0; i < 2; i++)
        run(i, &contact);
    contact.close();
    std::cout << std::setprecision(17);
    for (int i = 0; i < 2; i++)
        run(i);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/contact.csv" > "$out/cpp.csv"
