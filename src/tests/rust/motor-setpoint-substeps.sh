#!/usr/bin/env bash
# Usage: bash motor-setpoint-substeps.sh BUILD OUT
# Motors driven by a ChFunctionSetpoint that is commanded less often than the system steps, as a vehicle that
# synchronizes once per several dynamics steps does. SetSetpoint(y, time) computes the rate over the time since the
# previous call, and the function keeps that value and rate through the steps that follow without a call; a second
# call at the same time keeps the rate and becomes the base of the next difference. The residual C of
# ChLinkMotorRotationAngle and ChLinkMotorLinearPosition is the one of the last Update (the previous step), as in
# motor-setpoint-residual.sh; the first step is preceded by a fresh Update.
# Schedule: a call before step k when k = 1, 5, 9, ... (every fourth step) with y = 0.2 + 0.01 * (k - 1) up to
# k = 41, then y = 0.6 - 0.015 * (k - 41); before step 21 the call is made twice, first with 0.9 and then with the
# scheduled value; no call from step 49 to step 60. The angle motor uses the schedule in radians, the linear motor
# half of it in metres. No gravity, PSOR with 2000 sweeps and tolerance zero, steps of 1 ms, 60 steps.
# Scene 0: ChLinkMotorRotationAngle between a rotor (body 1, mass 2, inertia 0.1, 0.1, 0.2) and a fixed truss
# (body 2), frame at the origin, axis Z. Scene 1: ChLinkMotorLinearPosition with the FREE guide between a slider
# (body 1, mass 3) and the truss, frame at the origin, axis Z. Scene 2: the angle motor of scene 0 with 6.5 times the
# schedule, 1.3 to 3.9 rad (5.85 rad for the first call before step 21): the residual, the vector part of the
# quaternion error, holds angles beyond pi.
# Scene 3: the angle motor of scene 0 commanded before every step from step 3 on (the first call comes at the summed
# time of two steps, so it takes the rate y / x over last_x = 0), with y = 0.1 + 0.02 (k - 3) - 0.0003 (k - 3)^2; no
# call before steps 40 to 44; two calls before steps 30 and 50, first with 0.7 and then with the scheduled value. The
# rate of every call is the difference of the setpoints over the difference of the summed system times.
# Headerless cpp.csv, one row per step: scene, step, time, held value and rate of the function after the step,
# motor angle or position, body 1 rotation[wxyz], position[3], velocity[3], world angular velocity[3].
# With --output, emit the ChSystem::WriteOutput frame instead (scene, step, coordinate, rate and torque or force).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-setpoint-substeps.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/input_output/ChOutputASCII.h"
#include <sstream>
#include <iomanip>
#include <iostream>

using namespace chrono;

double schedule(int k) {
    if (k <= 41)
        return 0.2 + 0.01 * (k - 1);
    return 0.6 - 0.015 * (k - 41);
}

double every_step(int k) {
    const double n = k - 3;
    return 0.1 + 0.02 * n - 0.0003 * n * n;
}

void run(int scene, bool output) {
    constexpr double dt = 1e-3;
    ChSystemNSC sys;
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    sys.SetSolverType(ChSolver::Type::PSOR);
    sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
    sys.GetSolver()->AsIterative()->SetTolerance(0);
    auto body = chrono_types::make_shared<ChBody>();
    body->SetMass(scene != 1 ? 2 : 3);
    body->SetInertiaXX({0.1, 0.1, 0.2});
    sys.AddBody(body);
    auto truss = chrono_types::make_shared<ChBody>();
    truss->SetFixed(true);
    sys.AddBody(truss);
    auto f = chrono_types::make_shared<ChFunctionSetpoint>();
    std::shared_ptr<ChLinkMotorRotationAngle> angle;
    std::shared_ptr<ChLinkMotorLinearPosition> linear;
    if (scene != 1) {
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
    auto vec = [](ChVector3d v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); };
    const double scale = scene == 0 || scene == 3 ? 1 : (scene == 1 ? 0.5 : 6.5);
    for (int k = 1; k <= 60; ++k) {
        const double y = scale * schedule(k);
        if (scene == 3) {
            if (k >= 3 && (k < 40 || k > 44)) {
                if (k == 30 || k == 50)
                    f->SetSetpoint(0.7, sys.GetChTime());
                f->SetSetpoint(every_step(k), sys.GetChTime());
            }
        } else if ((k - 1) % 4 == 0 && k < 49) {
            if (k == 21)
                f->SetSetpoint(scale * 0.9, sys.GetChTime());
            f->SetSetpoint(y, sys.GetChTime());
        }
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("integration failed");
        if (output) {
            std::stringstream text;
            text << std::setprecision(17);
            ChOutputASCII db(text, ChOutput::Mode::FRAMES);
            sys.WriteOutput(k, db);
            std::string label;
            double position, rate, load;
            const char* coordinate = linear ? "POS/VEL:" : "ANG/VEL:";
            while (text >> label && label != coordinate) {
            }
            if (!(text >> position >> rate >> label >> load) || label != (linear ? "FORCE:" : "TORQUE:"))
                throw std::runtime_error("missing setpoint motor in output frame");
            std::cout << scene << ',' << k << ',' << position << ',' << rate << ',' << load << '\n';
            continue;
        }
        const ChQuaterniond q = body->GetRot();
        std::cout << scene << ',' << k << ',' << sys.GetChTime() << ',' << f->GetVal(0) << ',' << f->GetDer(0) << ','
                  << (scene != 1 ? angle->GetMotorAngle() : linear->GetMotorPos()) << ',' << q.e0() << ','
                  << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(body->GetPos());
        vec(body->GetPosDt());
        vec(body->GetAngVelParent());
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    for (int i = 0; i < 4; i++)
        run(i, argc == 2 && std::string(argv[1]) == "--output");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "${@:3}" > "$out/cpp.csv"
