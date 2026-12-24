#!/usr/bin/env bash
# Usage: bash archive-spindle.sh BUILD OUT [REWRITTEN_CHECKPOINT_DIR]
# Archived ChLinkMotorRotationSpeed, Angle and Torque with the spindle constraints that free more than the axis.
# Cases 0 to 8 are 3 * motor + spindle: motors speed, angle, torque; spindles CYLINDRICAL, OLDHAM, FREE
# (ChLinkMotorRotation.cpp:41-73). One rotor of unequal inertias turns against the ground about an oblique marker axis away
# from its center of mass, under gravity and an off-center ChForce that follows the body.
# Case 9 hinges a bob to the rotor of a CYLINDRICAL speed motor.
# Linearized implicit Euler, PSOR with 2000 sweeps, tolerance zero and warm start, 16 steps of 1/128 s. The archive is saved
# after step 8 and restarted for steps 9 to 16. C++ does not archive the integrated angle of a speed motor. The restart
# sets its offset to the angle without a residual in the motor row.
# The optional directory supplies archive-spindle-resume-*.json written by the port in place of the C++ ones.
# Headerless cpp.csv: case, restart, step, time, first and last moving body (position[3], rotation[wxyz], velocity[3], world
# angular velocity[3]), GetMotorTorque, GetMotorAngle, GetMotorAngleDt, GetReaction2 force[3] and torque[3].
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
if [[ -d ${3:-} && $3 -ef $out ]]; then
    echo "The generated and rewritten JSON directories must differ" >&2
    exit 1
fi
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
yaml=${YAML_CPP_INCLUDE_DIR:-$root/src/chrono_thirdparty/yaml-cpp/include}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/archive-spindle.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChForce.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
constexpr double dt = 1. / 128.;

void save(ChSystemNSC& sys, const std::string& path) {
    std::ofstream file(path);
    {
        ChArchiveOutJSON archive(file);
        archive << CHNVP(sys);
    }
    file.close();
    if (!file)
        throw std::runtime_error("failed export");
}

void replay(int id, const std::string& path, const std::string& save_at) {
    const bool restart = save_at.empty();
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    std::ifstream file(path);
    if (!file)
        throw std::runtime_error("missing input " + path);
    ChArchiveInJSON archive(file);
    archive >> CHNVP(sys);
    std::shared_ptr<ChLinkMotorRotation> motor;
    for (const auto& link : sys.GetLinks())
        if (auto m = std::dynamic_pointer_cast<ChLinkMotorRotation>(link))
            motor = m;
    if (!motor || sys.GetChTime() != (restart ? 8 * dt : 0.))
        throw std::runtime_error("motor or clock not restored");
    auto speed = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(motor);
    if (restart && speed) {
        const auto q1 = motor->GetBody1()->GetRot() * motor->GetFrame1Rel().GetRot();
        const auto q2 = motor->GetBody2()->GetRot() * motor->GetFrame2Rel().GetRot();
        const double angle = motor->GetMotorAngle();
        const auto r = q2.GetConjugate() * q1 * QuatFromAngleZ(-angle);
        speed->SetAngleOffset(angle + 2 * std::atan2(r.e3(), r.e0()));
    }
    auto field = [](double x) {
        if (!std::isfinite(x))
            throw std::runtime_error("nonfinite trajectory");
        std::cout << ',' << x;
    };
    auto vec = [&](const ChVector3d& v) { field(v.x()); field(v.y()); field(v.z()); };
    for (int step = restart ? 9 : 1; step <= 16; ++step) {
        if (!sys.DoStepDynamics(dt))
            throw std::runtime_error("integration failed");
        if (!restart && step == 8)
            save(sys, save_at);
        std::cout << id << ',' << restart << ',' << step;
        field(sys.GetChTime());
        for (auto body : {sys.GetBodies().at(1), sys.GetBodies().back()}) {
            vec(body->GetPos());
            const auto q = body->GetRot();
            field(q.e0()); field(q.e1()); field(q.e2()); field(q.e3());
            vec(body->GetPosDt());
            vec(body->GetAngVelParent());
        }
        field(motor->GetMotorTorque());
        field(motor->GetMotorAngle());
        field(motor->GetMotorAngleDt());
        const auto wrench = motor->GetReaction2();
        vec(wrench.force);
        vec(wrench.torque);
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    using S = ChLinkMotorRotation::SpindleConstraint;
    std::cout << std::setprecision(17);
    const auto axes = QuatFromAngleY(.45) * QuatFromAngleX(-.31);
    for (int id = 0; id < 10; ++id) {
        ChSystemNSC sys;
        sys.SetGravityY();
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        sys.SetSolverType(ChSolver::Type::PSOR);
        sys.GetSolver()->AsIterative()->SetMaxIterations(2000);
        sys.GetSolver()->AsIterative()->SetTolerance(0);
        sys.GetSolver()->AsIterative()->EnableWarmStart(true);
        auto ground = std::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        auto rotor = std::make_shared<ChBody>();
        rotor->SetPos({.25, 0., 0.});
        rotor->SetRot(QuatFromAngleY(-.37));
        rotor->SetMass(4.);
        rotor->SetInertiaXX({1.5, 1.75, 1.25});
        sys.AddBody(rotor);
        auto load = std::make_shared<ChForce>();
        rotor->AddForce(load);
        load->SetFrame(ChForce::BODY);
        load->SetAlignment(ChForce::BODY_DIR);
        load->SetApplicationPointRel({.125, .5, .0625});
        load->SetDirRel({.6, 0., .8});
        load->SetForceMagnitude(48.);
        const int kind = id == 9 ? 0 : id / 3;
        const S spindle = id == 9 ? S::CYLINDRICAL : std::array<S, 3>{S::CYLINDRICAL, S::OLDHAM, S::FREE}[id % 3];
        std::shared_ptr<ChLinkMotorRotation> motor;
        if (kind == 0) {
            auto m = std::make_shared<ChLinkMotorRotationSpeed>();
            m->SetSpeedFunction(std::make_shared<ChFunctionRamp>(.5, 24.));
            motor = m;
        } else if (kind == 1) {
            auto m = std::make_shared<ChLinkMotorRotationAngle>();
            m->SetAngleFunction(std::make_shared<ChFunctionRamp>(-.125, 2.5));
            m->SetAngleOffset(.125);
            motor = m;
        } else {
            auto m = std::make_shared<ChLinkMotorRotationTorque>();
            m->SetTorqueFunction(std::make_shared<ChFunctionRamp>(24., -64.));
            motor = m;
        }
        motor->SetSpindleConstraint(spindle);
        // The torque motors turn the ground, so that both marker orders occur.
        const ChFramed frame({.125, .0625, 0.}, axes);
        if (kind == 2)
            motor->Initialize(ground, rotor, frame);
        else
            motor->Initialize(rotor, ground, frame);
        sys.AddLink(motor);
        if (id == 9) {
            auto bob = std::make_shared<ChBody>();
            bob->SetPos({.875, 0., 0.});
            bob->SetRot(QuatFromAngleX(.27));
            bob->SetInertiaXX({.35, .45, .4});
            sys.AddBody(bob);
            auto hinge = std::make_shared<ChLinkMateGeneric>(true, true, true, true, true, false);
            hinge->Initialize(bob, rotor, ChFramed({.5, 0., 0.}, axes));
            sys.AddLink(hinge);
        }
        const auto suffix = std::to_string(id) + ".json";
        const auto initial = argv[1] + ("/archive-spindle-" + suffix);
        const auto checkpoint = "/archive-spindle-resume-" + suffix;
        save(sys, initial);
        replay(id, initial, argv[1] + checkpoint);
        replay(id, (argc == 3 ? argv[2] : argv[1]) + checkpoint, "");
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$yaml" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "${@:3}" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//' "$out"/archive-spindle-{,resume-}{0..9}.json
