#!/usr/bin/env bash
# Usage: bash src/tests/rust/parser-fsi-reactions.sh BUILD OUT (shared Chrono_core)
# Independent multibody solve for the TDPF joint and spring cases in parser_fsi_yaml.rs.
# SEA-Stack is not required. parser-fsi-loads.txt freezes the sphere's unshifted
# 6x6 added mass (row major), then 20 world force and torque samples per case
# from FloatingSystem::step on the existing sphere.h5 regular-wave scene.
# parser-fsi-spring-loads.txt holds five samples per case (ten for case 12)
# (same added mass, world force and torque from FloatingSystem::step(h)).
# parser-fsi-dry-loads.txt records 20 fluid force and moment samples per case
# on the ball alone. Dry rows give case, step, then both moving bodies in order
# (ball first), with position, velocity, quaternion and body angular velocity.
# The body-load replay uses the same column order as the dry rows. The
# payload is uncoupled, so applying commands to it leaves the first 20
# free-flight sphere loads unchanged. The two loaded sphere cases use
# only the initial fluid sample, before their different trajectories begin.
# parser-fsi-joint-loads.txt supplies 20 world force and torque samples
# per joint in each body order. Extra lock rows append the sphere pose and
# velocities in dry-row order to the six padded constraint violations.
# Motor rows use the same free-flight fluid input. Cases 0-5 drive a dry payload
# with a ramp, cases 6-11 with a held setpoint. Cases 12-17 drive the wet
# sphere on the first step. Each group contains linear position, speed, force
# followed by rotation angle, speed, torque in that order.
# Each motor row ends with motor position, rate and force or torque.
# Spring rows give case, step, position, velocity, rotation, local angular velocity.
# The inputs contain no joint reactions, velocities or constraint multipliers.
# Rows: case, step, F1, F2, T1, T2 in marker axes and up to six violations.
set -euo pipefail
source "$(dirname "${BASH_SOURCE[0]}")/mbs-yaml-prelude.sh"
mbs_yaml_init "$@"
cat > reference.cpp <<'CPP'
#include <iomanip>
#include <iostream>
#include <string>
#include "chrono/physics/ChBody.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/functions/ChFunctionSetpoint.h"
#include "chrono/physics/ChLinkMotorLinearForce.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkMotorLinearSpeed.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/utils/ChForceFunctors.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChLoadHydrodynamics.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;

int main(int argc, char** argv) {
    const bool applied = argc > 1 && std::string(argv[1]) == "applied";
    const bool driven = argc > 1 && std::string(argv[1]) == "motors";
    const bool dry = driven || applied || (argc > 1 && std::string(argv[1]) == "dry");
    const bool extra = argc > 1 && std::string(argv[1]) == "extra-locks";
    const bool springs = argc > 1 && !dry && !extra;
    ChMatrixDynamic<> am(6, 6);
    for (int i = 0; i < 6; i++)
        for (int j = 0; j < 6; j++)
            std::cin >> am(i, j);
    std::cout << std::setprecision(17);
    for (int test = 0; test < (driven ? 18 : applied ? 10 : dry ? 5 : springs ? 17 : extra ? 10 : 6); test++) {
        ChSystemNSC sys;
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseLU>());
        sys.SetGravitationalAcceleration({0, 0, -9.8});
        auto ball = chrono_types::make_shared<ChBody>();
        auto floor = chrono_types::make_shared<ChBody>();
        floor->SetFixed(!dry);
        floor->SetPos(dry ? ChVector3d(0.3, 0, -0.2) : ChVector3d(0, 0, -5));
        if (dry) {
            floor->SetMass(1.);
            floor->SetInertiaXX({1, 1, 1});
        }
        ball->SetPos({0.05, 0, 0.3});
        ball->SetRot(QuatFromAngleX(CH_PI / 6));
        ball->SetPosDt({0.1, 0, -0.2});
        ball->SetAngVelLocal({0, 0, 1});
        ball->SetMass(3.5);
        ball->SetInertiaXX({0.02, 0.03, 0.04});
        sys.AddBody(ball);
        sys.AddBody(floor);
        auto index = ball->AddAccumulator();
        std::shared_ptr<ChLinkLock> joint;
        std::shared_ptr<ChLinkUniversal> universal;
        std::shared_ptr<ChLinkTSDA> spring;
        std::shared_ptr<ChLoadBodyForce> force;
        std::shared_ptr<ChLoadBodyTorque> torque;
        const ChVector3d push(3, -4, 2), twist(-0.4, 0.25, 0.3);
        const bool controlled = applied && test >= 4;
        const bool local = test % 2 != 0;
        std::shared_ptr<ChLinkMotor> motor;
        std::shared_ptr<ChFunctionSetpoint> command;
        const int kind = test % 6;
        const double amplitude[] = {0.0001, 0.08, 30, 0.001, 1.5, 0.2};
        if (driven) {
            auto support = chrono_types::make_shared<ChBody>();
            support->SetFixed(true);
            support->SetPos({0, 0, -5});
            sys.AddBody(support);
            auto driven_body = test < 12 ? floor : ball;

            switch (kind) {
                case 0: motor = chrono_types::make_shared<ChLinkMotorLinearPosition>(); break;
                case 1: motor = chrono_types::make_shared<ChLinkMotorLinearSpeed>(); break;
                case 2: motor = chrono_types::make_shared<ChLinkMotorLinearForce>(); break;
                case 3: motor = chrono_types::make_shared<ChLinkMotorRotationAngle>(); break;
                case 4: motor = chrono_types::make_shared<ChLinkMotorRotationSpeed>(); break;
                case 5: motor = chrono_types::make_shared<ChLinkMotorRotationTorque>(); break;
            }
            if (kind < 3)
                std::static_pointer_cast<ChLinkMotorLinear>(motor)->SetGuideConstraint(
                    ChLinkMotorLinear::GuideConstraint::PRISMATIC);
            else
                std::static_pointer_cast<ChLinkMotorRotation>(motor)->SetSpindleConstraint(
                    ChLinkMotorRotation::SpindleConstraint::REVOLUTE);
            if (test >= 6 && test < 12) {
                command = chrono_types::make_shared<ChFunctionSetpoint>();
                motor->SetMotorFunction(command);
            } else {
                motor->SetMotorFunction(chrono_types::make_shared<ChFunctionRamp>(
                    kind % 3 == 0 ? 0 : amplitude[kind], amplitude[kind] * 10));
            }
            ChMatrix33d rot;
            rot.SetFromAxisX(VECT_Z);
            motor->Initialize(driven_body, support,
                              ChFramed(driven_body->GetPos(), rot.GetQuaternion() * QuatFromAngleY(CH_PI_2)));
            sys.AddLink(motor);
        } else if (applied) {
            auto container = chrono_types::make_shared<ChLoadContainer>();
            auto body = test < 8 ? floor : ball;
            auto ramp = chrono_types::make_shared<ChFunctionRamp>(0.75, -12.5);
            if (test < 2 || test == 3 || (controlled && test % 2 == 0)) {
                force = chrono_types::make_shared<ChLoadBodyForce>(
                    body, controlled ? VNULL : push, local, ChVector3d(0.2, 0.05, 0.1), !local);
                if (!controlled)
                    force->SetModulationFunction(ramp);
                container->Add(force);
            }
            if (test == 2 || test == 3 || (controlled && test % 2 == 1)) {
                torque = chrono_types::make_shared<ChLoadBodyTorque>(body, controlled ? VNULL : twist, local);
                if (!controlled)
                    torque->SetModulationFunction(ramp);
                container->Add(torque);
            }
            sys.Add(container);
        } else if (dry) {
            // The payload has mass and inertia but no hydrodynamic block or force.
            if (test == 1)
                joint = chrono_types::make_shared<ChLinkLockLock>();
            if (test == 2)
                joint = chrono_types::make_shared<ChLinkLockPrismatic>();
            if (test == 3)
                joint = chrono_types::make_shared<ChLinkLockRevolute>();
            if (joint) {
                joint->Initialize(test == 3 ? floor : ball, test == 3 ? ball : floor, ChFramed({0.1, 0, 0.3}, QUNIT));
                sys.AddLink(joint);
            }
            if (test == 4) {
                spring = chrono_types::make_shared<ChLinkTSDA>();
                spring->Initialize(ball, floor, false, {0.05, 0.1, 0.3}, {0.3, 0.1, -0.2});
                spring->SetRestLength(0.4);
                spring->SetSpringCoefficient(900);
                spring->SetDampingCoefficient(12);
                sys.AddLink(spring);
            }
        } else if (springs) {
            spring = chrono_types::make_shared<ChLinkTSDA>();
            spring->Initialize(ball, floor, false, {0.05, 0.1, 0.3}, {0.3, 0.1, -0.2});
            if (test < 8) {
                spring->SetRestLength(test % 2 ? 0.65 : 0.4);
                std::shared_ptr<utils::SpringForce> law;
                if (test % 2)
                    law = chrono_types::make_shared<utils::LinearSpringForce>(900, test % 4 == 3 ? -15 : 0);
                else
                    law = chrono_types::make_shared<utils::LinearSpringDamperForce>(900, 40, test % 4 == 2 ? 25 : 0);
                switch (test) {
                    case 4: law->enable_stops(0.56, 0.9); break;    // bump
                    case 5: law->enable_stops(0.1, 0.558); break;   // rebound
                    case 6: law->enable_stops(0.1, 0.9); break;     // free
                    case 7: law->enable_stops(0.5585, 0.9); break;  // enters bump on step 3
                }
                spring->RegisterForceFunctor(law);
            } else if (test >= 13) {
                // ChParserMbsYAML::ReadTSDAFunctor leaves free_length at zero for maps.
                spring->SetRestLength(0);
                auto law = chrono_types::make_shared<utils::MapSpringDamperForce>(7);
                if (test == 14) {
                    // Beyond the highest deformation and below the lowest velocity.
                    law->set_deformations({0.25, 0.5});
                    law->add_pointC(0, {-30, 15});
                    law->add_pointC(0.5, {-10, 70});
                } else {
                    law->set_deformations({0.4, 0.55, 0.7});
                    law->add_pointC(-1, {-70, -20, 10});
                    law->add_pointC(0, {-30, 0, 40});
                    law->add_pointC(1, {-10, 20, 80});
                }
                if (test == 15)
                    law->enable_stops(0.56, 0.9);
                if (test == 16)
                    law->enable_stops(0.1, 0.558);
                spring->RegisterForceFunctor(law);
            } else {
                auto stiffness = [](auto law) {
                    law->add_pointK(-0.2, -250);
                    law->add_pointK(-0.05, -35);
                    law->add_pointK(0, 0);
                    law->add_pointK(0.08, 60);
                    law->add_pointK(0.2, 280);
                };
                auto damping = [](auto law) {
                    law->add_pointC(-0.4, -40);
                    law->add_pointC(-0.1, -6);
                    law->add_pointC(0, 0);
                    law->add_pointC(0.1, 4);
                    law->add_pointC(0.4, 27);
                };
                spring->SetRestLength(0);
                if (test == 8) {
                    spring->SetRestLength(0.65);
                    auto law = chrono_types::make_shared<utils::NonlinearSpringForce>(12);
                    stiffness(law);
                    spring->RegisterForceFunctor(law);
                } else if (test == 9) {
                    auto law = chrono_types::make_shared<utils::NonlinearDamperForce>();
                    damping(law);
                    spring->RegisterForceFunctor(law);
                } else if (test == 10) {
                    spring->RegisterForceFunctor(chrono_types::make_shared<utils::DegressiveDamperForce>(80, 2, 4));
                } else {
                    spring->SetRestLength(0.43);
                    auto law = chrono_types::make_shared<utils::NonlinearSpringDamperForce>(-8);
                    stiffness(law);
                    damping(law);
                    law->enable_stops(0.5585, 0.9);
                    spring->RegisterForceFunctor(law);
                    auto other = chrono_types::make_shared<ChLinkTSDA>();
                    other->Initialize(floor, ball, false, {0.3, 0.1, 0.8}, {0.05, 0.1, 0.3});
                    other->SetRestLength(0);
                    other->RegisterForceFunctor(chrono_types::make_shared<utils::DegressiveDamperForce>(80, 2, 4));
                    sys.AddLink(other);
                }
            }
            sys.AddLink(spring);
        } else if (extra && test % 5 == 4) {
            universal = chrono_types::make_shared<ChLinkUniversal>();
            universal->Initialize(test < 5 ? ball : floor, test < 5 ? floor : ball, ChFramed({0.1, 0, 0.3}, QUNIT));
            sys.AddLink(universal);
        } else if (extra) {
            switch (test % 5) {
                case 0: joint = chrono_types::make_shared<ChLinkLockSpherical>(); break;
                case 1: joint = chrono_types::make_shared<ChLinkLockCylindrical>(); break;
                case 2: joint = chrono_types::make_shared<ChLinkLockPointLine>(); break;
                case 3: joint = chrono_types::make_shared<ChLinkLockPointPlane>(); break;
            }
            joint->Initialize(test < 5 ? ball : floor, test < 5 ? floor : ball, ChFramed({0.1, 0, 0.3}, QUNIT));
            sys.AddLink(joint);
        } else {
            switch (test % 3) {
                case 0: joint = chrono_types::make_shared<ChLinkLockLock>(); break;
                case 1: joint = chrono_types::make_shared<ChLinkLockRevolute>(); break;
                case 2: joint = chrono_types::make_shared<ChLinkLockPrismatic>(); break;
            }
            joint->Initialize(test < 3 ? ball : floor, test < 3 ? floor : ball, ChFramed({0.1, 0, 0.3}, QUNIT));
            sys.AddLink(joint);
        }
        using Load = ChLoadHydrodynamics;
        std::vector<ChMatrixDynamic<>> blocks{am};
        auto shift = Load::ComputeShiftTransformation(*ball, {0, 0, 0.25}, Load::AddedMassFrame::INERTIAL);
        Load::ShiftBlocks(blocks, {shift});
        sys.Add(chrono_types::make_shared<Load>(ChBodyAddedMassBlocks{{ball, blocks[0]}}));
        // Compare the same two links at 1 ms and 0.5 ms through 5 ms.
        double h = springs && test == 12 ? 0.0005 : springs && test == 11 ? 0.001 : 0.002;
        int steps = (driven && test >= 12) || (applied && test >= 8) ? 1 : !springs ? 20 : test == 12 ? 10 : 5;
        for (int step = 1; step <= steps; step++) {
            ChVector3d f, t;
            if (!(std::cin >> f.x() >> f.y() >> f.z() >> t.x() >> t.y() >> t.z()))
                return 1;
            ball->EmptyAccumulator(index);
            ball->AccumulateForce(index, f, ball->GetPos(), false);
            ball->AccumulateTorque(index, t, false);
            if (!dry && spring && test >= 4 && test < 8) {
                auto a = ball->TransformPointLocalToParent(spring->GetPoint1Rel());
                auto b = floor->TransformPointLocalToParent(spring->GetPoint2Rel());
                double length = (a - b).Length();
                if ((test == 4 && step == 1 && length >= 0.56) ||
                    (test == 5 && step == 1 && length <= 0.558) ||
                    (test == 6 && (length < 0.1 || length > 0.9)) ||
                    (test == 7 && step <= 3 && (length < 0.5585) != (step == 3)))
                    return 2;
            }
            if (controlled) {
                // Keep the command through step 8, reverse it, then release it.
                if (step == 1 || step == 4 || step == 9 || step == 14) {
                    const double scale = step == 1 ? 0.5 : step == 4 ? 1 : step == 9 ? -0.75 : 0;
                    if (force)
                        force->SetForce(push * scale, local);
                    if (torque)
                        torque->SetTorque(twist * scale, local);
                }
                // Cases 6 and 7 keep the previously assembled load until
                // the integrator's next update, as in the compiled parser.
                if (test != 6 && test != 7)
                    sys.Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
            }
            if (command && (step == 1 || step == 5 || step == 10 || step == 15)) {
                double value = step == 5 ? 1.0 : step == 10 ? -0.5 : 0;
                command->SetSetpoint(amplitude[kind] * value, sys.GetChTime());
                sys.Update(sys.GetChTime(), UpdateFlags::UPDATE_ALL);
            }
            sys.DoStepDynamics(h);
            auto write_body = [](const ChBody& body) {
                auto p = body.GetPos(), v = body.GetPosDt(), w = body.GetAngVelLocal();
                auto q = body.GetRot();
                std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z() << ','
                          << v.x() << ',' << v.y() << ',' << v.z() << ',' << q.e0() << ',' << q.e1() << ','
                          << q.e2() << ',' << q.e3() << ',' << w.x() << ',' << w.y() << ',' << w.z();
            };
            if (springs || dry) {
                std::cout << test << ',' << step;
                write_body(*ball);
                if (dry)
                    write_body(*floor);
                if (driven && kind < 3) {
                    const auto m = std::static_pointer_cast<ChLinkMotorLinear>(motor);
                    std::cout << ',' << m->GetMotorPos() << ',' << m->GetMotorPosDt() << ',' << m->GetMotorForce();
                } else if (driven) {
                    const auto m = std::static_pointer_cast<ChLinkMotorRotation>(motor);
                    std::cout << ',' << m->GetMotorAngle() << ',' << m->GetMotorAngleDt() << ',' << m->GetMotorTorque();
                }
                std::cout << '\n';
                continue;
            }
            const ChLink& link = universal ? static_cast<const ChLink&>(*universal) : *joint;
            auto a = link.GetReaction1(), b = link.GetReaction2();
            std::cout << test << ',' << step;
            for (auto v : {a.force, b.force, a.torque, b.torque})
                std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z();
            auto c = link.GetConstraintViolation();
            for (int i = 0; i < 6; ++i)
                std::cout << ',' << (i < c.size() ? c(i) : 0.);
            if (extra)
                write_body(*ball);
            std::cout << '\n';
        }
    }
}
CPP
compiler=$(sed -n 's/^CMAKE_CXX_COMPILER:[^=]*=//p' "$build/CMakeCache.txt")
eigen=$(sed -n 's/^EIGEN3_INCLUDE_DIR:[^=]*=//p' "$build/CMakeCache.txt")
"${CXX:-$compiler}" -std=c++20 -DNDEBUG -I"$build" -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "${EIGEN3_INCLUDE_DIR:-$eigen}" reference.cpp \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o reference
./reference < "$root/rust/tests/parser-fsi-loads.txt" > "$out/parser-fsi-reactions.csv"
awk -F, 'NF != 20 || /nan|inf/ { exit 1 } END { if (NR != 120) exit 1 }' "$out/parser-fsi-reactions.csv"
{ head -n 1 "$root/rust/tests/parser-fsi-loads.txt"; cat "$root/rust/tests/parser-fsi-spring-loads.txt"; } |
    ./reference springs > "$out/parser-fsi-springs.csv"
awk -F, 'NF != 15 || /nan|inf/ { exit 1 } END { if (NR != 90) exit 1 }' "$out/parser-fsi-springs.csv"
{ head -n 1 "$root/rust/tests/parser-fsi-loads.txt"; cat "$root/rust/tests/parser-fsi-dry-loads.txt"; } |
    ./reference dry > "$out/parser-fsi-dry.csv"
awk -F, 'NF != 28 || /nan|inf/ { exit 1 } END { if (NR != 100) exit 1 }' "$out/parser-fsi-dry.csv"

{
    head -n 1 "$root/rust/tests/parser-fsi-loads.txt"
    for i in {1..8}; do head -n 20 "$root/rust/tests/parser-fsi-dry-loads.txt"; done
    for i in {1..2}; do head -n 1 "$root/rust/tests/parser-fsi-dry-loads.txt"; done
} | ./reference applied > "$out/parser-fsi-body-loads.csv"
awk -F, 'NF != 28 || /nan|inf/ { exit 1 } END { if (NR != 162) exit 1 }' "$out/parser-fsi-body-loads.csv"

{
    head -n 1 "$root/rust/tests/parser-fsi-loads.txt"
    for i in {1..12}; do head -n 20 "$root/rust/tests/parser-fsi-dry-loads.txt"; done
    for i in {1..6}; do head -n 1 "$root/rust/tests/parser-fsi-dry-loads.txt"; done
} | ./reference motors > "$out/parser-fsi-tdpf-motors.csv"
awk -F, 'NF != 31 || /nan|inf/ { exit 1 } END { if (NR != 246) exit 1 }' "$out/parser-fsi-tdpf-motors.csv"

{ head -n 1 "$root/rust/tests/parser-fsi-loads.txt"; cat "$root/rust/tests/parser-fsi-joint-loads.txt"; } |
    ./reference extra-locks > "$out/parser-fsi-joints.csv"
awk -F, 'NF != 33 || /nan|inf/ { exit 1 } END { if (NR != 200) exit 1 }' "$out/parser-fsi-joints.csv"
