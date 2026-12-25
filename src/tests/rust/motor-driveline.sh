#!/usr/bin/env bash
# Usage: bash motor-driveline.sh BUILD OUT
# ChLinkMotorRotationDriveline and ChLinkMotorLinearDriveline between two bodies, with an outer
# shaft that drives them through a planetary (no phase recovery) and constant loads. Every row is
# bilateral, and ChSolverSparseQR solves the full system. Three scenes per motor:
#  0: fixed second body, default holding rows (revolute, prismatic). The rotor makes 1.7 turns
#  1: two free bodies that spin, with a start error of the motor angle or position and tilted frames
#  2: two free bodies with fewer rows (Oldham spindle, spherical guide)
# Headerless motor-rotation-driveline.csv and motor-linear-driveline.csv: scene, step, time, then for
# body 1 and body 2: position[3], rotation[wxyz], velocity[3], world angular velocity[3]; then the
# position of each inner shaft and of the outer shaft; their speeds in the same order; then the
# reactions of the inner shafts as the C++ getters give them. Rotation motor: shaft 1, shaft 2.
# Linear motor: linear shaft 1, linear shaft 2, rotational shaft 2.
# Headerless motor-driveline-queries.csv: motor (0 rotation, 1 linear), hold (the index of
# SpindleConstraint or GuideConstraint), GetNumCoordsPosLevel, GetNumConstraints,
# GetNumConstraintsBilateral, then GetInnerShaft2RotDirection (zeros for the rotation motor), for a
# motor initialized between two free bodies.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/motor-driveline.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChLinkMotorLinearDriveline.h"
#include "chrono/physics/ChLinkMotorRotationDriveline.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include <fstream>
#include <iomanip>
#include <iostream>

using namespace chrono;
using V = ChVector3d;

static const double dt = 5e-4;

struct Scene {
    int id, steps;
    bool fixed_second;
    V x1, x2;                 // centers
    ChQuaterniond q1, q2;     // body rotations
    ChFramed f1, f2;          // world frames of the motor
    V v1, w1, v2, w2;
};

struct World {
    ChSystemNSC sys;
    std::shared_ptr<ChBody> body[2];
    std::vector<std::shared_ptr<ChShaft>> shafts;
    std::ofstream& out;

    World(const Scene& s, std::ofstream& file) : out(file) {
        sys.SetGravitationalAcceleration(V(0, 0, -9.80665));
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        sys.SetSolver(chrono_types::make_shared<ChSolverSparseQR>());
        const V inertia[2] = {V(.05, .06, .1), V(.2, .15, .12)};
        for (int i = 0; i < 2; i++) {
            body[i] = chrono_types::make_shared<ChBody>();
            body[i]->SetMass(i ? 5 : 2);
            body[i]->SetInertiaXX(inertia[i]);
            body[i]->SetPos(i ? s.x2 : s.x1);
            body[i]->SetRot(i ? s.q2 : s.q1);
            sys.AddBody(body[i]);
        }
        body[1]->SetFixed(s.fixed_second);
        body[0]->SetPosDt(s.v1);
        body[0]->SetAngVelParent(s.w1);
        if (!s.fixed_second) {
            body[1]->SetPosDt(s.v2);
            body[1]->SetAngVelParent(s.w2);
        }
    }

    // The outer shaft (inertia 0.02) turns with r1 v(carrier) + r2 v(outer) + r3 v(driven) = 0.
    void drive(std::shared_ptr<ChShaft> carrier, std::shared_ptr<ChShaft> driven, V ratios, double load) {
        auto outer = chrono_types::make_shared<ChShaft>();
        outer->SetInertia(0.02);
        outer->SetAppliedLoad(load);
        sys.AddShaft(outer);
        auto gear = chrono_types::make_shared<ChShaftsPlanetary>();
        gear->Initialize(carrier, outer, driven);
        gear->SetTransmissionRatios(ratios.x(), ratios.y(), ratios.z());
        gear->AvoidPhaseDrift(false);
        sys.Add(gear);
        shafts.push_back(outer);
    }

    void run(const Scene& s, const std::function<std::vector<double>()>& reactions) {
        for (int step = 1; step <= s.steps; step++) {
            if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
            if (step != 1 && step % 10 != 0) continue;
            out << s.id << ',' << step << ',' << sys.GetChTime();
            for (auto& b : body) {
                auto q = b->GetRot();
                for (double v : {b->GetPos().x(), b->GetPos().y(), b->GetPos().z(), q.e0(), q.e1(), q.e2(), q.e3(),
                                 b->GetPosDt().x(), b->GetPosDt().y(), b->GetPosDt().z(), b->GetAngVelParent().x(),
                                 b->GetAngVelParent().y(), b->GetAngVelParent().z()})
                    out << ',' << v;
            }
            for (auto& shaft : shafts) out << ',' << shaft->GetPos();
            for (auto& shaft : shafts) out << ',' << shaft->GetPosDt();
            for (double v : reactions()) out << ',' << v;
            out << '\n';
        }
    }
};

static std::vector<Scene> scenes() {
    const auto tilt = QuatFromAngleAxis(0.5, V(1, 2, 0).GetNormalized());
    const V hub(0.1, 0.2, 0.3), pin(-0.2, 0.1, 0.6);
    const auto off = QuatFromAngleX(0.02) * QuatFromAngleZ(0.3);
    return {{0, 1200, true, hub + V(0.05, 0.02, 0.04), V(0, 0, 0), QuatFromAngleX(0.2), QUNIT, ChFramed(hub, tilt),
             ChFramed(hub, tilt), VNULL, VNULL, VNULL, VNULL},
            {1, 600, false, pin + V(0.03, -0.04, 0.05), pin - V(0.1, 0.05, 0.2), QuatFromAngleY(0.3),
             QuatFromAngleAxis(-0.4, V(1, 1, 0).GetNormalized()), ChFramed(pin + tilt.Rotate(V(0, 0, 0.02)), tilt * off),
             ChFramed(pin, tilt), V(0.1, 0, 0), V(0.5, 0, 1), V(0, 0.1, 0), V(0, 0.8, 0.3)},
            {2, 600, false, pin + V(0.03, -0.04, 0.05), pin - V(0.1, 0.05, 0.2), QUNIT, QuatFromAngleX(0.3),
             ChFramed(pin + V(0.01, 0, 0), tilt * off), ChFramed(pin, tilt), V(0.1, 0, 0), V(0.2, 0, 0.4), V(0, 0.1, 0),
             V(0, 0.3, 0.3)}};
}

int main(int, char** argv) {
    std::ofstream rotation(std::string(argv[1]) + "/motor-rotation-driveline.csv");
    std::ofstream linear(std::string(argv[1]) + "/motor-linear-driveline.csv");
    std::ofstream queries(std::string(argv[1]) + "/motor-driveline-queries.csv");
    rotation << std::setprecision(17);
    linear << std::setprecision(17);
    queries << std::setprecision(17);
    using Spindle = ChLinkMotorRotation::SpindleConstraint;
    using Guide = ChLinkMotorLinear::GuideConstraint;
    for (int hold = 0; hold < 4; hold++) {
        World w(scenes()[1], queries);
        auto motor = chrono_types::make_shared<ChLinkMotorRotationDriveline>();
        motor->SetSpindleConstraint(
            std::vector<Spindle>{Spindle::FREE, Spindle::REVOLUTE, Spindle::CYLINDRICAL, Spindle::OLDHAM}[hold]);
        motor->Initialize(w.body[0], w.body[1], ChFramed(V(0.1, 0.2, 0.3)));
        w.sys.AddLink(motor);
        ChPhysicsItem& item = *motor;  // the overrides are private, the base functions public
        queries << 0 << ',' << hold << ',' << item.GetNumCoordsPosLevel() << ',' << item.GetNumConstraints() << ','
                << item.GetNumConstraintsBilateral() << ",0,0,0\n";
    }
    for (int hold = 0; hold < 3; hold++) {
        World w(scenes()[1], queries);
        auto motor = chrono_types::make_shared<ChLinkMotorLinearDriveline>();
        motor->SetGuideConstraint(std::vector<Guide>{Guide::FREE, Guide::PRISMATIC, Guide::SPHERICAL}[hold]);
        const V dirs[3] = {VECT_Z, V(0, 2, 0), V(0.3, -0.4, 1.2)};
        if (hold) motor->SetInnerShaft2RotDirection(dirs[hold]);
        motor->Initialize(w.body[0], w.body[1], ChFramed(V(0.1, 0.2, 0.3)));
        w.sys.AddLink(motor);
        auto d = motor->GetInnerShaft2RotDirection();
        ChPhysicsItem& item = *motor;
        queries << 1 << ',' << hold << ',' << item.GetNumCoordsPosLevel() << ',' << item.GetNumConstraints() << ','
                << item.GetNumConstraintsBilateral() << ',' << d.x() << ',' << d.y() << ',' << d.z() << '\n';
    }
    for (const auto& s : scenes()) {
        World w(s, rotation);
        auto motor = chrono_types::make_shared<ChLinkMotorRotationDriveline>();
        if (s.id == 2) motor->SetSpindleConstraint(ChLinkMotorRotation::SpindleConstraint::OLDHAM);
        motor->Initialize(w.body[0], w.body[1], false, s.f1, s.f2);
        w.sys.AddLink(motor);
        w.shafts = {motor->GetInnerShaft1(), motor->GetInnerShaft2()};
        motor->GetInnerShaft1()->SetInertia(0.3);
        motor->GetInnerShaft2()->SetInertia(0.4);
        // A reduction of 10 in the housing of body 2.
        w.drive(motor->GetInnerShaft2(), motor->GetInnerShaft1(), V(-0.9, -0.1, 1), s.id ? 3 : 14);
        w.run(s, [&] { return std::vector<double>{motor->GetInnerTorque1(), motor->GetInnerTorque2()}; });
    }
    for (const auto& s : scenes()) {
        World w(s, linear);
        auto motor = chrono_types::make_shared<ChLinkMotorLinearDriveline>();
        if (s.id == 2) motor->SetGuideConstraint(ChLinkMotorLinear::GuideConstraint::SPHERICAL);
        motor->SetInnerShaft2RotDirection(VECT_X);
        motor->Initialize(w.body[0], w.body[1], false, s.f1, s.f2);
        w.sys.AddLink(motor);
        w.shafts = {motor->GetInnerShaft1Lin(), motor->GetInnerShaft2Lin(), motor->GetInnerShaft2Rot()};
        motor->GetInnerShaft1Lin()->SetInertia(0.5);
        motor->GetInnerShaft2Lin()->SetInertia(0.7);
        motor->GetInnerShaft2Rot()->SetInertia(0.3);
        // A rack and pinion of radius 0.05 m on body 2. The housing takes the opposite load.
        w.drive(motor->GetInnerShaft2Lin(), motor->GetInnerShaft1Lin(), V(-1, -0.05, 1), 1.5);
        motor->GetInnerShaft2Rot()->SetAppliedLoad(-1.5);
        w.run(s, [&] {
            return std::vector<double>{motor->GetInnerForce1(), motor->GetInnerForce2(), motor->GetInnerTorque2()};
        });
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(cygpath -m "$out" 2>/dev/null || echo "$out")"
