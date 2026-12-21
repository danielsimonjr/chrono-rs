#!/usr/bin/env bash
# bash archive-hinge.sh [--tilted|--loads|--spring|--torque|--tsda] BUILD OUT [REWRITTEN_CHECKPOINT_DIR]
# Passive XYZ + RX + RY ChLinkMateGeneric with both link orientations.
# 0 pendulum, 1 driven carrier, 2 driven carrier with passive link added first.
# --tilted uses a common oblique marker axis, unequal principal inertias and
# different body orientations. It appends each reported body's local gyro XYZ.
# --loads adds ChForce to the tilted setup and appends world force and
# body-local torque about the bob's center, without weight.
# --spring adds one nonstiff ChLinkRSDA to --loads with spring angle,
# deformation, relative speed and torque on the second body.
# --tsda adds an off-center nonstiff ChLinkTSDA to --spring, appending
# length, deformation, length rate, signed force and both world endpoints.
# --torque drives the former passive hinge with ChLinkMotorRotationTorque.
# It appends GetMotorTorque (at the outgoing time), angle and angular speed.
# Rows: case, restart flag, step, time, two bodies (pos, WXYZ, v, world spin),
# driver torque (zero in case 0), GetReaction2 force and torque in marker 2.
set -euo pipefail
mode=hinge
if [[ ${1:-} == --tilted || ${1:-} == --loads || ${1:-} == --spring || ${1:-} == --torque || ${1:-} == --tsda ]]; then
    mode=${1#--}
    shift
fi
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
tmp=$(mktemp -d "${TMPDIR:-/tmp}/core-archive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkMotorRotationSpeed.h"
#include "chrono/physics/ChLinkMotorRotationTorque.h"
#include "chrono/serialization/ChArchiveJSON.h"
#include "chrono/physics/ChLinkMate.h"
#include "chrono/functions/ChFunctionRamp.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChForce.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace chrono;
constexpr double dt = 1. / 128.;


void load(ChSystemNSC& sys, const std::string& path) {
    sys.SetNumThreads(1);
    std::ifstream file(path);
    if (!file) throw std::runtime_error("missing input " + path);
    ChArchiveInJSON archive(file);
    archive >> CHNVP(sys);
}

void save(ChSystemNSC& sys, const std::string& path) {
    std::ofstream file(path);
    {
        ChArchiveOutJSON archive(file);
        archive << CHNVP(sys);
    }
    file.close();
    if (!file) throw std::runtime_error("failed export");
}

void replay(int id, const std::string& path, const std::string& save_at, bool restart, bool rewritten, bool tilted) {
    ChSystemNSC sys;
    load(sys, path);
    std::shared_ptr<ChLinkMateGeneric> hinge;
    std::shared_ptr<ChLinkMotorRotationSpeed> motor;
    std::shared_ptr<ChLinkRSDA> spring;
    std::shared_ptr<ChLinkTSDA> tsda;
    for (const auto& link : sys.GetLinks()) {
        if (auto m = std::dynamic_pointer_cast<ChLinkMotorRotationSpeed>(link)) motor = m;
        else if (auto h = std::dynamic_pointer_cast<ChLinkMateGeneric>(link)) hinge = h;
        else if (auto r = std::dynamic_pointer_cast<ChLinkRSDA>(link)) spring = r;
        else if (auto t = std::dynamic_pointer_cast<ChLinkTSDA>(link)) tsda = t;
    }
    if (!hinge || hinge->GetNumConstraints() != 5 || sys.GetChTime() != (restart ? 4 * dt : 0.))
        throw std::runtime_error("hinge or clock not restored");
    if (id != 0) {
        if (!motor) throw std::runtime_error("missing motor");
        if (restart && !rewritten) motor->SetAngleOffset(motor->GetMotorAngle());
        if (motor->GetAngleOffset() != motor->GetMotorAngle()) throw std::runtime_error("wrong angle offset");
    }
    auto field = [](double x) {
        if (!std::isfinite(x)) throw std::runtime_error("nonfinite trajectory");
        std::cout << ',' << x;
    };
    auto vec = [&](const ChVector3d& v) { field(v.x()); field(v.y()); field(v.z()); };
    for (int step = restart ? 5 : 1; step <= 8; ++step) {
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        if (!restart && step == 4) save(sys, save_at);
        std::cout << id << ',' << restart << ',' << step;
        field(sys.GetChTime());
        for (int i=0; i<2; ++i) {
            auto body = sys.GetBodies().at(i + (motor ? 1 : 0));
            vec(body->GetPos());
            auto q = body->GetRot();
            field(q.e0()); field(q.e1()); field(q.e2()); field(q.e3());
            vec(body->GetPosDt());
            vec(body->GetAngVelParent());
        }
        field(motor ? motor->GetMotorTorque() : 0.);
        auto wrench = hinge->GetReaction2();
        vec(wrench.force);
        vec(wrench.torque);
        if (tilted) {
            for (int i=0; i<2; ++i) {
                auto body = sys.GetBodies().at(i + (motor ? 1 : 0));
                const auto w = body->GetAngVelLocal();
                vec(Vcross(w, body->GetInertia() * w));
            }
        }
        if (!sys.GetBodies().back()->GetForces().empty()) {
            ChVector3d force, torque;
            for (const auto& load : sys.GetBodies().back()->GetForces()) {
                ChVector3d f, t;
                load->GetBodyForceTorque(f,t);
                force += f;
                torque += t;
            }
            vec(force);
            vec(torque);
        }
        if (spring) {
            field(spring->GetAngle());
            field(spring->GetDeformation());
            field(spring->GetVelocity());
            field(spring->GetTorque());
        }
        if (tsda) {
            field(tsda->GetLength());
            field(tsda->GetDeformation());
            field(tsda->GetVelocity());
            field(tsda->GetForce());
            vec(tsda->GetPoint1Abs());
            vec(tsda->GetPoint2Abs());
        }
        if (auto torque = std::dynamic_pointer_cast<ChLinkMotorRotationTorque>(hinge)) {
            field(torque->GetMotorTorque());
            field(torque->GetMotorAngle());
            field(torque->GetMotorAngleDt());
        }
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    const std::string mode = argv[2];
    const bool tilted = mode != "hinge";
    const auto axes = tilted ? QuatFromAngleY(.45) * QuatFromAngleX(-.31) : QUNIT;
    for (int id = 0; id < 3; ++id) {
        ChSystemNSC sys;
        sys.SetGravityY();
        auto ground = std::make_shared<ChBody>();
        ground->SetFixed(true);
        sys.AddBody(ground);
        auto carrier = ground;
        auto motor = std::make_shared<ChLinkMotorRotationSpeed>();
        if (id) {
            carrier = std::make_shared<ChBody>();
            carrier->SetPos({tilted && id == 2 ? 0. : .25,0.,0.});
            carrier->SetMass(tilted ? 6. : 4.);
            carrier->SetInertiaXX(ChVector3d(1.));
            if (tilted) {
                carrier->SetRot(QuatFromAngleY(-.37));
                carrier->SetInertiaXX({1.5,1.625,1.375});
            }
            sys.AddBody(carrier);
            motor->Initialize(carrier, ground, ChFrame<>(VNULL, axes));
            motor->SetSpeedFunction(std::make_shared<ChFunctionRamp>(.5, -24.));
        }
        auto bob = std::make_shared<ChBody>();
        const double pivot = id ? .75 : 0.;
        bob->SetPos({pivot + (tilted ? .375 : .5),0.,0.});
        bob->SetMass(1.);
        bob->SetInertiaXX(ChVector3d(.25));
        if (tilted) {
            bob->SetRot(QuatFromAngleX(.27));
            bob->SetInertiaXX({.35,.45,.4});
        }
        sys.AddBody(bob);
        if (mode == "loads" || mode == "tsda" || mode == "spring" || mode == "torque") {
            auto load = std::make_shared<ChForce>();
            bob->AddForce(load);
            load->SetFrame(id == 1 ? ChForce::WORLD : ChForce::BODY);
            load->SetAlignment(id == 2 ? ChForce::BODY_DIR : ChForce::WORLD_DIR);
            load->SetApplicationPointRel({.125,.25,.0625});
            load->SetApplicationPointModulationY(std::make_shared<ChFunctionRamp>(0.,.75));
            load->SetForceModulationZ(std::make_shared<ChFunctionRamp>(.125,-8.));
            load->SetMagnitudeModulation(std::make_shared<ChFunctionRamp>(1.,-24.));
            load->SetDirAbs(VECT_Y);
            load->SetForceMagnitude(12.);
            if (id != 0) {
                auto torque = std::make_shared<ChForce>();
                bob->AddForce(torque);
                torque->SetMode(ChForce::TORQUE);
                torque->SetAlignment(id == 1 ? ChForce::BODY_DIR : ChForce::WORLD_DIR);
                torque->SetDirRel(VECT_Z);
                torque->SetForceMagnitude(-.75);
            }
        }
        std::shared_ptr<ChLinkMateGeneric> hinge;
        if (mode == "torque") {
            auto torque = std::make_shared<ChLinkMotorRotationTorque>();
            torque->SetTorqueFunction(std::make_shared<ChFunctionRamp>(1.5, -64.));
            hinge = torque;
        } else {
            hinge = std::make_shared<ChLinkMateGeneric>(true,true,true,true,true,false);
        }
        hinge->Initialize(id == 2 ? carrier : bob, id == 2 ? bob : carrier, ChFrame<>(ChVector3d(pivot,0.,0.), axes));
        std::shared_ptr<ChLinkRSDA> spring;
        if (mode == "tsda" || mode == "spring" || mode == "torque") {
            spring = std::make_shared<ChLinkRSDA>();
            if (id == 2) spring->Initialize(ground, carrier, ChFrame<>(VNULL, axes));
            else spring->Initialize(id ? bob : carrier, id ? carrier : bob,
                                    ChFrame<>(ChVector3d(pivot,0.,0.), axes));
            spring->SetSpringCoefficient(id == 2 ? .25 : 16.);
            spring->SetDampingCoefficient(.375);
            spring->SetActuatorTorque(.75);
            if (id) spring->SetRestAngle(-.125);
            if (id == 2) spring->SetNumInitRevolutions(-1);
        }
        std::shared_ptr<ChLinkTSDA> tsda;
        if (mode == "tsda") {
            tsda = std::make_shared<ChLinkTSDA>();
            const ChVector3d a(-.125,.25,.125), b(.125,-.25,.0625);
            if (id == 1) tsda->Initialize(bob, carrier, true, b, a);
            else tsda->Initialize(ground, bob, true, a, b);
            tsda->SetSpringCoefficient(24.);
            tsda->SetDampingCoefficient(2.);
            tsda->SetActuatorForce(1.5);
            if (id) tsda->SetRestLength(id == 1 ? 1.5 : 1.25);
        }
        if (tsda && !id) sys.AddLink(tsda);
        if (id == 1) sys.AddLink(motor);
        if (tsda && id == 1) sys.AddLink(tsda);
        if (spring && id == 0) sys.AddLink(spring);
        sys.AddLink(hinge);
        if (spring && id != 0) sys.AddLink(spring);
        if (id == 2) sys.AddLink(motor);
        if (tsda && id == 2) sys.AddLink(tsda);
        const auto suffix = std::to_string(id) + ".json";
        const auto initial = argv[1] + ("/archive-" + mode + "-" + suffix);
        const auto checkpoint = "/archive-" + mode + "-resume-" + suffix;
        save(sys, initial);
        replay(id, initial, argv[1] + checkpoint, false, false, tilted);
        replay(id, (argc == 4 ? argv[3] : argv[1]) + checkpoint, "", true, argc == 4, tilted);
    }
}
CPP
"$compiler" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out" "$mode" "${@:3}" > "$out/cpp.csv"
sed -i 's/[[:space:]]*$//' "$out/archive-$mode-"{,resume-}{0..2}.json
