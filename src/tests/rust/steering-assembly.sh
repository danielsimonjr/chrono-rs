#!/usr/bin/env bash
# Usage: bash steering-assembly.sh BUILD OUT [FAMILY]   (FAMILY: rack pitman rotary shafts rack-stale shafts-stale;
# shafts-legacy and shafts-legacy-stale reproduce the pre-#648 shaft axis. Default all.)
# Real chrono_vehicle steering subsystems (ChRackPinion, ChPitmanArm, ChRotaryArm read with ReadSteeringJSON, and
# HMMWV_PitmanArmShafts, a ChPitmanArmShafts with a rigid and with a compliant column), mounted on a fixed, tilted
# chassis at a rotated steering frame. Output: OUT/steering-FAMILY.csv. Every row starts with the case index (the position
# in the FILES list below) and a kind:
#  0 case summary: bodies, links, shafts, total mass of the bodies
#  1 body (not fixed, in system order: steering link, then the Pitman arm): mass, COM xyz, quaternion wxyz, Ixx Iyy Izz Ixy Ixz Iyz
#  2 joint: code (0 revolute, 1 spherical, 2 universal, 5 prismatic, 12 revolute-spherical, 13 rotation-angle motor,
#           14 linear actuator, 9 other), frame position xyz, frame z axis xyz
#  Rack families also write steering-<family>-output.csv via ChSystem::WriteOutput:
#  case, step, reaction forces 1 and 2, torques 1 and 2 (all in marker frames), constraint violation.
#  5 sample: step, time, steering input, load (N), steering link (position, quaternion, velocity, angular velocity: 13 values),
#           second body (same 13 values, zero when there is none), n, then n extras: for a shaft column the motor angle,
#           the motor angle rate, four shaft angles (C, C1, A1, A) and four shaft speeds, the constraint violation count and values
# Phases of 40 steps of 1 ms. The steering input is a ramp from 0 to 0.5, a hold at 0.5, a ramp to -1 (full lock) and a ramp back
# to 0. A force of (0.2, 1, 0.4) times the load acts at the link body point (0.05, 0.1, 0.02) in the link frame (chassis
# axes); the loads are 0, 400, -250 and 600 N. The step input is applied at the start of each step: the force and the
# setpoint are both those of the step. ChSystem::Update runs between Synchronize and DoStepDynamics, so the actuators
# load the residual of the new command; the families rack-stale and shafts-stale (output steering-rack-stale.csv and
# steering-shafts-stale.csv) skip that Update, as a vehicle stepped by DoStepDynamics alone does: the rack actuator
# (ChLinkLockLinActuator with the ChFunctionConst of ChRackPinion) loads the residual of the last Update, and the
# ChLoadBodyForce applies the load of the last Update, the one of the previous step. ChShaftsMotorPosition evaluates its
# residual afresh (IntLoadConstraint_C), so the motor of ChPitmanArmShafts behaves as with the Update.
set -euo pipefail
families=${3:-all}
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
data="$root/data/vehicle"
declare -A FILES
FILES[rack]="generic/steering/RackPinion.json hmmwv/steering/HMMWV_RackPinion.json citybus/steering/CityBus_RackPinion.json sedan/steering/Sedan_RackPinion.json audi/json/audi_RackPinion.json gator/json/Gator_RackPinion.json VW_microbus/json/van_RackPinion.json"
FILES[pitman]="generic/steering/PitmanArm.json hmmwv/steering/HMMWV_PitmanArm.json Nissan_Patrol/json/suv_PitmanArm.json Polaris/Polaris_PitmanArm.json fmi/wheeled_vehicle/PitmanArm.json"
FILES[rotary]="MAN/steering/MAN_10t_RotaryArm2.json MAN/steering/MAN_5t_RotaryArm.json citybus/steering/CityBus_RotaryArm.json duro/steering/duro_steering.json gclass/steering/G500_RotaryArm.json mtv/steering/FMTV_RotaryArm.json uaz/steering/UAZ469_RotaryArm.json uaz/steering/UAZBUS_RotaryArm.json"
# "model:NAME" is a concrete class of chrono_models (the shaft steering has no JSON template in Chrono).
FILES[shafts]="model:hmmwv-rigid model:hmmwv-compliant"
FILES[rack-stale]=${FILES[rack]}
FILES[shafts-legacy]=${FILES[shafts]}
FILES[shafts-legacy-stale]=${FILES[shafts]}
FILES[shafts-stale]=${FILES[shafts]}
[[ $families == all ]] && families="${!FILES[*]}"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/steering-assembly.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include "chrono/input_output/ChOutputASCII.h"
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <vector>
#include "pitman-column.h"
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkMotorRotationAngle.h"
#include "chrono/physics/ChLinkRevoluteSpherical.h"
#include "chrono/physics/ChLinkUniversal.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_vehicle/ChChassis.h"
#include "chrono_vehicle/ChVehicle.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/steering/ChPitmanArmShafts.h"
#include "chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArmShafts.h"

using namespace chrono;
using namespace chrono::vehicle;

struct Bench : public ChVehicle {
    Bench(ChSystem* system) : ChVehicle("bench", system) {}
    std::string GetTemplateName() const override { return "Bench"; }
    void InitializeInertiaProperties() override {}
    void UpdateInertiaProperties() override {}
};

static void v3(const ChVector3d& v) { std::cout << ',' << v.x() << ',' << v.y() << ',' << v.z(); }
static void q4(const ChQuaternion<>& q) { std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3(); }

static void body_state(const std::shared_ptr<ChBody>& b) {
    if (!b) {
        for (int i = 0; i < 13; ++i) std::cout << ",0";
        return;
    }
    v3(b->GetPos());
    q4(b->GetRot());
    v3(b->GetPosDt());
    v3(b->GetAngVelParent());
}

static void abs_frame(const ChLink& link, ChVector3d& pos, ChVector3d& z) {
    const ChFramed f = link.GetFrame2Rel();
    const auto* body = link.GetBody2();
    pos = body->TransformPointLocalToParent(f.GetPos());
    z = body->GetRot().Rotate(f.GetRot().Rotate(ChVector3d(0, 0, 1)));
}

// Capture the actual joint list dispatched by ChSystem, before ASCII rounding.
struct RackOutput : ChOutputASCII {
    RackOutput(std::ostream& sink, std::ostream& data) : ChOutputASCII(sink, Mode::FRAMES), data(data) {}
    std::ostream& data;
    int count = 0;
    void WriteJoints(const std::vector<std::shared_ptr<ChLink>>& joints) override {
        for (const auto& j : joints) {
            if (!std::dynamic_pointer_cast<ChLinkLockLinActuator>(j)) continue;
            const auto a = j->GetReaction1();
            const auto b = j->GetReaction2();
            const auto gaps = j->GetConstraintViolation();
            if (gaps.size() != 1) throw std::runtime_error("unexpected rack violations");
            for (const auto& v : {a.force, b.force, a.torque, b.torque})
                data << ',' << v.x() << ',' << v.y() << ',' << v.z();
            data << ',' << gaps(0) << '\n';
            ++count;
        }
    }
};

int main(int argc, char** argv) {
    std::ofstream rack;
    if (const auto file = std::getenv("RACK_REFERENCE")) {
        rack.exceptions(std::ios::badbit | std::ios::failbit);
        rack.open(file);
        rack << std::setprecision(17);
    }
    std::cout << std::setprecision(17) << std::unitbuf;
    const std::string mode = argv[1];
    const bool identity = mode.find("identity") != std::string::npos;
    const bool legacy = mode.find("legacy") == 0;
    const auto tilt = QuatFromAngleZ(0.4) * QuatFromAngleY(-0.05) * QuatFromAngleX(0.05);
    const ChCoordsys<> pose(ChVector3d(0.7, -0.4, 0.3), identity ? QUNIT : tilt);
    const ChVector3d mount(0.9, 0.1, -0.05);
    const ChQuaternion<> mount_rot = identity ? QUNIT : QuatFromAngleZ(0.2);
    const double loads[4] = {0, 400, -250, 600};
    // argv[1] is update, identity or stale with an optional legacy- prefix.
    const bool update = mode.find("stale") == std::string::npos;
    for (int c = 3; c < argc; ++c) {
        std::cerr << "case " << c - 3 << " " << argv[c] << std::endl;
        // Systems are leaked on purpose: destroying an assembly can crash inside the library.
        auto& sys = *new ChSystemNSC;
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        sys.SetSolver(std::make_shared<ChSolverSparseQR>());
        sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
        auto& bench = *new Bench(&sys);
        auto chassis = ReadChassisJSON(argv[2]);
        chassis->Initialize(&bench, pose, 0.0);
        chassis->SetFixed(true);
        std::string spec = argv[c];
        std::shared_ptr<ChSteering> steering;
        if (spec == "model:hmmwv-rigid") steering = std::make_shared<hmmwv::HMMWV_PitmanArmShafts>("steer", true);
        else if (spec == "model:hmmwv-compliant") steering = std::make_shared<hmmwv::HMMWV_PitmanArmShafts>("steer", false);
        else steering = ReadSteeringJSON(spec);
        new std::shared_ptr<ChSteering>(steering);
        new std::shared_ptr<ChChassis>(chassis);
        steering->Initialize(chassis, mount, mount_rot);
        if (spec.find("model:hmmwv-") == 0)
            CheckPitmanColumn(sys, legacy);
        sys.Update();
        const int id = c - 3;
        auto shafts = std::dynamic_pointer_cast<ChPitmanArmShafts>(steering);

        std::vector<std::shared_ptr<ChBody>> bodies;
        for (auto& b : sys.GetBodies())
            if (!b->IsFixed()) bodies.push_back(b);
        std::vector<std::shared_ptr<ChLink>> joints;
        for (auto& l : sys.GetLinks()) if (auto j = std::dynamic_pointer_cast<ChLink>(l)) joints.push_back(j);
        double total = 0;
        for (auto& b : bodies) total += b->GetMass();
        std::cout << id << ",0," << bodies.size() << ',' << joints.size() << ',' << sys.GetShafts().size() << ',' << total << '\n';
        for (auto& b : bodies) {
            std::cout << id << ",1," << b->GetMass();
            v3(b->GetPos());
            q4(b->GetRot());
            const auto xx = b->GetInertiaXX(), xy = b->GetInertiaXY();
            std::cout << ',' << xx.x() << ',' << xx.y() << ',' << xx.z() << ',' << xy.x() << ',' << xy.y() << ',' << xy.z() << '\n';
        }
        for (auto& j : joints) {
            int code = 9;
            if (std::dynamic_pointer_cast<ChLinkLockRevolute>(j)) code = 0;
            else if (std::dynamic_pointer_cast<ChLinkLockSpherical>(j)) code = 1;
            else if (std::dynamic_pointer_cast<ChLinkUniversal>(j)) code = 2;
            else if (std::dynamic_pointer_cast<ChLinkLockPrismatic>(j)) code = 5;
            else if (std::dynamic_pointer_cast<ChLinkRevoluteSpherical>(j)) code = 12;
            else if (std::dynamic_pointer_cast<ChLinkMotorRotationAngle>(j)) code = 13;
            else if (std::dynamic_pointer_cast<ChLinkLockLinActuator>(j)) code = 14;
            std::cout << id << ",2," << code;
            ChVector3d p, z;
            abs_frame(*j, p, z);
            v3(p);
            v3(z);
            std::cout << '\n';
        }

        auto container = std::make_shared<ChLoadContainer>();
        sys.Add(container);
        auto link = steering->GetSteeringLink();
        auto push = std::make_shared<ChLoadBodyForce>(link, VNULL, false, ChVector3d(0.05, 0.1, 0.02), true);
        container->Add(push);
        auto sample = [&](int step, double input, double load) {
            if (rack.is_open()) {
                std::ostringstream sink;
                RackOutput db(sink, rack);
                rack << id << ',' << step;
                sys.WriteOutput(step, db);
                if (db.count != 1) throw std::runtime_error("expected exactly one rack actuator joint");
            }
            std::cout << id << ",5," << step << ',' << sys.GetChTime() << ',' << input << ',' << load;
            body_state(link);
            body_state(bodies.size() > 1 ? bodies[1] : nullptr);
            if (shafts) {
                double motor, motor_der;
                std::vector<double> angles, speeds, violations;
                ChVector3d arm_w;
                shafts->GetShaftInformation(sys.GetChTime(), motor, motor_der, angles, speeds, violations, arm_w);
                if (!legacy && std::abs(speeds.at(3) - arm_w.z()) > 1e-9)
                    throw std::runtime_error("Pitman shaft and arm speeds disagree");
                std::cout << ',' << 14 + violations.size() << ',' << motor << ',' << motor_der;
                for (double a : angles) std::cout << ',' << a;
                for (double s : speeds) std::cout << ',' << s;
                std::cout << ',' << violations.size();
                for (double v : violations) std::cout << ',' << v;
                v3(arm_w);
            } else {
                std::cout << ",0";
            }
            std::cout << '\n';
        };
        sample(0, 0, 0);
        int step = 0;
        for (int phase = 0; phase < 4; ++phase) {
            const double load = loads[phase];
            for (int k = 1; k <= 40; ++k) {
                const double f = k / 40.0;
                const double input = phase == 0 ? 0.5 * f : phase == 1 ? 0.5 : phase == 2 ? 0.5 - 1.5 * f : -1.0 + f;
                DriverInputs inputs;
                inputs.m_steering = input;
                steering->Synchronize(sys.GetChTime(), inputs);
                push->SetForce(pose.rot.Rotate(ChVector3d(0.2 * load, load, 0.4 * load)), false);
                if (update)
                    sys.Update(UpdateFlags::UPDATE_ALL_NO_VISUAL);
                sys.DoStepDynamics(1e-3);
                ++step;
                if (k == 1 || k == 10 || k == 40) sample(step, input, load);
            }
        }
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE -I"$root/src" -I"$root/src/tests/rust" -I"$root/src/chrono/collision/bullet" -I"$build" \
    -I"$root/src/chrono_thirdparty/yaml-cpp/include" -isystem "$eigen" "$tmp/reference.cpp" "$root/src/chrono_vehicle/ChVehicle.cpp" \
    "$root/src/chrono_models/vehicle/hmmwv/steering/HMMWV_PitmanArmShafts.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
for family in $families; do
    unset RACK_REFERENCE
    [[ -n ${FILES[$family]:-} ]] || { echo "unknown family: $family" >&2; exit 2; }
    files=()
    for f in ${FILES[$family]}; do
        if [[ $f == model:* ]]; then files+=("$f"); else files+=("$data/$f"); fi
    done
    if [[ $family == shafts ]]; then
        # With aligned frames, the corrected and pre-#648 axes must give identical runs.
        for mode in identity legacy-identity; do
            "$tmp/reference" "$mode" "$data/generic/chassis/Chassis.json" "${files[@]}" > "$tmp/$mode.csv"
        done
        cmp "$tmp/identity.csv" "$tmp/legacy-identity.csv"
    fi
    if [[ $family == rack || $family == rack-stale ]]; then
        export RACK_REFERENCE="$out/steering-$family-output.csv"
    fi
    flag=update
    [[ $family == *-stale ]] && flag=stale
    [[ $family == shafts-legacy* ]] && flag=legacy-$flag
    "$tmp/reference" "$flag" "$data/generic/chassis/Chassis.json" "${files[@]}" > "$out/steering-$family.csv" \
        || { echo "family $family stopped" >&2; exit 1; }
done
