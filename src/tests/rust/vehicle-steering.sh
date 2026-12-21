#!/usr/bin/env bash
# Usage: bash vehicle-steering.sh BUILD OUT
# Fixed HMMWV steering bench, using ChDoubleWishboneReduced.cpp geometry.
# Headerless cpp.csv: step,time,input,rack Y, then for left and right
# wheel center XYZ, yaw (rad), shock length and force, tie tension, shaft
# speed and GetTorqueReactionOnShaft multiplier. The shaft Jacobian row
# coefficient is -1, so applied shaft reaction torque is -multiplier.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/vehicle-steering.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/functions/ChFunctionConst.h"
#include "chrono/physics/ChLinkDistance.h"
#include "chrono/physics/ChLinkMotorLinearPosition.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono_thirdparty/rapidjson/document.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"

using namespace chrono;

rapidjson::Document read_json(const char* path) {
    std::ifstream file(path);
    rapidjson::IStreamWrapper stream(file);
    rapidjson::Document doc;
    if (!file || doc.ParseStream(stream).HasParseError()) throw std::runtime_error(path);
    return doc;
}

ChVector3d xyz(const rapidjson::Value& v) {
    return {v[0].GetDouble(), v[1].GetDouble(), v[2].GetDouble()};
}

struct Side {
    std::shared_ptr<ChBody> wheel;
    std::shared_ptr<ChLinkTSDA> shock;
    std::shared_ptr<ChLinkDistance> tie;
    std::shared_ptr<ChShaft> shaft;
    std::shared_ptr<ChShaftBodyRotation> coupling;
};

int main(int argc, char** argv) {
    if (argc != 4) return 1;
    auto steering = read_json(argv[1]);
    auto front = read_json(argv[2]);
    auto rim = read_json(argv[3]);
    ChSystemNSC sys;
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.SetGravitationalAcceleration(VNULL);
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto chassis = chrono_types::make_shared<ChBody>();
    chassis->SetFixed(true);
    sys.AddBody(chassis);
    auto body = [&](const rapidjson::Value& spec, ChVector3d position) {
        auto part = chrono_types::make_shared<ChBody>();
        part->SetMass(spec["Mass"].GetDouble());
        part->SetInertiaXX(xyz(spec["Inertia"]));
        part->SetPos(position);
        sys.AddBody(part);
        return part;
    };
    // ChRackPinion's guide and commanded stroke share the chassis Y axis.
    const auto& pinion = steering["Pinion"];
    double travel = -pinion["Radius"].GetDouble() * pinion["Maximum Angle (deg)"].GetDouble() * CH_PI / 180;
    auto mount = xyz(front["Tierod"]["Location Chassis"]);
    mount.y() = 0;
    auto rack = body(steering["Steering Link"], mount);
    auto motor = chrono_types::make_shared<ChLinkMotorLinearPosition>();
    auto command = chrono_types::make_shared<ChFunctionConst>(0.);
    motor->Initialize(rack, chassis, ChFramed(mount, QuatFromAngleX(-CH_PI_2)));
    motor->SetMotionFunction(command);
    sys.AddLink(motor);
    std::array<Side, 2> sides;
    for (int i = 0; i < 2; ++i) {
        auto& s = sides[i];
        auto point = [i](const rapidjson::Value& v) {
            auto p = xyz(v);
            if (i) p.y() *= -1;
            return p;
        };
        auto upright = body(front["Upright"], point(front["Upright"]["COM"]));
        s.wheel = body(front["Spindle"], point(front["Spindle"]["COM"]));
        s.wheel->SetMass(s.wheel->GetMass() + rim["Mass"].GetDouble());
        s.wheel->SetInertiaXX(s.wheel->GetInertiaXX() + xyz(rim["Inertia"]));
        auto hub = chrono_types::make_shared<ChLinkRevolute>();
        hub->Initialize(s.wheel, upright, ChFramed(s.wheel->GetPos(), QuatFromAngleX(CH_PI_2)));
        sys.AddLink(hub);
        auto rod = [&](std::shared_ptr<ChBody> base, const rapidjson::Value& spec, const char* key) {
            auto link = chrono_types::make_shared<ChLinkDistance>();
            link->Initialize(base, upright, false, point(spec[key]), point(spec["Location Upright"]));
            sys.AddLink(link);
            return link;
        };
        for (auto name : {"Upper Control Arm", "Lower Control Arm"}) {
            rod(chassis, front[name], "Location Chassis Front");
            rod(chassis, front[name], "Location Chassis Back");
        }
        s.tie = rod(rack, front["Tierod"], "Location Chassis");
        const auto& shock = front["Shock"];
        s.shock = chrono_types::make_shared<ChLinkTSDA>();
        s.shock->Initialize(chassis, upright, false, point(shock["Location Chassis"]), point(shock["Location Upright"]));
        s.shock->SetRestLength(shock["Free Length"].GetDouble());
        s.shock->SetSpringCoefficient(shock["Spring Coefficient"].GetDouble());
        s.shock->SetDampingCoefficient(shock["Damping Coefficient"].GetDouble());
        sys.AddLink(s.shock);
        s.shaft = chrono_types::make_shared<ChShaft>();
        s.shaft->SetInertia(front["Axle"]["Inertia"].GetDouble());
        sys.AddShaft(s.shaft);
        s.coupling = chrono_types::make_shared<ChShaftBodyRotation>();
        s.coupling->Initialize(s.shaft, s.wheel, -VECT_Y);
        sys.Add(s.coupling);
    }
    std::cout << std::setprecision(17);
    for (int step = 1; step <= 320; ++step) {
        double u = std::sin(CH_2PI * step / 320);
        double input = .08 * u*u*u;
        command->SetConstant(input * travel);
        sides[0].shaft->SetAppliedLoad(step <= 160 ? -30 : 10);
        sides[1].shaft->SetAppliedLoad(step <= 160 ? -50 : 20);
        sys.ForceUpdate();  // Refresh the prescribed rack position before the solve.
        if (!sys.DoStepDynamics(.0005)) throw std::runtime_error("integration failed");
        if (step != 1 && step % 8) continue;
        std::cout << step << ',' << sys.GetChTime() << ',' << input << ',' << rack->GetPos().y();
        for (auto& s : sides) {
            auto p = s.wheel->GetPos();
            auto axis = s.wheel->GetRot().Rotate(VECT_Y);
            std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z() << ',' << std::atan2(-axis.x(), axis.y())
                      << ',' << s.shock->GetLength() << ',' << s.shock->GetForce() << ',' << s.tie->GetReaction2().force.x()
                      << ',' << s.shaft->GetPosDt() << ',' << s.coupling->GetTorqueReactionOnShaft();
        }
        std::cout << '\n';
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
data="$root/data/vehicle/hmmwv"
"$tmp/reference" "$data/steering/HMMWV_RackPinion.json" \
    "$data/suspension/HMMWV_DoubleWishboneReducedFront.json" "$data/wheel/HMMWV_Wheel.json" > "$out/cpp.csv"
