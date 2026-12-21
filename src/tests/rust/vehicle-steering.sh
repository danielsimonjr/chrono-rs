#!/usr/bin/env bash
# Usage: bash vehicle-steering.sh BUILD OUT [--free|--road]
# Fixed HMMWV steering bench, using ChDoubleWishboneReduced.cpp geometry.
# Headerless cpp.csv: step,time,input,rack Y, then for left and right
# wheel center XYZ, yaw (rad), shock length and force, tie tension, shaft
# speed and GetTorqueReactionOnShaft multiplier. The shaft Jacobian row
# coefficient is -1, so applied shaft reaction torque is -multiplier.
# --free adds a rear axle and free chassis under unequal prescribed loads.
# free.csv (0.05 sweep) and limited.csv (0.08 sweep reaching the default
# motor correction clamp) use the same layout.
# Columns: step,time,input,relative rack Y, COM xyz, quaternion wxyz,
# velocity xyz, world angular velocity xyz, then FL FR RL RR blocks:
# chassis REF wheel center xyz and relative velocity xyz, hub yaw and
# world camber (ChWheelTestRig), shock length and force, tie tension,
# shaft speed and shaft multiplier. 69 columns.
# --road uses a free chassis with HMMWV Fiala tires on a split-friction road.
# road.csv adds 12 pre-step tire fields to each post-step corner block:
# nominal slip, slip angle, camber, internal slip, internal angle, depth,
# world force and wheel-center moment XYZ. 117 columns.
set -euo pipefail
case ${3:-} in ""|--free|--road) ;; *) echo "unknown mode: $3" >&2; exit 1;; esac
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
#include <vector>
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

#ifdef ROAD_TEST
// Compile the actual wheel and tire implementations on a core-only build.
#include "chrono_vehicle/ChPart.cpp"
#include "chrono_vehicle/ChSubsysDefs.cpp"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChFialaTire.cpp"
#include "FialaTire.cpp"
using namespace chrono::vehicle;
#endif
using namespace chrono;

#ifdef ROAD_TEST
class Road : public ChTerrain {
  public:
    double GetHeight(const ChVector3d&) const override { return -.466; }
    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(),p.y(),-.466}; }
    float GetCoefficientFriction(const ChVector3d& p) const override { return p.y() > 0 ? .75f : .5f; }
};

// Rim mass and inertia are read from the wheel JSON and added below.
class Rim : public ChWheel {
  public:
    Rim() : ChWheel("rim") {}
    double GetWheelMass() const override { return 0; }
    const ChVector3d& GetWheelInertia() const override { return VNULL; }
};
#endif

rapidjson::Document read_json(const char* path) {
    std::ifstream file(path);
    rapidjson::IStreamWrapper stream(file);
    rapidjson::Document doc;
    if (!file || doc.ParseStream<rapidjson::kParseCommentsFlag>(stream).HasParseError()) throw std::runtime_error(path);
    return doc;
}

ChVector3d xyz(const rapidjson::Value& v) {
    return {v[0].GetDouble(), v[1].GetDouble(), v[2].GetDouble()};
}

struct Side {
    std::shared_ptr<ChBody> wheel;
#ifdef ROAD_TEST
    std::shared_ptr<FialaTire> tire;
    std::shared_ptr<ChSpindle> spindle;
    TerrainForce load;
#else
    unsigned accumulator;
#endif
    std::shared_ptr<ChLinkTSDA> shock;
    std::shared_ptr<ChLinkDistance> tie;
    std::shared_ptr<ChShaft> shaft;
    std::shared_ptr<ChShaftBodyRotation> coupling;
};

int main(int argc, char** argv) {
#ifdef ROAD_TEST
    if (argc != 8) return 1;
    const bool mobile = true;
    auto tire = read_json(argv[7]);
    Road road;
#else
    if (argc != 4 && argc != 7) return 1;
    const bool mobile = argc == 7;
#endif
    const double amplitude = mobile ? std::stod(argv[6]) : .08;
    auto steering = read_json(argv[1]);
    auto front = read_json(argv[2]);
    auto rim = read_json(argv[3]);
    auto rear = mobile ? read_json(argv[4]) : rapidjson::Document();
    const double half = mobile ? 1.688965 : 0.;  // HMMWV axle mounts
    const ChVector3d velocity(mobile ? 3. : 0., 0., 0.);
    ChSystemNSC sys;
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.SetGravitationalAcceleration({0, 0, mobile ? -9.81 : 0.});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto chassis = chrono_types::make_shared<ChBody>();
    ChVector3d com(0, 0, 0);
    if (mobile) {
        auto data = read_json(argv[5]);
        const auto& part = data["Components"][0];
        com = xyz(part["Centroidal Frame"]["Location"]);
        chassis->SetMass(part["Mass"].GetDouble());
        chassis->SetInertiaXX(xyz(part["Moments of Inertia"]));
        chassis->SetPos(com);
        chassis->SetPosDt(velocity);
    } else {
        chassis->SetFixed(true);
    }
    sys.AddBody(chassis);
    auto body = [&](const rapidjson::Value& spec, ChVector3d position,
                    std::shared_ptr<ChBody> part = std::make_shared<ChBody>()) {
        part->SetMass(spec["Mass"].GetDouble());
        part->SetInertiaXX(xyz(spec["Inertia"]));
        part->SetPos(position);
        part->SetPosDt(velocity);
        sys.AddBody(part);
        return part;
    };
    // ChRackPinion's guide and commanded stroke share the chassis Y axis.
    const auto& pinion = steering["Pinion"];
    double travel = -pinion["Radius"].GetDouble() * pinion["Maximum Angle (deg)"].GetDouble() * CH_PI / 180;
    auto mount = xyz(front["Tierod"]["Location Chassis"]);
    mount.x() += half;
    mount.y() = 0;
    auto rack = body(steering["Steering Link"], mount);
    auto motor = chrono_types::make_shared<ChLinkMotorLinearPosition>();
    auto command = chrono_types::make_shared<ChFunctionConst>(0.);
    motor->Initialize(rack, chassis, ChFramed(mount, QuatFromAngleX(-CH_PI_2)));
    motor->SetMotionFunction(command);
    sys.AddLink(motor);
    std::vector<Side> sides(mobile ? 4 : 2);
    for (size_t i = 0; i < sides.size(); ++i) {
        const auto& axle = i < 2 ? front : rear;
        auto& s = sides[i];
        auto point = [i, half](const rapidjson::Value& v) {
            auto p = xyz(v);
            if (i % 2) p.y() *= -1;
            p.x() += i < 2 ? half : -half;
            return p;
        };
        auto upright = body(axle["Upright"], point(axle["Upright"]["COM"]));
#ifdef ROAD_TEST
        s.spindle = std::make_shared<ChSpindle>();
        s.wheel = body(axle["Spindle"], point(axle["Spindle"]["COM"]), s.spindle);
        auto wheel = std::make_shared<Rim>();
        wheel->Initialize(nullptr, s.spindle, i % 2 ? RIGHT : LEFT);
        s.tire = std::make_shared<FialaTire>(tire);
        static_cast<ChTire&>(*s.tire).Initialize(wheel);
        s.spindle->SetAngVelLocal({0, 6.8, 0});
#else
        s.wheel = body(axle["Spindle"], point(axle["Spindle"]["COM"]));
        if (mobile) s.accumulator = s.wheel->AddAccumulator();
#endif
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
            rod(chassis, axle[name], "Location Chassis Front");
            rod(chassis, axle[name], "Location Chassis Back");
        }
        s.tie = rod(i < 2 ? rack : chassis, axle["Tierod"], "Location Chassis");
        const auto& shock = axle["Shock"];
        s.shock = chrono_types::make_shared<ChLinkTSDA>();
        s.shock->Initialize(chassis, upright, false, point(shock["Location Chassis"]), point(shock["Location Upright"]));
        s.shock->SetRestLength(shock["Free Length"].GetDouble());
        s.shock->SetSpringCoefficient(shock["Spring Coefficient"].GetDouble());
        s.shock->SetDampingCoefficient(shock["Damping Coefficient"].GetDouble());
        sys.AddLink(s.shock);
        s.shaft = chrono_types::make_shared<ChShaft>();
        s.shaft->SetInertia(axle["Axle"]["Inertia"].GetDouble());
#ifdef ROAD_TEST
        s.shaft->SetPosDt(-6.8);
#endif
        sys.AddShaft(s.shaft);
        s.coupling = chrono_types::make_shared<ChShaftBodyRotation>();
        s.coupling->Initialize(s.shaft, s.wheel, -VECT_Y);
        sys.Add(s.coupling);
    }
    std::cout << std::setprecision(17);
    const int steps = mobile ? 160 : 320;
    for (int step = 1; step <= steps; ++step) {
        double u = std::sin(CH_2PI * step / steps);
        double input = amplitude * u * u * u;
        command->SetConstant(input * travel);
        const double torque[] = {-30, -50, -40, -45};
        const double brake[] = {10, 20, 15, 12};
        const double load[] = {6200, 5500, 5200, 5900};
        for (size_t i = 0; i < sides.size(); ++i) {
            auto& s = sides[i];
            s.shaft->SetAppliedLoad(step <= steps / 2 ? torque[i] : brake[i]);
#ifdef ROAD_TEST
            s.spindle->EmptyTireAccumulator();
            static_cast<ChTire&>(*s.tire).Synchronize(sys.GetChTime(), road);
            static_cast<ChTire&>(*s.tire).Advance(.0005);
            s.load = static_cast<ChTire&>(*s.tire).ReportTireForce(&road);
            s.spindle->AccumulateTireForce(s.load);
#else
            if (mobile) {
                s.wheel->EmptyAccumulator(s.accumulator);
                s.wheel->AccumulateForce(s.accumulator, {0, 0, load[i]}, s.wheel->GetPos(), false);
            }
#endif
        }
        sys.ForceUpdate();  // Refresh the prescribed rack position before the solve.
        if (!sys.DoStepDynamics(.0005)) throw std::runtime_error("integration failed");
        if (step != 1 && step % 8) continue;
        auto vec = [](const ChVector3d& p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); };
        std::cout << step << ',' << sys.GetChTime() << ',' << input << ','
                  << chassis->TransformPointParentToLocal(rack->GetPos()).y();
        if (mobile) {
            vec(chassis->GetPos());
            auto q = chassis->GetRot();
            std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
            vec(chassis->GetPosDt());
            vec(chassis->GetAngVelParent());
        }
        for (auto& s : sides) {
            auto p = s.wheel->GetPos();
            auto axis = s.wheel->GetRot().Rotate(VECT_Y);
            if (mobile) {
                vec(chassis->TransformPointParentToLocal(p) + com);
                auto v = s.wheel->GetPosDt() - chassis->GetPosDt() -
                         Vcross(chassis->GetAngVelParent(), p - chassis->GetPos());
                vec(chassis->TransformDirectionParentToLocal(v));
                // ChWheelTestRig::CalcHubYaw and GetCamberAngle use different frames.
                auto dir = chassis->TransformDirectionParentToLocal(axis);
                std::cout << ',' << std::atan2(-dir.x(), dir.y()) << ',' << std::atan(-axis.z());
            } else {
                vec(p);
                std::cout << ',' << std::atan2(-axis.x(), axis.y());
            }
            std::cout << ',' << s.shock->GetLength() << ',' << s.shock->GetForce() << ',' << s.tie->GetReaction2().force.x()
                      << ',' << s.shaft->GetPosDt() << ',' << s.coupling->GetTorqueReactionOnShaft();
#ifdef ROAD_TEST
            std::cout << ',' << s.tire->GetLongitudinalSlip() << ',' << s.tire->GetSlipAngle()
                      << ',' << s.tire->GetCamberAngle() << ',' << s.tire->GetLongitudinalSlip_internal()
                      << ',' << s.tire->GetSlipAngle_internal() << ',' << static_cast<ChTire&>(*s.tire).GetDeflection();
            vec(s.load.force);
            vec(s.load.moment);
#endif
        }
        std::cout << '\n';
    }
}
CPP
flags=()
if [[ ${3:-} == --road ]]; then
    # FialaTire uses the core JSON helpers only. Avoid pulling in the optional
    # vehicle output and tracked model headers on a core-only installation.
    sed "s@chrono_vehicle/utils/ChVehicleUtilsJSON.h@chrono/input_output/ChUtilsJSON.h@" \
        "$root/src/chrono_vehicle/wheeled_vehicle/tire/FialaTire.cpp" > "$tmp/FialaTire.cpp"
    flags=(-DROAD_TEST -ffunction-sections -fdata-sections -Wl,--gc-sections)
fi
"${CXX:-$compiler}" "${flags[@]}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
data="$root/data/vehicle/hmmwv"
parts=("$data/steering/HMMWV_RackPinion.json" "$data/suspension/HMMWV_DoubleWishboneReducedFront.json" "$data/wheel/HMMWV_Wheel.json")
if [[ ${3:-} == --road ]]; then
    "$tmp/reference" "${parts[@]}" "$data/suspension/HMMWV_DoubleWishboneReducedRear.json" \
        "$data/chassis/HMMWV_Chassis.json" .05 "$data/tire/HMMWV_FialaTire.json" > "$out/road.csv"
elif [[ ${3:-} == --free ]]; then
    parts+=("$data/suspension/HMMWV_DoubleWishboneReducedRear.json" "$data/chassis/HMMWV_Chassis.json")
    "$tmp/reference" "${parts[@]}" .05 > "$out/free.csv"
    "$tmp/reference" "${parts[@]}" .08 > "$out/limited.csv"
else
    "$tmp/reference" "${parts[@]}" > "$out/cpp.csv"
fi
