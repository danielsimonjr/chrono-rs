#!/usr/bin/env bash
# Usage: bash vehicle-steering.sh BUILD OUT [--free|--road|--powered|--locking|--feedback|--driver|--lane|--stop|--ramp]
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
# --powered replaces individual shaft torques in --road with the HMMWV 2WD
# rear driveline. powered.csv adds the driveshaft torque and speed, bevel
# reactions on both shafts and housing XYZ, carrier speed, spindle torques
# L/R, differential input, output L/R and lock loss powers (131 columns).
# --locking uses the same power commands and applies a partial, then full
# rear lock, then releases. locking.csv records all steps and adds modulation,
# sliding flag, A-B slip angle and speed, torque on A, and signed cumulative
# clutch work (137 fields). Work uses torque times step displacement.
# --feedback drives the --road bench from its own chassis reference frame.
# See vehicle-feedback.sh for the PID, telemetry and output layout.
set -euo pipefail
# --driver uses the --powered assembly with closed-loop rack and shaft
# inputs. driver.csv appends target speed, measured speed, throttle, braking,
# sentinel xyz and target xyz (141 columns). Both points zero during hold.
# --lane retains the same HMMWV assembly, with map engine, automatic
# transmission and four unlocked BrakeSimple hub links. Output columns:
# step, time, target speed, measured speed, steering, throttle, braking,
# sentinel xyz, target xyz, rack y, COM xyz, wxyz, velocity xyz, spin xyz,
# gear, motor speed, motor torque, driveshaft torque, driveshaft speed,
# then FL FR RL RR blocks of shaft speed, brake torque and tire force xyz.
# --stop uses the lane setup with TMeasy tires, locking hub brakes and
# a hard stop at steps 251..900. stop.csv adds four fields to each corner
# block after the force: locked, relative brake speed, bristle X and Y.
# --ramp changes the schedule and raises the left track. ramp.csv adds
# per wheel: overlap, penetration, effective radius, nominal and internal slip,
# shock length and force, spindle height, shaft reaction and net hub torque.
case ${3:-} in ""|--free|--road|--powered|--locking|--feedback|--driver|--lane|--stop|--ramp) ;; *) echo "unknown mode: $3" >&2; exit 1;; esac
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
#ifdef STOP_TEST
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.cpp"
#include "TMeasyTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChBrake.cpp"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.cpp"
#else
#include "chrono_vehicle/wheeled_vehicle/tire/ChFialaTire.cpp"
#include "FialaTire.cpp"
#endif
#ifdef FEEDBACK_TEST
#include "chrono_vehicle/utils/ChSteeringController.h"
struct Steering : chrono::vehicle::ChPathSteeringControllerPID {
    using ChPathSteeringControllerPID::ChPathSteeringControllerPID;
    double Error() const { return m_err; }
    double Derivative() const { return m_errd; }
    double Integral() const { return m_erri; }
};
#endif
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChShaftsPlanetary.h"
using namespace chrono::vehicle;
#endif
using namespace chrono;

#ifdef LANE_TEST
#include "chrono/physics/ChLinkLockBrake.h"
#ifdef STOP_TEST
struct Tire : TMeasyTire {
    using TMeasyTire::TMeasyTire;
    ChVector2d Bristles() const { ChVector2d v; GetInternalStates(v); return v; }
};
// Substitute the existing suspension links for a full ChSuspension factory.
struct Brake : ChBrakeSimple {
    double maximum;
    Brake(std::shared_ptr<ChLinkLockRevolute> hub, std::shared_ptr<ChLinkLockBrake> brake, double max)
        : ChBrakeSimple("hub"), maximum(max) {
        m_hub=hub;
        m_brake=brake;
        EnableLocking(true);
    }
    double GetMaxBrakingTorque() override { return maximum; }
    bool Locked() const { return m_locked; }
};
#endif
#include "chrono_vehicle/ChEngine.cpp"
#include "chrono_vehicle/ChTransmission.cpp"
#include "chrono_vehicle/ChPowertrainAssembly.cpp"
#include "chrono_vehicle/powertrain/ChEngineSimpleMap.cpp"
#include "chrono_vehicle/powertrain/ChAutomaticTransmissionSimpleMap.cpp"

// Bind the HMMWV JSON tables directly on a core-only build. The update,
// interpolation, torque delay and automatic shift logic are unmodified.
struct Motor : ChEngineSimpleMap {
    const rapidjson::Document& maps;
    explicit Motor(const rapidjson::Document& d) : ChEngineSimpleMap("motor"),maps(d) {}
    double GetMaxEngineSpeed() override {return CH_RPM_TO_RAD_S*maps["Maximal Engine Speed RPM"].GetDouble();}
    void SetEngineTorqueMaps(ChFunctionInterp& zero,ChFunctionInterp& full) override {
        for (const auto& p:maps["Map Zero Throttle"].GetArray()) zero.AddPoint(CH_RPM_TO_RAD_S*p[0].GetDouble(),p[1].GetDouble());
        for (const auto& p:maps["Map Full Throttle"].GetArray()) full.AddPoint(CH_RPM_TO_RAD_S*p[0].GetDouble(),p[1].GetDouble());
    }
};
struct Transmission : ChAutomaticTransmissionSimpleMap {
    const rapidjson::Value& box;
    explicit Transmission(const rapidjson::Document& d):ChAutomaticTransmissionSimpleMap("automatic"),box(d["Gear Box"]){}
    void SetGearRatios(std::vector<double>& ratios,double& reverse) override {
        reverse=box["Reverse Gear Ratio"].GetDouble();
        for(const auto& v:box["Forward Gear Ratios"].GetArray()) ratios.push_back(v.GetDouble());
    }
    void SetShiftPoints(std::vector<std::pair<double,double>>& bands) override {
        for(const auto& b:box["Shift Points Map RPM"].GetArray())
            bands.emplace_back(CH_RPM_TO_RAD_S*b[0].GetDouble(),CH_RPM_TO_RAD_S*b[1].GetDouble());
    }
};
#endif

#ifdef DRIVER_TEST
#include "chrono_vehicle/utils/ChSpeedController.h"
#include "chrono_vehicle/utils/ChSteeringController.h"

// Supply the installed reference frame and current system time to the
// original ChClosedLoopDriver::Advance body on a core-only build.
struct Driver {
    struct Vehicle {
        ChFrameMoving<> frame;
        double time;
        double GetChTime() const {return time;}
        const ChFrameMoving<>& GetRefFrame() const {return frame;}
    } m_vehicle;
    std::shared_ptr<ChPathSteeringControllerPID> m_steering_controller;
    std::shared_ptr<ChSpeedControllerPID> m_speed_controller;
    double m_target_speed=4.5, m_zero_duration=.002, m_ramp_duration=.03;
    double m_steering=0, m_throttle=0, m_braking=0, m_throttle_threshold=.2;

    Driver(const ChFrameMoving<>& reference) {
#ifdef LANE_TEST
        std::vector<ChVector3d> knots, in, out;
        for(auto p: {ChVector3d(0,0,0),ChVector3d(8,0,0),ChVector3d(24,3.5,0),ChVector3d(60,3.5,0)}){
            knots.push_back(p);
            in.push_back(p-5*VECT_X);
            out.push_back(p+5*VECT_X);
        }
#else
        std::vector<ChVector3d> knots{{0,.6,0},{5.125,.025,0},{10,-.7,0}};
        std::vector<ChVector3d> in{{0,.6,0},{4.125,.525,0},{9,-.7,0}};
        std::vector<ChVector3d> out{{1,.6,0},{6.125,-.475,0},{10,-.7,0}};
#endif
        auto path=std::make_shared<ChBezierCurve>(knots,in,out);
        m_steering_controller=std::make_shared<ChPathSteeringControllerPID>(path);
        m_steering_controller->SetLookAheadDistance(5);
        m_steering_controller->SetGains(.5,.025,.001);
        m_steering_controller->Reset(reference);
        m_speed_controller=std::make_shared<ChSpeedControllerPID>();
        m_speed_controller->SetGains(.4,.125,.00005);
        m_speed_controller->Reset(reference);
    }
    void Advance(double step)
#include "advance.inc"
};
#endif

#ifdef ROAD_TEST
class Road : public ChTerrain {
  public:
    bool OnRamp(const ChVector3d& p) const {
#ifdef RAMP_TEST
        return p.x()>=1.875 && p.x()<=2.625 && p.y()>=0 && p.y()<=2;
#else
        return false;
#endif
    }
    double GetHeight(const ChVector3d& p) const override {
        return -.466 + (OnRamp(p) ? std::min(p.x()-1.875,.375)*.25 : 0.);
    }
    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(),p.y(),GetHeight(p)}; }
    ChVector3d GetNormal(const ChVector3d& p) const override {
        return OnRamp(p) && p.x()<2.25 ? Vnorm(ChVector3d(-.25,0,1)) : VECT_Z;
    }
    float GetCoefficientFriction(const ChVector3d& p) const override {
        return OnRamp(p) ? .375f : p.y()>0 ? .75f : .5f;
    }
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
#ifdef STOP_TEST
    std::shared_ptr<Tire> tire;
    std::shared_ptr<Brake> brake;
#ifdef RAMP_TEST
    bool touching = false;
    double incoming_spin;
    ChVector3d incoming_axis;
#endif
#else
    std::shared_ptr<FialaTire> tire;
#endif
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
#ifdef LANE_TEST
    if (argc!=13) return 1;
    auto engine_data=read_json(argv[9]);
    auto gears_data=read_json(argv[10]);
    auto engine=std::make_shared<Motor>(engine_data);
    auto gears=std::make_shared<Transmission>(gears_data);
    ChPowertrainAssembly powertrain(engine,gears);
    powertrain.Initialize(nullptr);
    const double front_brake=read_json(argv[11])["Maximum Torque"].GetDouble();
    const double rear_brake=read_json(argv[12])["Maximum Torque"].GetDouble();
    std::vector<std::shared_ptr<ChLinkLockBrake>> brakes;
#else
    if (argc < 8 || argc > 10) return 1;
#endif
    const bool powered = argc >= 9;
    const bool locking = argc == 10;
    const bool mobile = true;
    auto tire = read_json(argv[7]);
    Road road;
#else
    if (argc != 4 && argc != 7) return 1;
    const bool powered = false;
    const bool locking = false;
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
#ifdef LANE_TEST
    sys.SetNumThreads(1);
#endif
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
#ifdef STOP_TEST
        s.tire = std::make_shared<Tire>(tire);
        s.tire->SetStepsize(.002);
#else
        s.tire = std::make_shared<FialaTire>(tire);
#endif
        static_cast<ChTire&>(*s.tire).Initialize(wheel);
        s.spindle->SetAngVelLocal({0, 6.8, 0});
#else
        s.wheel = body(axle["Spindle"], point(axle["Spindle"]["COM"]));
        if (mobile) s.accumulator = s.wheel->AddAccumulator();
#endif
        s.wheel->SetMass(s.wheel->GetMass() + rim["Mass"].GetDouble());
        s.wheel->SetInertiaXX(s.wheel->GetInertiaXX() + xyz(rim["Inertia"]));
#ifdef STOP_TEST
        auto hub = chrono_types::make_shared<ChLinkLockRevolute>();
#else
        auto hub = chrono_types::make_shared<ChLinkRevolute>();
#endif
        hub->Initialize(s.wheel, upright, ChFramed(s.wheel->GetPos(), QuatFromAngleX(CH_PI_2)));
        sys.AddLink(hub);
#ifdef LANE_TEST
        auto brake=chrono_types::make_shared<ChLinkLockBrake>();
#ifdef STOP_TEST
        brake->Initialize(s.wheel,upright,true,*hub->GetMarker1(),*hub->GetMarker2());
        s.brake=std::make_shared<Brake>(hub,brake,i<2 ? front_brake : rear_brake);
#else
        brake->Initialize(s.wheel,upright,ChFramed(s.wheel->GetPos(),QuatFromAngleX(CH_PI_2)));
#endif
        sys.AddLink(brake);
        brakes.push_back(brake);
#endif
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
#ifdef ROAD_TEST
    auto drive = std::make_shared<ChShaft>();
    auto box = std::make_shared<ChShaft>();
    auto bevel = std::make_shared<ChShaftsGearboxAngled>();
    auto diff = std::make_shared<ChShaftsPlanetary>();
    auto lock = std::make_shared<ChShaftsClutch>();
    double lock_work = 0;
    if (powered) {
        // ChShaftsDriveline2WD::Initialize, with shaft speeds matched to
        // the moving wheel hubs to start without a velocity discontinuity.
        auto data = read_json(argv[8]);
        double ratio = -data["Gear Ratio"]["Conical Gear"].GetDouble();
        const auto& inertia = data["Shaft Inertia"];
        const auto& axis = data["Shaft Direction"];
        drive->SetInertia(inertia["Driveshaft"].GetDouble());
        box->SetInertia(inertia["Differential Box"].GetDouble());
        box->SetPosDt(.5 * (sides[2].shaft->GetPosDt() + sides[3].shaft->GetPosDt()));
        drive->SetPosDt(box->GetPosDt()/ratio);
        sys.AddShaft(drive);
        sys.AddShaft(box);
        auto input_axis = xyz(axis["Motor Block"]);
        auto output_axis = xyz(axis["Axle"]);
        bevel->Initialize(drive, box, chassis, input_axis, output_axis);
        bevel->SetTransmissionRatio(ratio);
        sys.Add(bevel);
        diff->Initialize(box, sides[2].shaft, sides[3].shaft);
        diff->SetTransmissionRatioOrdinary(-1.);
        sys.Add(diff);
        lock->Initialize(sides[2].shaft, sides[3].shaft);
        lock->SetTorqueLimit(data["Axle Differential Locking Limit"].GetDouble());
        lock->SetModulation(0);
        sys.Add(lock);
    }
#endif
    std::cout << std::setprecision(17);
#ifdef FEEDBACK_TEST
    // A small S bend fits the 0.32 s travel of this reduced HMMWV bench.
    std::vector<ChVector3d> knots, in, out;
    for (double y : {0., 0., .020, 0., -.018, 0., 0.}) {
        ChVector3d p(4.75 + .25 * knots.size(), y, 0.);
        knots.push_back(p);
        in.push_back(p - VECT_X / 12.);
        out.push_back(p + VECT_X / 12.);
    }
    Steering pid(std::make_shared<ChBezierCurve>(knots, in, out));
    pid.SetLookAheadDistance(5.);
    pid.SetGains(.95, .125, .0078125);
    const int steps = 640;
    constexpr double dt = .0005;
    double next_input = 0;
    utils::ChRunningAverage speed_filter(500);
    utils::ChButterworthLowpass accel_filter(4, dt, 2.), steer_filter(4, dt, 2.);
    utils::ChFilterD ang_diff(dt);
#else
#ifdef DRIVER_TEST
    auto reference=[&](){return chassis->GetFrameCOMToAbs()*ChFrameMoving<>(-com,QUNIT);};
    Driver driver(reference());
#endif
#ifdef LANE_TEST
#ifdef STOP_TEST
    driver.m_zero_duration=0;
#ifdef RAMP_TEST
    const int steps=380;
#else
    const int steps=1400;
#endif
#else
    const int steps=3200;
#endif
    constexpr double dt=.002;
#else
    const int steps = mobile ? 160 : 320;
    constexpr double dt=.0005;
#endif
#endif
    for (int step = 1; step <= steps; ++step) {
#ifdef FEEDBACK_TEST
        // DLC advances the steering controller after fetching the current
        // driver inputs. The new command is consumed on the next tick.
        double input = next_input;
        ChFrameMoving<> ref(chassis->TransformPointLocalToParent(-com), chassis->GetRot());
        if (step == 1) pid.Reset(ref);
        double raw = pid.Advance(ref, sys.GetChTime(), dt);
        next_input = ChClamp(raw, -1., 1.);
        auto forward = chassis->GetRotMat().GetAxisX();
        double speed = Vdot(forward, chassis->PointSpeedLocalToParent(-com));
        auto acc = chassis->PointAccelerationLocalToParent(-com - half * VECT_X);
        double lateral = chassis->TransformDirectionParentToLocal(acc).y();
        double mean_speed = speed_filter.Add(speed);
        double filtered_accel = accel_filter.Filter(lateral);
        double angle = 630. * steer_filter.Filter(input);
        double rate = ang_diff.Filter(angle);
#else
        double u = std::sin(CH_2PI * step / steps);
        double input = amplitude * u * u * u;
#endif
#ifdef DRIVER_TEST
        driver.m_vehicle={reference(),sys.GetChTime()};
#ifdef STOP_TEST
#ifdef RAMP_TEST
        bool emergency=step>110 && step<=200;
#else
        bool emergency=step>250 && step<=900;
#endif
        driver.m_target_speed=emergency ? 0. : 6.;
#elif defined(LANE_TEST)
        driver.m_target_speed=step<=2000 ? 7.5 : step<=2400 ? 5.5 : 7.;
#else
        driver.m_target_speed=step<=80 ? 4.5 : step<=120 ? .5 : 3.75;
#endif
        driver.Advance(dt);
#ifdef STOP_TEST
        // Override pedal commands while emergency braking. Steering remains
        // closed loop throughout, and the speed PID continues integrating.
        if (emergency) {
            driver.m_throttle=0;
            driver.m_braking=1;
        }
#endif
        input=driver.m_steering;
#endif
        command->SetConstant(input * travel);
#ifdef RAMP_TEST
        bool changed=false;
#endif
        const double torque[] = {-30, -50, -40, -45};
        const double brake[] = {10, 20, 15, 12};
        const double load[] = {6200, 5500, 5200, 5900};
        for (size_t i = 0; i < sides.size(); ++i) {
            auto& s = sides[i];
            if (!powered) s.shaft->SetAppliedLoad(step <= steps / 2 ? torque[i] : brake[i]);
#ifdef ROAD_TEST
            s.spindle->EmptyTireAccumulator();
            static_cast<ChTire&>(*s.tire).Synchronize(sys.GetChTime(), road);
            static_cast<ChTire&>(*s.tire).Advance(dt);
            s.load = static_cast<ChTire&>(*s.tire).ReportTireForce(&road);
            s.spindle->AccumulateTireForce(s.load);
#ifdef RAMP_TEST
            s.incoming_spin=s.wheel->GetAngVelLocal().y();
            s.incoming_axis=s.wheel->GetRotMat().GetAxisY();
            // Effective radius resets to the unloaded radius on separation.
            bool contact=s.tire->GetRadius()<tire["Design"]["Unloaded Radius [m]"].GetDouble();
            changed|=s.touching!=contact;
            s.touching=contact;
#endif
#else
            if (mobile) {
                s.wheel->EmptyAccumulator(s.accumulator);
                s.wheel->AccumulateForce(s.accumulator, {0, 0, load[i]}, s.wheel->GetPos(), false);
            }
#endif
        }
#ifdef ROAD_TEST
        double command_torque = step <= steps / 2 ? 350. : -250.;
#ifdef DRIVER_TEST
#ifdef LANE_TEST
        powertrain.Synchronize(sys.GetChTime(),{driver.m_steering,driver.m_throttle,driver.m_braking},drive->GetPosDt());
        powertrain.Advance(dt);
        command_torque=powertrain.GetOutputTorque();
#ifdef STOP_TEST
        for (auto& s:sides) s.brake->Synchronize(sys.GetChTime(),driver.m_braking);
#else
        for (int i=0;i<4;++i) brakes[i]->SetBrakeTorque(driver.m_braking*(i<2 ? front_brake : rear_brake));
#endif
#else
        // Explicit shaft command map, no engine or mechanical brake model.
        command_torque=500*driver.m_throttle-250*driver.m_braking;
#endif
#endif
        if (powered) drive->SetAppliedLoad(command_torque);
        double modulation = step <= 16 ? 0. : step <= 48 ? .125 : step <= 128 ? 1. : 0.;
        double pre_angle = 0;
        if (locking) {
            lock->SetModulation(modulation);
            pre_angle = lock->GetSlippage();
        }
#endif
        sys.ForceUpdate();  // Refresh the prescribed rack position before the solve.
        if (!sys.DoStepDynamics(dt)) throw std::runtime_error("integration failed");
        auto vec = [](const ChVector3d& p) { std::cout << ',' << p.x() << ',' << p.y() << ',' << p.z(); };
#ifdef LANE_TEST
#ifdef RAMP_TEST
        if (!changed && step%10 && step!=111 && step!=112 && step!=201 && step!=202) continue;
#elif defined(STOP_TEST)
        if (step>4 && step%20 && step!=250 && step!=251 && step!=252 && step!=901 && step!=902) continue;
#else
        if (step>4 && step%40 && step!=2001 && step!=2002 && step!=2401) continue;
#endif
        auto& frame=driver.m_vehicle.frame;
        std::cout << step << ',' << sys.GetChTime() << ',' << driver.m_target_speed
                  << ',' << Vdot(frame.GetPosDt(),frame.GetRotMat().GetAxisX()) << ',' << input
                  << ',' << driver.m_throttle << ',' << driver.m_braking;
        vec(driver.m_vehicle.time<driver.m_zero_duration ? VNULL : driver.m_steering_controller->GetSentinelLocation());
        vec(driver.m_vehicle.time<driver.m_zero_duration ? VNULL : driver.m_steering_controller->GetTargetLocation());
        std::cout << ',' << chassis->TransformPointParentToLocal(rack->GetPos()).y();
        vec(chassis->GetPos());
        auto q=chassis->GetRot();
        std::cout << ',' << q.e0() << ',' << q.e1() << ',' << q.e2() << ',' << q.e3();
        vec(chassis->GetPosDt());
        vec(chassis->GetAngVelParent());
        std::cout << ',' << gears->GetCurrentGear() << ',' << gears->GetOutputMotorshaftSpeed()
                  << ',' << engine->GetOutputMotorshaftTorque() << ',' << command_torque << ',' << drive->GetPosDt();
        for (int i=0;i<4;++i) {
            std::cout << ',' << sides[i].shaft->GetPosDt() << ',' << brakes[i]->GetBrakeTorque();
            vec(sides[i].load.force);
#ifdef STOP_TEST
            const auto b=sides[i].tire->Bristles();
            std::cout << ',' << sides[i].brake->Locked() << ',' << sides[i].brake->GetBrakeSpeed()
                      << ',' << b.x() << ',' << b.y();
#ifdef RAMP_TEST
            auto& s=sides[i];
            // The shaft multiplier is the negative of the applied shaft
            // torque. Both shaft and spindle use the same -Y constraint row.
            double shaft=-s.coupling->GetTorqueReactionOnShaft();
            double hub=s.wheel->GetInertiaXX().y()*(s.wheel->GetAngVelLocal().y()-s.incoming_spin)/dt
                       -Vdot(s.load.moment,s.incoming_axis)-shaft;
            // ChTire can reuse the previous contact frame while airborne.
            // Record the nominal slip only when there is a geometric patch.
            std::cout << ',' << s.touching << ',' << (s.touching ? static_cast<ChTire&>(*s.tire).GetDeflection() : 0.)
                      << ',' << s.tire->GetRadius() << ',' << (s.touching ? s.tire->GetLongitudinalSlip() : 0.)
                      << ',' << s.tire->GetLongitudinalSlip_internal() << ',' << s.shock->GetLength()
                      << ',' << s.shock->GetForce() << ',' << s.wheel->GetPos().z()
                      << ',' << shaft << ',' << hub;
#endif
#endif
        }
        std::cout << '\n';
#elif defined(FEEDBACK_TEST)
        auto dir = chassis->GetRotMat().GetAxisX();
        std::cout << step << ',' << sys.GetChTime() << ',' << input << ',' << next_input
                  << ',' << pid.Error() << ',' << pid.Derivative() << ',' << pid.Integral() << ',' << raw;
        vec(pid.GetSentinelLocation());
        vec(pid.GetTargetLocation());
        std::cout << ',' << speed << ',' << lateral << ',' << mean_speed << ',' << filtered_accel
                  << ',' << angle << ',' << rate
                  << ',' << chassis->TransformPointParentToLocal(rack->GetPos()).y()
                  << ',' << std::atan2(dir.y(), dir.x()) << ',' << chassis->GetAngVelParent().z();
        for (const auto& s : sides) vec(s.load.force);
        std::cout << '\n';
        continue;
#else
#ifdef DRIVER_TEST
        if (step>6 && step%8 && step!=81 && step!=82 && step!=121) continue;
#else
        if (!locking && step != 1 && step % 8) continue;
#endif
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
#ifdef ROAD_TEST
        if (powered) {
            // GetSpindleTorque uses the opposite of each half-shaft torque.
            auto left = -diff->GetReaction2() - lock->GetReaction1();
            auto right = -diff->GetTorqueReactionOn3() - lock->GetReaction2();
            std::cout << ',' << command_torque << ',' << drive->GetPosDt()
                      << ',' << bevel->GetReaction1() << ',' << bevel->GetReaction2();
            vec(bevel->GetTorqueReactionOnBody());
            std::cout << ',' << box->GetPosDt() << ',' << left << ',' << right
                      << ',' << -box->GetPosDt()*diff->GetReaction1()
                      << ',' << -left*sides[2].shaft->GetPosDt() << ',' << -right*sides[3].shaft->GetPosDt()
                      << ',' << -lock->GetReaction1()*lock->GetSlippageDt();
            if (locking) {
                lock_work += lock->GetReaction1() * (lock->GetSlippage() - pre_angle);
                std::cout << ',' << modulation << ',' << lock->IsSlipping() << ',' << lock->GetSlippage()
                          << ',' << lock->GetSlippageDt() << ',' << lock->GetReaction1() << ',' << lock_work;
            }
        }
#endif
#ifdef DRIVER_TEST
        auto& frame=driver.m_vehicle.frame;
        std::cout << ',' << driver.m_target_speed << ',' << Vdot(frame.GetPosDt(),frame.GetRotMat().GetAxisX())
                  << ',' << driver.m_throttle << ',' << driver.m_braking;
        bool hold=driver.m_vehicle.time<driver.m_zero_duration;
        vec(hold ? VNULL : driver.m_steering_controller->GetSentinelLocation());
        vec(hold ? VNULL : driver.m_steering_controller->GetTargetLocation());
#endif
        std::cout << '\n';
#endif
    }
}
CPP
flags=()
if [[ -n ${3:-} && $3 != --free ]]; then
    tire=FialaTire
    if [[ $3 == --stop || $3 == --ramp ]]; then tire=TMeasyTire; fi
    # Both tires use the core JSON helpers only. Avoid pulling in the optional
    # vehicle output and tracked model headers on a core-only installation.
    sed "s@chrono_vehicle/utils/ChVehicleUtilsJSON.h@chrono/input_output/ChUtilsJSON.h@" \
        "$root/src/chrono_vehicle/wheeled_vehicle/tire/$tire.cpp" > "$tmp/$tire.cpp"
    flags=(-DROAD_TEST -ffunction-sections -fdata-sections -Wl,--gc-sections)
fi
if [[ ${3:-} == --feedback ]]; then
    mkdir -p "$tmp/chrono_vehicle"
    sed '/^@CHRONO_/d' "$root/src/chrono_vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
    flags+=(-DFEEDBACK_TEST -I"$tmp" -I"$root/src/chrono/collision/bullet"
            "$root/src/chrono_vehicle/utils/ChSteeringController.cpp")
fi
if [[ ${3:-} == --driver || ${3:-} == --lane || ${3:-} == --stop || ${3:-} == --ramp ]]; then
    vehicle="$root/src/chrono_vehicle"
    mkdir -p "$tmp/chrono_vehicle"
    sed '/^@CHRONO_/d' "$vehicle/ChConfigVehicle.h.in" > "$tmp/chrono_vehicle/ChConfigVehicle.h"
    sed -n '/^void ChClosedLoopDriver::Advance(double step) {/,/^}/{
        s/^void ChClosedLoopDriver::Advance(double step) / /
        p
    }' "$vehicle/driver/ChPathFollowerDriver.cpp" > "$tmp/advance.inc"
    flags+=(-DDRIVER_TEST -I"$tmp" -I"$root/src/chrono/collision/bullet"
        "$vehicle/utils/ChSteeringController.cpp" "$vehicle/utils/ChSpeedController.cpp")
fi
if [[ ${3:-} == --lane || ${3:-} == --stop || ${3:-} == --ramp ]]; then flags+=(-DLANE_TEST); fi
if [[ ${3:-} == --stop || ${3:-} == --ramp ]]; then flags+=(-DSTOP_TEST); fi
if [[ ${3:-} == --ramp ]]; then flags+=(-DRAMP_TEST); fi
"${CXX:-$compiler}" "${flags[@]}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
data="$root/data/vehicle/hmmwv"
parts=("$data/steering/HMMWV_RackPinion.json" "$data/suspension/HMMWV_DoubleWishboneReducedFront.json" "$data/wheel/HMMWV_Wheel.json")
if [[ -n ${3:-} && $3 != --free ]]; then
    parts+=("$data/suspension/HMMWV_DoubleWishboneReducedRear.json" "$data/chassis/HMMWV_Chassis.json" .05 "$data/tire/HMMWV_$tire.json")
    if [[ $3 == --feedback ]]; then
        "$tmp/reference" "${parts[@]}" > "$out/cpp.csv"
    elif [[ $3 == --lane || $3 == --stop || $3 == --ramp ]]; then
        "$tmp/reference" "${parts[@]}" "$data/driveline/HMMWV_Driveline2WD.json" \
            "$data/powertrain/HMMWV_EngineSimpleMap.json" "$data/powertrain/HMMWV_AutomaticTransmissionSimpleMap.json" \
            "$data/brake/HMMWV_BrakeSimple_Front.json" "$data/brake/HMMWV_BrakeSimple_Rear.json" > "$out/${3#--}.csv"
    elif [[ $3 == --driver ]]; then
        "$tmp/reference" "${parts[@]}" "$data/driveline/HMMWV_Driveline2WD.json" > "$out/driver.csv"
    elif [[ $3 == --locking ]]; then
        "$tmp/reference" "${parts[@]}" "$data/driveline/HMMWV_Driveline2WD.json" --locking > "$out/locking.csv"
    elif [[ $3 == --powered ]]; then
        "$tmp/reference" "${parts[@]}" "$data/driveline/HMMWV_Driveline2WD.json" > "$out/powered.csv"
    else
        "$tmp/reference" "${parts[@]}" > "$out/road.csv"
    fi
elif [[ ${3:-} == --free ]]; then
    parts+=("$data/suspension/HMMWV_DoubleWishboneReducedRear.json" "$data/chassis/HMMWV_Chassis.json")
    "$tmp/reference" "${parts[@]}" .05 > "$out/free.csv"
    "$tmp/reference" "${parts[@]}" .08 > "$out/limited.csv"
else
    "$tmp/reference" "${parts[@]}" > "$out/cpp.csv"
fi
