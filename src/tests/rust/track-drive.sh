#!/usr/bin/env bash
# Usage: bash track-drive.sh BUILD OUT
# C++ M113 single-pin rigs. Reuse the actual ChTrackAssemblySinglePin
# assembly fixture and the original analytic callback, with the gear,
# shaft constraint and pin joints used by ChSprocket and ChTrackShoeSinglePin.
# No bending springs. The first two runs use a fixed chassis.
# Pass --wheels as third argument to generate only wheels.csv on locked arms.
# Pass --suspension for suspension.csv with dynamic arm and idler carriers.
# Pass --brakes for brakes.csv with dynamic carriers and the simple driveline.
# Pass --powertrain for powertrain.csv, including automatic shifts and differential disconnect.
# Pass --bds for bds.csv with the BDS shafts driveline and shaft brakes.
# cpp.csv uses a free chain without gravity or terrain.
# Output side,step,time,count,shaft speed,gear angle,gear speed,gear force xz,
# gear torque y,chassis force xz,then for each sampled shoe (0,1,4,last)
# position xz,velocity xz,angular speed y,contact force xz,pin tension norm.
# belt.csv adds gravity and ChTrackAssembly::Synchronize terrain loads.
# Same first 44 fields, sampling shoes 0,42,49,56. Then belt Z, velocity XZ,
# friction, loaded shoes, total terrain force XZ, total moment Y about origin,
# and application point XZ, force XZ and moment Y on shoes 42,49,56.
# pair.csv mounts both chains on a moving planar chassis. Fields step, time,
# total contacts, chassis COM XZ, pitch, velocity XZ, pitch rate. Per side:
# shaft load, belt height, velocity XZ, mu, active shoes, belt force XZ, sprocket
# contacts, gear center XZ, velocity XZ, angle, speed, shaft speed, gear force XZ,
# torque Y about incoming gear center, bearing reaction XZ. For shoes 0 and 49:
# position XZ, velocity XZ, speed Y, tension.
# wheels.csv uses the same first 75 columns (including total sprocket-only count).
# Append, for each side, five road wheels then the idler. Per wheel: contacts,
# position XZ, velocity XZ, angle, speed, force XZ, torque Y about incoming
# center, chassis bearing reaction XZ.
# suspension.csv follows wheels.csv but the bearing reaction acts on each
# carrier. Append per carrier: XZ position and velocity, pitch from initial
# orientation and speed, torsion spring torque, shock or tensioner length,
# extension rate and force, pivot or prismatic reaction XZ on the chassis.
# brakes.csv follows suspension.csv, adding the input drive torque, steering,
# braking, gyration switch, incoming signed mean shaft speed, then per side
# the incoming gear speed, drive torque on the gear and brake torque on
# the chassis about +Y. Column 9 and 42 are shaft loads excluding brakes.
# bds.csv follows suspension.csv. Both external shaft loads are zero.
# Append torque, steering, service brake, lock demand, drive and box
# angle/speed pairs, gearbox reaction on chassis Y, differential output
# torque per gear, then modulation, slipping flag and reaction on shaft 1
# for the lock, left and right brake clutches, respectively.
# powertrain.csv starts at 44 rad/s on each gear and appends throttle,
# requested mode, gear, ratio, engine speed, engine torque, transmission
# motor speed, next driveshaft torque and disconnect flag after the BDS columns.
# The archived powertrain.csv is historical from step 49, where the driveline disconnects: the
# C++ before #989 kept the last differential torque and the driveshaft load. It now gives zero
# for both, so those rows of a new file differ. Rust replays the archived rows with
# disconnect_bds_compiled.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
vehicle="$root/src/chrono_vehicle/tracked_vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/track-drive.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <vector>
#include "chrono/core/ChRotation.h"
#include "chrono/physics/ChBody.h"
#include "chrono/physics/ChContactContainerSMC.h"
#include "chrono/physics/ChContactSMC.h"
#include "chrono/physics/ChLoadContainer.h"
#include "chrono/physics/ChLoadsBody.h"
#include "chrono_vehicle/ChSubsysDefs.h"
#include "chrono/physics/ChJoint.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChLinkLockBrake.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChShaftsClutch.h"
#include "chrono/physics/ChShaftsPlanetary.h"
#include "chrono/physics/ChShaftsGearboxAngled.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
#include "chrono/multicore_math/utility.h"
using namespace chrono;
using chrono::vehicle::TerrainForces;
using chrono::vehicle::DriverInputs;
using chrono::vehicle::VehicleSide;
using chrono::vehicle::LEFT;
using chrono::vehicle::RIGHT;

// Let the external terrain use the upcoming solver step even on the first call.
struct Rig : ChSystemSMC {
    explicit Rig(double dt) { step=dt; }
};

auto material(float friction) {
    ChContactMaterialData data;
    data.mu = friction;
    data.cr = .75f;
    data.Y = 1e9f;
    return data.CreateMaterial(ChContactMethod::SMC);
}
struct ChSprocketSinglePin {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    std::shared_ptr<ChLinkLockRevolute> hub;
    std::shared_ptr<ChShaft> m_axle;
    auto GetAxle() {return m_axle;}
    auto GetRevolute() {return hub;}
    auto GetGearBody() {return body;}
    auto GetContactMaterial() {return material(.4f);}
};
struct ChTrackShoeSinglePin {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    auto GetShoeBody() {return body;}
    auto GetSprocketContactMaterial() {return material(.8f);}
};
// Thin adapters for the original Vehicle methods below. In the rigs without
// braking, keep the link detached, with zero requested brake torque.
struct ChChassis {
    std::shared_ptr<ChBody> body;
    auto GetSystem(){return body->GetSystem();}
    auto GetBody(){return body;}
};
using ChSprocket = ChSprocketSinglePin;
struct Brake {
    virtual void Synchronize(double, double) = 0;
};
struct ChTrackBrakeSimple : Brake {
    int m_obj_tag = 0;
    double m_braking = 0;
    std::shared_ptr<ChLinkLockBrake> m_brake = std::make_shared<ChLinkLockBrake>();
    void Construct(std::shared_ptr<ChChassis>, std::shared_ptr<ChSprocket>);
    void Synchronize(double, double);
    // M113_BrakeSimple.h
    double GetMaxBrakingTorque() { return 10000.; }
};
struct ChTrackBrakeShafts : Brake {
    std::string m_name = "brake";
    int m_obj_tag = 0;
    double m_braking = 0;
    std::shared_ptr<ChShaft> m_shaft;
    std::shared_ptr<ChShaftsClutch> m_clutch;
    void Construct(std::shared_ptr<ChChassis>, std::shared_ptr<ChSprocket>);
    void Synchronize(double, double);
    // M113_BrakeShafts.h
    double GetShaftInertia() { return .4; }
    double GetMaxBrakingTorque() { return 10000.; }
};
struct ChPart { void Initialize() {} };
struct ChDrivelineTV : ChPart {
    void CombineDriverInputs(const DriverInputs&, double&, double&);
};
struct ChSimpleTrackDriveline : ChDrivelineTV {
    std::shared_ptr<ChShaft> m_shaft_left, m_shaft_right;
    bool m_connected = true;
    bool m_gyration_mode = false;
    double m_driveshaft_speed = 0;
    // M113_SimpleDriveline.cpp
    double GetDifferentialMaxBias() const { return 1.; }
    void Synchronize(double, const DriverInputs&, double);
    double GetSprocketTorque(VehicleSide) const;
    double GetSprocketSpeed(VehicleSide) const;
};
struct ChTrackAssembly {
    std::vector<std::shared_ptr<ChLoadBodyForce>> m_shoe_terrain_forces;
    std::vector<std::shared_ptr<ChLoadBodyTorque>> m_shoe_terrain_torques;
    std::shared_ptr<Brake> m_brake = std::make_shared<ChTrackBrakeSimple>();
    void Synchronize(double, double);
    void Synchronize(double,double,const TerrainForces&);
    auto GetSprocket() {return gear;}
    auto GetTrackShoe(size_t i) {return shoes.at(i);}
    size_t GetNumTrackShoes() {return shoes.size();}
    std::shared_ptr<ChSprocketSinglePin> gear = std::make_shared<ChSprocketSinglePin>();
    std::vector<std::shared_ptr<ChTrackShoeSinglePin>> shoes;
};
struct ChTrackDrivelineBDS : ChDrivelineTV {
    std::shared_ptr<ChShaft> m_driveshaft, m_differentialbox;
    std::shared_ptr<ChShaftsClutch> m_clutch;
    std::shared_ptr<ChShaftsGearboxAngled> m_conicalgear;
    std::shared_ptr<ChShaftsPlanetary> m_differential;
    bool m_connected = true;
    // M113_DrivelineBDS.cpp
    ChVector3d m_dir_motor_block = VECT_X, m_dir_axle = VECT_Y;
    double GetDriveshaftInertia() const {return .5;}
    double GetDifferentialBoxInertia() const {return .6;}
    double GetConicalGearRatio() const {return .5;}
    double GetDifferentialLockingLimit() const {return 100;}
    void Initialize(std::shared_ptr<ChChassis>,std::shared_ptr<ChTrackAssembly>,std::shared_ptr<ChTrackAssembly>);
    void Synchronize(double, const DriverInputs&, double);
    void LockDifferential(bool);
    void CombineDriverInputs(const DriverInputs&, double&, double&);
    double GetSprocketTorque(VehicleSide) const;
    void Disconnect();
    double GetOutputDriveshaftSpeed() const { return m_driveshaft->GetPosDt(); }
};

// The hardcoded M113 engine is intentionally different from EngineSimple.json.
// Preserve the lag of BOTH the assembly sync and vehicle sync in --powertrain.
struct ChEngine : ChPart {
    void Initialize(std::shared_ptr<ChChassis>) {}
};
struct ChEngineSimple : ChEngine {
    double m_motor_speed=0, m_motor_torque=0, m_critical_speed=1e4;
    virtual double GetMaxTorque() const=0;
    virtual double GetMaxPower() const=0;
    virtual double GetMaxSpeed() const=0;
    double GetOutputMotorshaftTorque() const {return m_motor_torque;}
    void Initialize(std::shared_ptr<ChChassis>);
    void Synchronize(double,const DriverInputs&,double);
};
struct M113_EngineSimple : ChEngineSimple {
    static const double m_max_torque, m_max_power, m_max_speed;
    double GetMaxTorque() const override {return m_max_torque;}
    double GetMaxPower() const override {return m_max_power;}
    double GetMaxSpeed() const override {return m_max_speed;}
};
struct ChTransmission : ChPart {
    std::vector<double> m_gear_ratios;
    int m_current_gear=-1;
    double m_current_gear_ratio=1e20;
    virtual void SetGearRatios(std::vector<double>&,double&)=0;
    void Initialize(std::shared_ptr<ChChassis>);
    void SetGear(int);
    int GetMaxGear() const {return (int)m_gear_ratios.size()-1;}
    void OnGearShift(){}
    void OnNeutralShift(){}
};
struct ChAutomaticTransmission : ChTransmission {
    enum class DriveMode {NEUTRAL=0,FORWARD=1,REVERSE=-1};
    enum class ShiftMode {AUTOMATIC,MANUAL};
    DriveMode m_drive_mode=DriveMode::FORWARD;
    ShiftMode m_shift_mode=ShiftMode::AUTOMATIC;
    void SetDriveMode(DriveMode);
};
struct ChAutomaticTransmissionSimpleMap : ChAutomaticTransmission {
    std::vector<std::pair<double,double>> m_shift_points;
    double m_motorshaft_speed=0, m_driveshaft_torque=0;
    virtual void SetShiftPoints(std::vector<std::pair<double,double>>&)=0;
    void Initialize(std::shared_ptr<ChChassis>);
    double GetOutputMotorshaftSpeed() const {return m_motorshaft_speed;}
    void Synchronize(double,const DriverInputs&,double,double);
};
struct M113_AutomaticTransmissionSimpleMap : ChAutomaticTransmissionSimpleMap {
    void SetShiftPoints(std::vector<std::pair<double,double>>&) override;
    void SetGearRatios(std::vector<double>&,double&) override;
};
struct ChPowertrainAssembly {
    std::shared_ptr<M113_EngineSimple> m_engine=std::make_shared<M113_EngineSimple>();
    std::shared_ptr<M113_AutomaticTransmissionSimpleMap> m_transmission=std::make_shared<M113_AutomaticTransmissionSimpleMap>();
    void Initialize(std::shared_ptr<ChChassis>);
    void Synchronize(double,const DriverInputs&,double);
    double GetOutputTorque() const {return m_transmission->m_driveshaft_torque;}
};
CPP
sed -n '/^const double M113_EngineSimple::/p' \
    "$root/src/chrono_models/vehicle/m113/powertrain/M113_EngineSimple.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChEngineSimple::Initialize(/,/^}/p; /^void ChEngineSimple::Synchronize(/,/^}/p' \
    "$vehicle/../powertrain/ChEngineSimple.cpp" >> "$tmp/reference.cpp"
sed -n '/^const double rpm2rads/p; /^void M113_AutomaticTransmissionSimpleMap::Set/,/^}/p' \
    "$root/src/chrono_models/vehicle/m113/powertrain/M113_AutomaticTransmissionSimpleMap.cpp" >> "$tmp/reference.cpp"
sed -n '/^#define CHRONO_NEUTRAL_GEAR_RATIO/p; /^void ChTransmission::Initialize(/,/^}/p;
    /^void ChTransmission::SetGear(/,/^}/p; /^void ChAutomaticTransmission::SetDriveMode(/,/^}/p' \
    "$vehicle/../ChTransmission.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChAutomaticTransmissionSimpleMap::Initialize(/,/^}/p;
    /^void ChAutomaticTransmissionSimpleMap::Synchronize(/,/^}/p' \
    "$vehicle/../powertrain/ChAutomaticTransmissionSimpleMap.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChPowertrainAssembly::Initialize(/,/^}/p; /^void ChPowertrainAssembly::Synchronize(/,/^}/p' \
    "$vehicle/../ChPowertrainAssembly.cpp" >> "$tmp/reference.cpp"
echo 'void powered_sync(ChPowertrainAssembly* m_powertrain_assembly,ChTrackDrivelineBDS* m_driveline,
                       double time,const DriverInputs& driver_inputs){' >> "$tmp/reference.cpp"
# Start just after the two shoe-load synchronizations, end before connectors.
sed -n '/^void ChTrackedVehicle::Synchronize(.*shoe_forces_left/,/^}/{
    /double powertrain_torque =/,/m_driveline->Synchronize(time, driver_inputs, powertrain_torque);/p
}' "$vehicle/ChTrackedVehicle.cpp" >> "$tmp/reference.cpp"
echo '}' >> "$tmp/reference.cpp"
sed -n '/^void ChTrackBrakeShafts::Construct(/,/^}/p; /^void ChTrackBrakeShafts::Synchronize(/,/^}/p' \
    "$vehicle/brake/ChTrackBrakeShafts.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChTrackDrivelineBDS::Initialize(/,/^}/p; /^void ChTrackDrivelineBDS::Synchronize(/,/^}/p;
    /^void ChTrackDrivelineBDS::LockDifferential(/,/^}/p; /^void ChTrackDrivelineBDS::CombineDriverInputs(/,/^}/p;
    /^void ChTrackDrivelineBDS::Disconnect(/,/^}/p; /^double ChTrackDrivelineBDS::GetSprocketTorque(/,/^}/p' "$vehicle/driveline/ChTrackDrivelineBDS.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChTrackBrakeSimple::Construct(/,/^}/p; /^void ChTrackBrakeSimple::Synchronize(/,/^}/p' \
    "$vehicle/brake/ChTrackBrakeSimple.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChDrivelineTV::CombineDriverInputs(/,/^}/p' "$vehicle/ChDrivelineTV.cpp" >> "$tmp/reference.cpp"
sed -n '/^static void differentialSplit(/,/^}/p; /^void ChSimpleTrackDriveline::Synchronize(/,/^}/p;
    /^double ChSimpleTrackDriveline::GetSprocket/,/^}/p' "$vehicle/driveline/ChSimpleTrackDriveline.cpp" >> "$tmp/reference.cpp"
sed -n '/^void ChTrackAssembly::Synchronize(/,/^}/p' \
    "$vehicle/ChTrackAssembly.cpp" >> "$tmp/reference.cpp"
sed -n '/^class SprocketSinglePinContactCB :/,/^ChSprocketSinglePin::ChSprocketSinglePin(/{ /^ChSprocketSinglePin::ChSprocketSinglePin(/!p; }' \
    "$vehicle/sprocket/ChSprocketSinglePin.cpp" >> "$tmp/reference.cpp"
# Extract the original double-precision PRIMS test with its dependencies.
echo 'namespace chrono {' >> "$tmp/reference.cpp"
sed -n '/^inline uint snap_to_box(/,/^}/p' \
    "$root/src/chrono/collision/multicore/ChCollisionUtils.h" >> "$tmp/reference.cpp"
sed -n '/^static real edge_radius/p; /^bool box_sphere(/,/^}/p' \
    "$root/src/chrono/collision/multicore/ChNarrowphasePRIMS.cpp" >> "$tmp/reference.cpp"
echo '} // namespace chrono' >> "$tmp/reference.cpp"
# Actual M113 spring, shock and tensioner force functors.
m113="$root/src/chrono_models/vehicle/m113"
sed -n '/^class M113_SpringTorque :/,/^};/p; /^class M113_ShockForce :/,/^};/p' \
    "$m113/M113_Suspension.cpp" >> "$tmp/reference.cpp"
sed -n '/^class M113_TensionerForce :/,/^};/p' "$m113/M113_Idler.cpp" >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'
void xz(ChVector3d p) { std::cout << ',' << p.x() << ',' << p.z(); }
// External terrain. Sample four corners of the M113 lower pad (0.11 by
// 0.19 by 0.03 m centered at local z=-0.015) on a moving horizontal belt.
// Use Chrono's Hertz law with a 1 kg support contact mass and 0.1 m radius.
// This explicit force exchange does not use a Bullet pad collision shape.
TerrainForces belt_loads(ChTrackAssembly& track, ChSystemSMC& sys, double height,
                         ChVector3d velocity, float mu) {
    auto pad_material=[](float friction){
        auto m=std::make_shared<ChContactMaterialSMC>();
        m->SetYoungModulus(1e7f);
        m->SetFriction(friction);
        m->SetRestitution(.75f);
        return m;
    };
    ChContactMaterialCompositionStrategy strategy;
    ChContactMaterialCompositeSMC mat(&strategy,pad_material(mu),pad_material(.8f));
    ChDefaultContactForceTorqueSMC smc;
    TerrainForces loads(track.GetNumTrackShoes());
    for (size_t i=0;i<loads.size();i++) {
        auto& load=loads[i];
        auto shoe=track.GetTrackShoe(i)->GetShoeBody();
        load.point=shoe->TransformPointLocalToParent({0,0,-.03});
        for(double x:{-.055,.055}) for(double y:{-.095,.095}) {
            ChVector3d corner(x,y,-.03);
            auto p=shoe->TransformPointLocalToParent(corner);
            if (p.x()< -3.055 || p.x()> -.92 || p.z()>=height) continue;
            auto v=shoe->PointSpeedLocalToParent(corner);
            auto result=smc.CalculateForceTorque(sys,VECT_Z,{p.x(),p.y(),height},p,
                            velocity,v,mat,height-p.z(),.1,1.,shoe->GetMass(),nullptr,shoe.get());
            load.force+=result.force;
            load.moment+=Vcross(p-load.point,result.force);
        }
    }
    return loads;
}

struct Chain {
    ChTrackAssembly track;
    std::shared_ptr<ChLinkLockRevolute> bearing;
    std::shared_ptr<ChShaft> axle;
    std::vector<std::shared_ptr<ChJoint>> pins;
};

void mount_side(Chain& chain, Rig& sys, const std::shared_ptr<ChBody>& chassis,
                int side, const char* file, bool belt) {
    auto& track=chain.track;
    auto& pins=chain.pins;
    auto add = [&](std::shared_ptr<ChBody> body) {
        body->AddCollisionModel(std::make_shared<ChCollisionModel>());
        body->EnableCollision(true);
        sys.AddBody(body);
    };
    ChVector3d mount(0, side ? -1.0795 : 1.0795, 0);
    auto gear = track.gear->body;
    gear->SetMass(27.68);
    gear->SetInertiaXX({.646,.883,.646});
    gear->SetPos(mount);
    gear->SetRot(QuatFromAngleY(.055));
    gear->SetAngVelLocal({0,8,0});
    add(gear);
    auto bearing = chain.bearing = std::make_shared<ChLinkLockRevolute>();
    bearing->Initialize(chassis,gear,ChFramed(mount,QuatFromAngleX(CH_PI_2)));
    sys.AddLink(bearing);
    auto axle = chain.axle = std::make_shared<ChShaft>();
    track.gear->hub = bearing;
    track.gear->m_axle = axle;
    axle->SetInertia(.4);
    axle->SetPosDt(-8);
    sys.AddShaft(axle);
    auto spindle = std::make_shared<ChShaftBodyRotation>();
    spindle->Initialize(axle,gear,ChVector3d(0,-1,0));
    sys.Add(spindle);

    std::ifstream csv(file);
    std::string line;
    while (std::getline(csv,line)) {
        std::replace(line.begin(),line.end(),',',' ');
        std::istringstream row(line);
        int model,id;
        double x,y,z,w,a,b,c;
        if (!(row >> model >> id >> x >> y >> z >> w >> a >> b >> c))
            throw std::runtime_error("bad assembly row");
        if (model!=side) continue;
        if (id!=track.GetNumTrackShoes()) throw std::runtime_error("bad index");
        track.shoes.push_back(std::make_shared<ChTrackShoeSinglePin>());
        auto shoe=track.shoes.back()->body;
        shoe->SetPos({x,y,z});
        shoe->SetRot({w,a,b,c});
        shoe->SetMass(18.02);
        shoe->SetInertiaXX({.22,.04,.25});
        add(shoe);
    }
    auto n=track.GetNumTrackShoes();
    if (n!=63+side) throw std::runtime_error("bad chain");
    for (size_t i=0; i<n; ++i) {
        auto shoe=track.shoes[i]->body;
        auto next=track.shoes[(i+1)%n]->body;
        auto p=shoe->TransformPointLocalToParent({.077,0,0});
        auto q=shoe->GetRot()*QuatFromAngleX(CH_PI_2);
        auto type=ChJoint::Type::REVOLUTE;
        if (i==0) {type=ChJoint::Type::SPHERICAL; q=QUNIT;}
        if (i==1) {type=ChJoint::Type::UNIVERSAL; q=shoe->GetRot()*QuatFromAngleY(-CH_PI_2);}
        pins.push_back(std::make_shared<ChJoint>(type,"pin",next,shoe,ChFramed(p,q)));
        sys.AddLink(pins.back()->GetAsLink());
    }
    sys.RegisterCustomCollisionCallback(std::make_shared<SprocketSinglePinContactCB>(
        &track,.005,10,.2605,.3,.089,.225,.0535,-.061,.015,true,.02,ChVector3d(.045,0,.0375)));
    if (belt) {
        auto terrain=std::make_shared<ChLoadContainer>();
        for (auto& s:track.shoes) {
            auto f=std::make_shared<ChLoadBodyForce>(s->body,VNULL,false,VNULL,false);
            auto t=std::make_shared<ChLoadBodyTorque>(s->body,VNULL,false);
            track.m_shoe_terrain_forces.push_back(f);
            track.m_shoe_terrain_torques.push_back(t);
            terrain->Add(f);
            terrain->Add(t);
        }
        sys.Add(terrain);
    }
}

void run(int side, const char* file, bool belt) {
    constexpr double dt=.000125;
    Rig sys(dt);
    sys.SetSolver(std::make_shared<ChSolverSparseLU>());
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(belt ? ChVector3d(0,0,-9.81) : VNULL);
    auto chassis = std::make_shared<ChBody>();
    chassis->SetFixed(true);
    sys.AddBody(chassis);
    Chain chain;
    mount_side(chain,sys,chassis,side,file,belt);
    auto& track=chain.track;
    auto& pins=chain.pins;
    auto gear=track.gear->body;
    auto axle=chain.axle;
    auto bearing=chain.bearing;
    auto n=track.GetNumTrackShoes();
    const double shaft_load=side ? 120 : 600;
    double height=side ? -.6058 : -.5828;
    auto ids=belt ? std::array<size_t,4>{0,42,49,56} : std::array<size_t,4>{0,1,4,n-1};
    for (int step=1; step<=(belt ? 64 : 24); ++step) {
        ChVector3d velocity=step<=32 ? ChVector3d(-1.2,0,.4) : ChVector3d(.85,0,-.55);
        float mu=step<=32 ? .4f : .925f;
        TerrainForces loads;
        if (belt) {
            loads=belt_loads(track,sys,height,velocity,mu);
            track.Synchronize(sys.GetChTime(),0.,loads);
            // ChLoadCustom consumes cached generalized loads. Flag the system
            // after modifying force/application point to use this step's data.
            sys.ForceUpdate();
        }
        axle->SetAppliedLoad(shaft_load);
        sys.DoStepDynamics(dt);
        sys.GetContactContainer()->ComputeContactForces();
        auto q=gear->GetRot();
        std::cout << side << ',' << step << ',' << sys.GetChTime() << ',' << sys.GetNumContacts()
                  << ',' << axle->GetPosDt() << ',' << 2*std::atan2(q.e2(),q.e0())
                  << ',' << gear->GetAngVelLocal().y();
        xz(gear->GetContactForce());
        std::cout << ',' << gear->GetContactTorque().y();
        xz(bearing->GetFrame1Abs().TransformDirectionLocalToParent(bearing->GetReaction1().force));
        for (size_t i : ids) {
            auto shoe=track.shoes[i]->body;
            xz(shoe->GetPos());
            xz(shoe->GetPosDt());
            std::cout << ',' << shoe->GetAngVelLocal().y();
            xz(shoe->GetContactForce());
            std::cout << ',' << pins[i]->GetForce().Length();
        }
        if (belt) {
            std::cout << ',' << height;
            xz(velocity);
            int active=0;
            ChVector3d sum=VNULL;
            double torque=0;
            for (auto& load:loads) {
                if (load.force.z()>0) ++active;
                sum+=load.force;
                torque+=(load.moment+Vcross(load.point,load.force)).y();
            }
            std::cout << ',' << mu << ',' << active;
            xz(sum);
            std::cout << ',' << torque;
            for (size_t i:{42,49,56}) {
                xz(loads.at(i).point);
                xz(loads.at(i).force);
                std::cout << ',' << loads.at(i).moment.y();
            }
            height+=dt*velocity.z();
        }
        std::cout << '\n';
    }
    if (!belt && (sys.GetNumContacts()!=6 || axle->GetPosDt()<=0)) throw std::runtime_error("no reversal");
}
// ChTranslationalDamperSuspension::Construct and ChTranslationalIdler::Construct
// in nominal pose. The carrier body's initial rotation defines its local inertia.
struct Carrier {
    std::shared_ptr<ChBody> body;
    std::shared_ptr<ChLinkLock> joint;
    std::shared_ptr<ChLinkRSDA> spring;
    std::shared_ptr<ChLinkTSDA> axial;
    ChQuaterniond initial;
    void mount(Rig& sys, const std::shared_ptr<ChBody>& chassis, ChVector3d base, int k) {
        body=std::make_shared<ChBody>();
        double sign=base.y()>0 ? 1 : -1;
        if(k==5){
            body->SetMass(10.);
            body->SetInertiaXX({.04,.04,.04});
            body->SetPos(base+ChVector3d(0,-.1*sign,0));
            sys.AddBody(body);
            auto guide=std::make_shared<ChLinkLockPrismatic>();
            auto anchor=base+ChVector3d(0,-.2*sign,0);
            guide->Initialize(chassis,body,ChFramed(anchor,QuatFromAngleY(CH_PI_2)));
            joint=guide;
            sys.AddLink(joint);
            axial=std::make_shared<ChLinkTSDA>();
            axial->Initialize(chassis,body,false,anchor+ChVector3d(.5,0,0),anchor);
            axial->RegisterForceFunctor(std::make_shared<M113_TensionerForce>(1e6,1.4e4,2e4));
            axial->SetRestLength(.75);
            sys.AddLink(axial);
        } else {
            auto p=[&](double x,double z){return base+ChVector3d(x,-.12*sign,z);};
            ChVector3d u=(p(0,0)-p(.288,.134)).GetNormalized();
            ChVector3d w=Vcross(u,VECT_Y).GetNormalized();
            ChMatrix33<> rot;
            rot.SetFromDirectionAxes(u,Vcross(w,u),w);
            body->SetMass(75.26);
            body->SetInertiaXX({.37,.77,.77});
            body->SetPos(p(.144,.067));
            body->SetRot(rot);
            sys.AddBody(body);
            auto pivot=ChFramed(p(.288,.134),QuatFromAngleX(-CH_PI_2));
            auto bearing=std::make_shared<ChLinkLockRevolute>();
            bearing->Initialize(chassis,body,pivot);
            joint=bearing;
            sys.AddLink(joint);
            spring=std::make_shared<ChLinkRSDA>();
            spring->Initialize(chassis,body,pivot);
            spring->SetRestAngle(0.);
            spring->RegisterTorqueFunctor(std::make_shared<M113_SpringTorque>(2.5e4,5e2,-1e4));
            sys.AddLink(spring);
            if(k==0 || k==1 || k==4) {
                axial=std::make_shared<ChLinkTSDA>();
                axial->Initialize(chassis,body,false,p(-.3,.3),p(.184,-.106));
                axial->RegisterForceFunctor(std::make_shared<M113_ShockForce>(1e2));
                sys.AddLink(axial);
            }
        }
        initial=body->GetRot();
    }
    void report() const {
        xz(body->GetPos());
        xz(body->GetPosDt());
        auto q=body->GetRot()*initial.GetConjugate();
        std::cout << ',' << 2*std::atan2(q.e2(),q.e0()) << ',' << body->GetAngVelLocal().y()
                  << ',' << (spring ? spring->GetTorque() : 0.);
        if(axial)
            std::cout << ',' << axial->GetLength() << ',' << axial->GetVelocity() << ',' << axial->GetForce();
        else
            std::cout << ",0,0,0";
        xz(joint->GetFrame1Abs().TransformDirectionLocalToParent(joint->GetReaction1().force));
    }
};

// Two lateral bands per ChDoubleTrackWheel. Resolve the planar cross-section
// at each band's center using Chrono PRIMS against M113 box_top. Y is inside
// the box, so all directions and gaps are radial in XZ. This sampling choice
// does not use Bullet's finite cylinder contact manifold.
struct Wheels : ChSystem::CustomCollisionCallback {
    ChTrackAssembly& track;
    std::shared_ptr<ChBody> body[6];
    std::shared_ptr<ChLinkLockRevolute> bearing[6];
    Carrier carriers[6];
    int contacts[6]={};
    std::shared_ptr<ChContactMaterial> pad, rubber;
    Wheels(ChTrackAssembly& track, Rig& sys, const std::shared_ptr<ChBody>& chassis, int side, bool suspended) : track(track) {
        ChContactMaterialData m;
        m.Y=1e7f;
        m.cr=.75f;
        m.mu=.8f;
        pad=m.CreateMaterial(ChContactMethod::SMC);
        m.mu=.4f;
        rubber=m.CreateMaterial(ChContactMethod::SMC);
        const double xs[2][5]={{-.655,-1.322,-1.989,-2.656,-3.322},
                               {-.740,-1.407,-2.074,-2.740,-3.407}};
        const double y=side ? -1.0795 : 1.0795;
        for (int k=0;k<6;k++) {
            ChVector3d center(-3.95,y,-.12);
            auto parent=chassis;
            if(suspended){
                if(k<5) center=ChVector3d(xs[side][k],y,-.215);
                carriers[k].mount(sys,chassis,center,k);
                parent=carriers[k].body;
            } else if(k==5){
                center.x()-=.004;
            } else {
                const double angle = k==4 ? (side ? .03 : .02) : (side ? -.1 : -.03);
                ChVector3d pivot(.288,0,.134);
                center = ChVector3d(xs[side][k],y,-.215) + pivot - QuatFromAngleY(angle).Rotate(pivot);
            }
            auto wheel=body[k]=std::make_shared<ChBody>();
            wheel->SetMass(k==5 ? 25.76 : 35.56);
            wheel->SetInertiaXX(k==5 ? ChVector3d(.618,1.12,.618) : ChVector3d(1.14,2.16,1.14));
            wheel->SetPos(center);
            wheel->AddCollisionModel(std::make_shared<ChCollisionModel>());
            wheel->EnableCollision(true);
            sys.AddBody(wheel);
            auto link=bearing[k]=std::make_shared<ChLinkLockRevolute>();
            link->Initialize(parent,wheel,ChFramed(center,QuatFromAngleX(CH_PI_2)));
            sys.AddLink(link);
        }
    }
    void OnCustomCollision(ChSystem* sys) override {
        for(int k=0;k<6;k++){
            contacts[k]=0;
            auto wheel=body[k];
            for(auto& entry:track.shoes){
                auto shoe=entry->body;
                auto c=shoe->TransformPointLocalToParent({0,0,.015});
                if ((wheel->GetPos()-c).Length2()>.25) continue;
                for(double offset:{-.058,.058}){
                    real3 normal,p,q;
                    real gap,radius;
                    if (!box_sphere(FromChVector(c),FromChQuaternion(shoe->GetRot()),real3(.05,.09,.015),
                        FromChVector(wheel->GetPos()+ChVector3d(0,offset,0)),k==5 ? .255 : .305,
                        0.,normal,gap,p,q,radius)) continue;
                    ChCollisionInfo info;
                    info.modelA=shoe->GetCollisionModel().get();
                    info.modelB=wheel->GetCollisionModel().get();
                    info.shapeA=nullptr;
                    info.shapeB=nullptr;
                    info.vN=ToChVector(normal);
                    info.vpA=ToChVector(p);
                    info.vpB=ToChVector(q);
                    info.distance=gap;
                    info.eff_radius=radius;
                    sys->GetContactContainer()->AddContact(info,pad,rubber);
                    contacts[k]++;
                }
            }
        }
    }
};
// Count sprocket contacts separately from wheel contacts and external belt loads.
struct Counts : ChContactContainer::ReportContactCallback {
    ChBody* gear[2];
    int contacts[2]={};
    bool OnReportContact(const ChVector3d&, const ChVector3d&, const ChMatrix33<>&,
                         double, double, const ChVector3d&, const ChVector3d&,
                         ChContactable* a, ChContactable* b, int) override {
        for(int i=0;i<2;i++) if(a==gear[i] || b==gear[i]) contacts[i]++;
        return true;
    }
};

void pair_run(const char* file,bool supported,bool suspended,bool driven,bool bds,bool powered) {
    constexpr double dt=.000125;
    Rig sys(dt);
    sys.SetSolver(std::make_shared<ChSolverSparseLU>());
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration({0,0,-9.81});
    auto ground=std::make_shared<ChBody>();
    ground->SetFixed(true);
    sys.AddBody(ground);
    auto chassis=std::make_shared<ChBody>();
    // M113_Chassis.cpp, centroidal frame. Restrict motion to XZ and pitch.
    chassis->SetMass(7819.24);
    chassis->SetInertiaXX({13983.08,27287.61,28805.57});
    chassis->SetPos({-2.006,0,.406});
    sys.AddBody(chassis);
    auto plane=std::make_shared<ChLinkLockPlanar>();
    plane->Initialize(chassis,ground,ChFramed(chassis->GetPos(),QuatFromAngleX(CH_PI_2)));
    sys.AddLink(plane);
    Chain chains[2];
    for(int i=0;i<2;i++) mount_side(chains[i],sys,chassis,i,file,true);
    std::shared_ptr<Wheels> wheels[2];
    if(supported) for(int i=0;i<2;i++) {
        wheels[i]=std::make_shared<Wheels>(chains[i].track,sys,chassis,i,suspended);
        sys.RegisterCustomCollisionCallback(wheels[i]);
    }
    ChPowertrainAssembly engine;
    auto trans=engine.m_transmission;
    if(powered) {
        for(auto& chain:chains) {
            chain.track.gear->body->SetAngVelLocal({0,44,0});
            chain.axle->SetPosDt(-44);
        }
    }
    ChSimpleTrackDriveline drive;
    drive.m_shaft_left=chains[0].axle;
    drive.m_shaft_right=chains[1].axle;
    ChTrackDrivelineBDS shafts;
    std::shared_ptr<ChTrackBrakeShafts> brakes_bds[2];
    std::shared_ptr<ChTrackBrakeSimple> brakes_simple[2];
    if(bds) {
        auto holder=std::make_shared<ChChassis>();
        holder->body=chassis;
        for(int i=0;i<2;i++){
            auto& track=chains[i].track;
            track.m_brake=brakes_bds[i]=std::make_shared<ChTrackBrakeShafts>();
            brakes_bds[i]->Construct(holder,track.gear);
        }
        auto side=[&](int i) {
            return std::shared_ptr<ChTrackAssembly>(&chains[i].track,[](ChTrackAssembly*){});
        };
        shafts.Initialize(holder,side(0),side(1));
        if(powered) engine.Initialize(holder);
    } else if(driven) {
        for(int i=0;i<2;i++) {
            auto& track=chains[i].track;
            brakes_simple[i]=std::static_pointer_cast<ChTrackBrakeSimple>(track.m_brake);
            brakes_simple[i]->Construct(nullptr,track.gear);
        }
    }
    double height[]={-.5828,-.6058};
    for(int step=1;step<=(suspended ? 64 : 48);step++) {
        DriverInputs inputs;
        double input_torque=step<=12 ? 1800. : step<=32 ? 0. : step<=48 ? -2200. : 2500.;
        inputs.m_steering=step<=12 ? .5 : step<=32 ? 0. : step<=48 ? -.75 : 1.;
        inputs.m_braking=!driven || step<=12 ? 0. : step<=32 ? 1. : step<=48 ? 0. : .125;
        drive.m_gyration_mode=step>32;
        double braking[2];
        bool disconnected=powered && step>=49;
        bool lock = step<=8 || (step>32 && step<=48);
        if(bds) {
            input_torque=step<=16 ? 800. : step<=32 ? 0. : step<=48 ? 1000. : 2000.;
            inputs.m_steering=step==1 ? 0. : step<=8 ? .5 : step<=16 ? -.4 : step<=32 ? .5 : 0.;
            inputs.m_braking=step<=16 ? 0. : step<=32 ? 1. : step<=48 ? .6 : 0.;
            if(powered) {
                inputs.m_throttle=step<=12 ? .75 : step<=22 ? 0. : step<=34 ? .5 : 1.;
                inputs.m_steering=step<=8 ? 0. : step<=16 ? .5 : step<=48 ? 0. : -.3;
                inputs.m_braking=step<=8 || step>24 ? 0. : 1.;
                lock=step>=25 && step<=32;
                using Mode=ChAutomaticTransmission::DriveMode;
                trans->SetDriveMode(step<=24 || step>40 ? Mode::FORWARD : step<=28 ? Mode::NEUTRAL : Mode::REVERSE);
                if(step==49) shafts.Disconnect();
            }
            shafts.LockDifferential(lock);
            shafts.CombineDriverInputs(inputs,braking[0],braking[1]);
        } else {
            drive.CombineDriverInputs(inputs,braking[0],braking[1]);
        }
        double brakes[2]={}, speed[2]={};
        double torque[2]={step<=24 ? 600. : -200.,step<=24 ? 120. : 400.};
        const auto v=step<=32 ? ChVector3d(-1.2,0,.4) : ChVector3d(.85,0,-.55);
        const float mu[]={.4f,.925f};
        TerrainForces loads[2];
        ChVector3d before[2];
        auto counts=std::make_shared<Counts>();
        for(int i=0;i<2;i++) {
            auto& chain=chains[i];
            auto gear=chain.track.gear->body;
            counts->gear[i]=gear.get();
            before[i]=gear->GetPos();
            loads[i]=belt_loads(chain.track,sys,height[i],v,mu[i]);
            chain.track.Synchronize(sys.GetChTime(),braking[i],loads[i]);
            if(bds) torque[i]=chain.axle->GetAppliedLoad();
            else if(!driven) chain.axle->SetAppliedLoad(torque[i]);
        }
        if(powered) {
            powered_sync(&engine,&shafts,sys.GetChTime(),inputs);
            input_torque=shafts.m_driveshaft->GetAppliedLoad();
        } else if(bds) {
            shafts.Synchronize(sys.GetChTime(),inputs,input_torque);
        } else if(driven) {
            drive.Synchronize(sys.GetChTime(),inputs,input_torque);
            for(int i=0;i<2;i++){
                auto brake=brakes_simple[i]->m_brake;
                brake->Update(sys.GetChTime(),UpdateFlags::UPDATE_ALL_NO_VISUAL);
                brakes[i]=brake->GetFrame2Abs().TransformDirectionLocalToParent(brake->GetAccumulatedTorque()).y();
                speed[i]=drive.GetSprocketSpeed(i==0 ? LEFT : RIGHT);
                torque[i]=chains[i].axle->GetAppliedLoad();
            }
        }
        ChVector3d centers[2][6];
        if(supported) for(int i=0;i<2;i++) for(int j=0;j<6;j++)
            centers[i][j]=wheels[i]->body[j]->GetPos();
        sys.ForceUpdate();
        sys.DoStepDynamics(dt);
        sys.GetContactContainer()->ComputeContactForces();
        sys.GetContactContainer()->ReportAllContacts(counts);
        const auto sprocket_count=counts->contacts[0]+counts->contacts[1];
        int wheel_count=0;
        if(supported) for(auto& w:wheels) for(int m:w->contacts) wheel_count+=m;
        if (sprocket_count+wheel_count!=sys.GetNumContacts())
            throw std::runtime_error("unexpected contact");
        auto angle=[](ChQuaterniond q){return 2*std::atan2(q.e2(),q.e0());};
        std::cout << step << ',' << sys.GetChTime() << ',' << sprocket_count;
        xz(chassis->GetPos());
        std::cout << ',' << angle(chassis->GetRot());
        xz(chassis->GetPosDt());
        std::cout << ',' << chassis->GetAngVelLocal().y();
        for(int i=0;i<2;i++) {
            auto& chain=chains[i];
            auto gear=chain.track.gear->body;
            auto bearing=chain.bearing;
            int active=0;
            ChVector3d sum=VNULL;
            for (auto& load:loads[i]) {
                sum+=load.force;
                if(load.force.z()>0) ++active;
            }
            std::cout << ',' << torque[i] << ',' << height[i];
            xz(v);
            std::cout << ',' << mu[i] << ',' << active;
            xz(sum);
            std::cout << ',' << counts->contacts[i];
            xz(gear->GetPos());
            xz(gear->GetPosDt());
            std::cout << ',' << angle(gear->GetRot()) << ',' << gear->GetAngVelLocal().y()
                      << ',' << chain.axle->GetPosDt();
            xz(gear->GetContactForce());
            // Chrono reports the moment about the updated center.
            auto arm=gear->GetPos()-before[i];
            std::cout << ',' << (gear->GetContactTorque()+Vcross(arm,gear->GetContactForce())).y();
            xz(bearing->GetFrame1Abs().TransformDirectionLocalToParent(bearing->GetReaction1().force));
            for(size_t j:{0,49}) {
                auto shoe=chain.track.shoes[j]->body;
                xz(shoe->GetPos());
                xz(shoe->GetPosDt());
                std::cout << ',' << shoe->GetAngVelLocal().y() << ',' << chain.pins[j]->GetForce().Length();
            }
            height[i]+=dt*v.z();
        }
        if(supported) for (int i=0;i<2;i++) for(int j=0;j<6;j++){
            auto wheel=wheels[i]->body[j];
            auto bearing=wheels[i]->bearing[j];
            std::cout << ',' << wheels[i]->contacts[j];
            xz(wheel->GetPos());
            xz(wheel->GetPosDt());
            std::cout << ',' << angle(wheel->GetRot()) << ',' << wheel->GetAngVelLocal().y();
            xz(wheel->GetContactForce());
            auto arm=wheel->GetPos()-centers[i][j];
            std::cout << ',' << (wheel->GetContactTorque()+Vcross(arm,wheel->GetContactForce())).y();
            xz(bearing->GetFrame1Abs().TransformDirectionLocalToParent(bearing->GetReaction1().force));
        }
        if(suspended) for(auto& w:wheels) for(auto& carrier:w->carriers) carrier.report();
        if(bds) {
            std::cout << ',' << input_torque << ',' << inputs.m_steering << ',' << inputs.m_braking << ',' << lock;
            for(auto shaft : {shafts.m_driveshaft,shafts.m_differentialbox})
                std::cout << ',' << shaft->GetPos() << ',' << shaft->GetPosDt();
            std::cout << ',' << shafts.m_conicalgear->GetTorqueReactionOnBody().y()
                      << ',' << shafts.GetSprocketTorque(LEFT) << ',' << shafts.GetSprocketTorque(RIGHT);
            for(auto clutch : {shafts.m_clutch,brakes_bds[0]->m_clutch,brakes_bds[1]->m_clutch})
                std::cout << ',' << clutch->GetModulation() << ',' << clutch->IsSlipping() << ',' << clutch->GetReaction1();
            if(powered) {
                std::cout << ',' << inputs.m_throttle << ',' << int(trans->m_drive_mode)
                          << ',' << trans->m_current_gear << ',' << trans->m_current_gear_ratio
                          << ',' << engine.m_engine->m_motor_speed << ',' << engine.m_engine->m_motor_torque
                          << ',' << trans->GetOutputMotorshaftSpeed() << ',' << engine.GetOutputTorque()
                          << ',' << disconnected;
            }
        } else if(driven) {
            std::cout << ',' << input_torque << ',' << inputs.m_steering << ',' << inputs.m_braking
                      << ',' << drive.m_gyration_mode << ',' << drive.m_driveshaft_speed;
            for(int i=0;i<2;i++)
                std::cout << ',' << speed[i] << ',' << drive.GetSprocketTorque(i==0 ? LEFT : RIGHT)
                          << ',' << brakes[i];
        }
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc==3 && std::string(argv[2])!="--belt") {
        std::string mode(argv[2]);
        bool powered=mode=="--powertrain";
        pair_run(argv[1],mode!="--pair",mode=="--suspension" || mode=="--brakes" || mode=="--bds" || powered,
                 mode=="--brakes",mode=="--bds" || powered,powered);
        return 0;
    }
    run(0,argv[1],argc>2);
    run(1,argv[1],argc>2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    "$root/src/chrono/multicore_math/real3.cpp" "$root/src/chrono/multicore_math/real4.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
layout="$(dirname "$0")/../../../rust/tests/track-single-pin.csv"
if [[ ${3:-} == --wheels || ${3:-} == --suspension || ${3:-} == --brakes || ${3:-} == --bds || ${3:-} == --powertrain ]]; then
    "$tmp/reference" "$layout" "$3" > "$out/${3#--}.csv"
    exit 0
fi
"$tmp/reference" "$layout" > "$out/cpp.csv"
"$tmp/reference" "$layout" --belt > "$out/belt.csv"
"$tmp/reference" "$layout" --pair > "$out/pair.csv"
