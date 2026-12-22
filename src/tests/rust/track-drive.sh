#!/usr/bin/env bash
# Usage: bash track-drive.sh BUILD OUT
# C++ M113 single-pin rigs. Reuse the actual ChTrackAssemblySinglePin
# assembly fixture and the original analytic callback, with the gear,
# shaft constraint and pin joints used by ChSprocket and ChTrackShoeSinglePin.
# No road wheels, suspension or bending springs. The first two runs use a fixed chassis.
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
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;
using chrono::vehicle::TerrainForces;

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
    auto GetGearBody() {return body;}
    auto GetContactMaterial() {return material(.4f);}
};
struct ChTrackShoeSinglePin {
    std::shared_ptr<ChBody> body = std::make_shared<ChBody>();
    auto GetShoeBody() {return body;}
    auto GetSprocketContactMaterial() {return material(.8f);}
};
struct ChTrackAssembly {
    std::vector<std::shared_ptr<ChLoadBodyForce>> m_shoe_terrain_forces;
    std::vector<std::shared_ptr<ChLoadBodyTorque>> m_shoe_terrain_torques;
    // No brake subsystem. Apply shaft load explicitly after synchronization.
    void Synchronize(double, double) {}
    void Synchronize(double,double,const TerrainForces&);
    auto GetSprocket() {return gear;}
    auto GetTrackShoe(size_t i) {return shoes.at(i);}
    size_t GetNumTrackShoes() {return shoes.size();}
    std::shared_ptr<ChSprocketSinglePin> gear = std::make_shared<ChSprocketSinglePin>();
    std::vector<std::shared_ptr<ChTrackShoeSinglePin>> shoes;
};
CPP
sed -n '/^void ChTrackAssembly::Synchronize(double time, double braking, const TerrainForces&/,/^}/p' \
    "$vehicle/ChTrackAssembly.cpp" >> "$tmp/reference.cpp"
sed -n '/^class SprocketSinglePinContactCB :/,/^ChSprocketSinglePin::ChSprocketSinglePin(/{ /^ChSprocketSinglePin::ChSprocketSinglePin(/!p; }' \
    "$vehicle/sprocket/ChSprocketSinglePin.cpp" >> "$tmp/reference.cpp"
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
// Report the contact count of each gear. All contacts come from the two
// analytic sprocket callbacks. The belt loads are external forces.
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

void pair_run(const char* file) {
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
    double height[]={-.5828,-.6058};
    for(int step=1;step<=48;step++) {
        const double torque[2]={step<=24 ? 600. : -200.,step<=24 ? 120. : 400.};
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
            chain.track.Synchronize(sys.GetChTime(),0.,loads[i]);
            chain.axle->SetAppliedLoad(torque[i]);
        }
        sys.ForceUpdate();
        sys.DoStepDynamics(dt);
        sys.GetContactContainer()->ComputeContactForces();
        sys.GetContactContainer()->ReportAllContacts(counts);
        if (counts->contacts[0]+counts->contacts[1]!=sys.GetNumContacts())
            throw std::runtime_error("unexpected contact");
        auto angle=[](ChQuaterniond q){return 2*std::atan2(q.e2(),q.e0());};
        std::cout << step << ',' << sys.GetChTime() << ',' << sys.GetNumContacts();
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
        std::cout << '\n';
    }
}

int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    if (argc==3 && std::string(argv[2])=="--pair") {
        pair_run(argv[1]);
        return 0;
    }
    run(0,argv[1],argc>2);
    run(1,argv[1],argc>2);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
layout="$(dirname "$0")/../../../rust/tests/track-single-pin.csv"
"$tmp/reference" "$layout" > "$out/cpp.csv"
"$tmp/reference" "$layout" --belt > "$out/belt.csv"
"$tmp/reference" "$layout" --pair > "$out/pair.csv"
