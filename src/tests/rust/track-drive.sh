#!/usr/bin/env bash
# Usage: bash track-drive.sh BUILD OUT
# C++ M113 single-pin rigs. Reuse the actual ChTrackAssemblySinglePin
# assembly fixture and the original analytic callback, with the gear,
# shaft constraint and pin joints used by ChSprocket and ChTrackShoeSinglePin.
# Free chains, fixed chassis, no wheels, terrain, gravity or bending springs.
# Output side,step,time,count,shaft speed,gear angle,gear speed,gear force xz,
# gear torque y,chassis force xz,then for each sampled shoe (0,1,4,last)
# position xz,velocity xz,angular speed y,contact force xz,pin tension norm.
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
#include "chrono/physics/ChJoint.h"
#include "chrono/physics/ChLinkLock.h"
#include "chrono/physics/ChShaftBodyConstraint.h"
#include "chrono/physics/ChSystemSMC.h"
#include "chrono/solver/ChDirectSolverLS.h"
using namespace chrono;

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
    auto GetSprocket() {return gear;}
    auto GetTrackShoe(size_t i) {return shoes.at(i);}
    size_t GetNumTrackShoes() {return shoes.size();}
    std::shared_ptr<ChSprocketSinglePin> gear = std::make_shared<ChSprocketSinglePin>();
    std::vector<std::shared_ptr<ChTrackShoeSinglePin>> shoes;
};
CPP
sed -n '/^class SprocketSinglePinContactCB :/,/^ChSprocketSinglePin::ChSprocketSinglePin(/{ /^ChSprocketSinglePin::ChSprocketSinglePin(/!p; }' \
    "$vehicle/sprocket/ChSprocketSinglePin.cpp" >> "$tmp/reference.cpp"
cat >> "$tmp/reference.cpp" <<'CPP'
void xz(ChVector3d p) { std::cout << ',' << p.x() << ',' << p.z(); }
void run(int side, const char* file) {
    ChTrackAssembly track;
    ChSystemSMC sys;
    sys.SetSolver(std::make_shared<ChSolverSparseLU>());
    sys.SetCollisionSystemType(ChCollisionSystem::Type::BULLET);
    sys.SetGravitationalAcceleration(VNULL);
    auto chassis = std::make_shared<ChBody>();
    chassis->SetFixed(true);
    sys.AddBody(chassis);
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
    auto bearing = std::make_shared<ChLinkLockRevolute>();
    bearing->Initialize(chassis,gear,ChFramed(mount,QuatFromAngleX(CH_PI_2)));
    sys.AddLink(bearing);
    auto axle = std::make_shared<ChShaft>();
    axle->SetInertia(.4);
    axle->SetPosDt(-8);
    axle->SetAppliedLoad(side ? 120 : 600);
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
    std::vector<std::shared_ptr<ChJoint>> pins;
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
    for (int step=1; step<=24; ++step) {
        sys.DoStepDynamics(.000125);
        sys.GetContactContainer()->ComputeContactForces();
        auto q=gear->GetRot();
        std::cout << side << ',' << step << ',' << sys.GetChTime() << ',' << sys.GetNumContacts()
                  << ',' << axle->GetPosDt() << ',' << 2*std::atan2(q.e2(),q.e0())
                  << ',' << gear->GetAngVelLocal().y();
        xz(gear->GetContactForce());
        std::cout << ',' << gear->GetContactTorque().y();
        xz(bearing->GetFrame1Abs().TransformDirectionLocalToParent(bearing->GetReaction1().force));
        for (size_t i : {size_t(0),size_t(1),size_t(4),n-1}) {
            auto shoe=track.shoes[i]->body;
            xz(shoe->GetPos());
            xz(shoe->GetPosDt());
            std::cout << ',' << shoe->GetAngVelLocal().y();
            xz(shoe->GetContactForce());
            std::cout << ',' << pins[i]->GetForce().Length();
        }
        std::cout << '\n';
    }
    if (sys.GetNumContacts()!=6 || axle->GetPosDt()<=0) throw std::runtime_error("no reversal");
}
int main(int argc, char** argv) {
    std::cout << std::setprecision(17);
    run(0,argv[1]);
    run(1,argv[1]);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$(dirname "$0")/../../../rust/tests/track-single-pin.csv" > "$out/cpp.csv"
