#!/usr/bin/env bash
# Usage: bash m113-components.sh BUILD OUT
# Prescribed-motion component checks using the original M113 model constants,
# GetLocation implementations, torque and force functors and Chrono_core links.
# Rows contain case, chassis pose, then L/R travel (angles, rates, idler x and
# speed), chassis and driver. For each side: gear, idler, five suspensions,
# shoe count, first and last shoe, mass properties. Overall properties last.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
model="$root/src/chrono_models/vehicle/m113"
tracked="$root/src/chrono_vehicle/tracked_vehicle"
tmp=$(mktemp -d "${TMPDIR:-/tmp}/m113-components.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
{
cat <<'CPP'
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
#include "chrono/physics/ChLinkTSDA.h"
#include "chrono/physics/ChLinkRSDA.h"
#include "chrono/physics/ChMassProperties.h"
using namespace chrono;
enum Side { LEFT, RIGHT };
CPP

# Read model source directly, including point order and handedness.
sed -n '/^const .*M113_Chassis::m_/s/M113_Chassis:://p' "$model/M113_Chassis.cpp"
sed -n '/^const .*M113_SprocketSinglePin::m_gear_/s/M113_SprocketSinglePin:://p' "$model/sprocket/M113_SprocketSinglePin.cpp"
sed -n '/^const .*M113_TrackShoeSinglePin::m_shoe_/s/M113_TrackShoeSinglePin:://p' "$model/track_shoe/M113_TrackShoeSinglePin.cpp"
sed -n '/^const .*::m_sprocket_loc/,/^$/p' "$model/track_assembly/M113_TrackAssemblySinglePin.cpp" | sed 's/M113_TrackAssemblySinglePin:://g'
sed -n '/double track_offset = /p' "$model/M113_Vehicle.cpp"
echo 'const bool has_shock[] = {'
sed -n 's/.*use_suspension_bushings, \(true\|false\));/\1,/p' "$model/track_assembly/M113_TrackAssemblySinglePin.cpp"
echo '}; static_assert(sizeof(has_shock)/sizeof(bool)==5);'
for part in Suspension Idler; do
    if [[ $part == Suspension ]]; then
        base=suspension/ChTranslationalDamperSuspension
        wheel=RoadWheel
    else
        base=idler/ChTranslationalIdler
        wheel=IdlerWheel
    fi
    file="$model/M113_$part.cpp"
    echo "namespace $part {"
    sed -n '/enum PointId {/,/};/p' "$tracked/$base.h"
    sed -n '/^const .*::m_wheel_/s/M113_[a-zA-Z]*:://p' "$model/M113_$wheel.cpp"
    sed -n '/^const .*::m_/s/M113_[a-zA-Z]*:://p; /^class M113_.* : public ChLink/,/^};/p' "$file"
    sed -n '/^const ChVector3d .*::GetLocation/,/^}/p' "$file" | sed 's/M113_[a-zA-Z]*::GetLocation(/GetLocation(Side m_side, /'
    echo '}'
done
cat <<'CPP'
void emit(double x) {
    if (!std::isfinite(x)) throw std::runtime_error("nonfinite sample");
    std::cout << ',' << x;
}
void emit(const ChVector3d& v) { emit(v.x()); emit(v.y()); emit(v.z()); }
void emit(const ChFramed& f) {
    emit(f.GetPos());
    auto q=f.GetRot();
    emit(q.e0()); emit(q.e1()); emit(q.e2()); emit(q.e3());
}
void properties(const CompositeInertia& c) {
    emit(c.GetMass()); emit(c.GetCOM());
    auto m=c.GetInertia();
    emit(m(0,0)); emit(m(1,1)); emit(m(2,2));
    emit(m(0,1)); emit(m(0,2)); emit(m(1,2));
}
struct Travel {
    double a[5]{}, v[5]{}, x=0, speed=0;
    void write() const {
        for (double q:a) emit(q);
        for (double d:v) emit(d);
        emit(x); emit(speed);
    }
};
struct Model {
    ChFramed ref;
    std::shared_ptr<ChBody> chassis = std::make_shared<ChBody>();
    CompositeInertia all, track;

    void component(const ChFramed& f,double mass,ChVector3d diagonal,bool report=true,bool tracked=true) {
        ChMatrix33d inertia(0.);
        inertia.diagonal()=diagonal.eigen();
        all.AddComponent(f,mass,inertia);
        if (tracked) track.AddComponent(f,mass,inertia);
        if (report) { emit(f); emit(mass); emit(diagonal); }
    }
    void idler(Side side,const ChFramed& base,const Travel& travel) {
        using namespace Idler;
        auto p=[&](PointId i){return base.TransformPointLocalToParent(GetLocation(side,i));};
        auto carrier=std::make_shared<ChBody>();
        carrier->SetPos(p(CARRIER));
        carrier->SetRot(base.GetRot());
        ChLinkTSDA tsda;
        tsda.Initialize(chassis,carrier,false,p(TSDA_CHASSIS),p(TSDA_CARRIER));
        tsda.RegisterForceFunctor(std::make_shared<M113_TensionerForce>(
            m_tensioner_k,m_tensioner_c,m_tensioner_f));
        tsda.SetRestLength(m_tensioner_l0);
        auto dx=base.GetRotMat().GetAxisX()*travel.x;
        carrier->SetPos(p(CARRIER)+dx);
        carrier->SetPosDt(base.GetRotMat().GetAxisX()*travel.speed);
        static_cast<ChPhysicsItem&>(tsda).Update(0,UpdateFlags::UPDATE_ALL);
        component(carrier->GetFrameCOMToAbs(),m_carrier_mass,m_carrier_inertia);
        component(ChFramed(p(CARRIER_WHEEL)+dx,base.GetRot()),m_wheel_mass,m_wheel_inertia);
        emit(p(CARRIER_CHASSIS));
        emit(tsda.GetPoint1Abs()); emit(tsda.GetPoint2Abs());
        emit(tsda.GetLength()); emit(tsda.GetVelocity()); emit(tsda.GetForce());
    }
    void suspension(Side side,const ChFramed& base,int index,const Travel& travel) {
        using namespace Suspension;
        auto p=[&](PointId i){return base.TransformPointLocalToParent(GetLocation(side,i));};
        const auto pivot=p(ARM_CHASSIS);
        auto arm=std::make_shared<ChBody>();
        auto y=base.GetRotMat().GetAxisY();
        auto u=(p(ARM_WHEEL)-pivot).GetNormalized();
        auto w=Vcross(u,y).GetNormalized();
        ChMatrix33d rot;
        rot.SetFromDirectionAxes(u,Vcross(w,u),w);
        arm->SetPos(p(ARM)); arm->SetRot(rot);
        auto orientation=arm->GetRot();
        ChLinkRSDA spring;
        spring.Initialize(chassis,arm,ChFramed(pivot,base.GetRot()*QuatFromAngleX(-CH_PI_2)));
        spring.SetRestAngle(m_torsion_a0);
        spring.RegisterTorqueFunctor(std::make_shared<M113_SpringTorque>(m_torsion_k,m_torsion_c,m_torsion_t));
        ChLinkTSDA shock;
        shock.Initialize(chassis,arm,false,p(SHOCK_C),p(SHOCK_A));
        shock.RegisterForceFunctor(std::make_shared<M113_ShockForce>(m_shock_c));
        auto q=QuatFromAngleAxis(travel.a[index],y);
        auto move=[&](ChVector3d p0){return pivot+q.Rotate(p0-pivot);};
        arm->SetPos(move(p(ARM))); arm->SetRot(q*orientation);
        arm->SetAngVelParent(y*travel.v[index]);
        arm->SetPosDt(Vcross(arm->GetAngVelParent(),arm->GetPos()-pivot));
        static_cast<ChPhysicsItem&>(spring).Update(0,UpdateFlags::UPDATE_ALL);
        static_cast<ChPhysicsItem&>(shock).Update(0,UpdateFlags::UPDATE_ALL);
        component(arm->GetFrameCOMToAbs(),m_arm_mass,m_arm_inertia);
        component(ChFramed(move(base.GetPos()),base.GetRot()),m_wheel_mass,m_wheel_inertia);
        emit(pivot); emit(move(p(ARM_WHEEL)));
        emit(shock.GetPoint1Abs()); emit(shock.GetPoint2Abs());
        emit(spring.GetAngle()); emit(spring.GetVelocity()); emit(spring.GetTorque());
        emit(has_shock[index] ? shock.GetLength() : 0);
        emit(has_shock[index] ? shock.GetVelocity() : 0);
        emit(has_shock[index] ? shock.GetForce() : 0);
    }
    void run(const char* file,const Travel (&travel)[2]) {
        chassis->SetPos(ref.GetPos()); chassis->SetRot(ref.GetRot());
        component(ref*ChFramed(m_body_COM_loc), m_body_mass,m_body_inertiaXX,true,false);
        emit(ref*ChFramed(m_driverCsys));
        for (Side side:{LEFT,RIGHT}) {
            track=CompositeInertia();
            auto offset=ChVector3d(0,side==LEFT ? track_offset : -track_offset,0);
            auto base=[&](ChVector3d p){return ref*ChFramed(p+offset);};
            component(base(m_sprocket_loc),m_gear_mass,m_gear_inertia);
            idler(side,base(m_idler_loc),travel[side]);
            for (int i=0;i<5;i++)
                suspension(side,base((side==LEFT ? m_susp_locs_L : m_susp_locs_R)[i]),i,travel[side]);
            std::ifstream csv(file);
            std::string line;
            std::vector<ChFramed> shoes;
            while (std::getline(csv,line)) {
                std::replace(line.begin(),line.end(),',',' ');
                std::istringstream row(line);
                int model,id;
                double x,y,z,qw,qx,qy,qz;
                if (!(row>>model>>id>>x>>y>>z>>qw>>qx>>qy>>qz))
                    throw std::runtime_error("bad assembly");
                if (model==side) shoes.push_back(ref*ChFramed({x,y,z},{qw,qx,qy,qz}));
            }
            if (shoes.size()!=63+side) throw std::runtime_error("wrong shoe count");
            emit(shoes.size());
            for (size_t i=0;i<shoes.size();++i)
                component(shoes[i],m_shoe_mass,m_shoe_inertia,i==0 || i+1==shoes.size());
            properties(track);
        }
        properties(all);
    }
};
int main(int argc,char** argv) {
    std::cout << std::setprecision(17);
    for (int i=0;i<6;++i) {
        Model model;
        Travel travel[2];
        if (i>=2) model.ref=ChFramed({-1.5,2,3},QuatFromAngleZ(.35*i)*QuatFromAngleX(-.17*i));
        for (int j=0;j<2;++j) {
            double k=(j ? -.7 : 1.)*i;
            travel[j].x=.02*k;
            travel[j].speed=-.75*k;
            for (int w=0;w<5;++w) {
                travel[j].a[w]=.03125*k*(w-2);
                travel[j].v[w]=.625*k*(w-1);
            }
        }
        std::cout << i;
        emit(model.ref); travel[0].write(); travel[1].write();
        model.run(argv[1],travel);
        std::cout << '\n';
    }
}
CPP
} > "$tmp/model.cpp"
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/model.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/model"
"$tmp/model" "$(dirname "$0")/../../../rust/tests/track-single-pin.csv" > "$out/cpp.csv"
