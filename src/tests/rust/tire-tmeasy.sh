#!/usr/bin/env bash
# Also produces methods.csv with mounted Fiala and TMeasy loads across a ramp.
# Fields: tire, method, step, center X,Z, camber, vx,vy,vz, spin, depth, wheel
# force XYZ, wheel moment XYZ, post-step bristles XY (zero for Fiala).
# braking.csv: freely moving, braked TMeasy wheel on the same road. Columns:
# method, step, brake torque, geometric overlap, depth, effective radius, tire
# omega, internal slip and angle, slip angle and camber, force XYZ, moment XYZ,
# bristles XY, post-step center XYZ, velocity XYZ, spindle and carrier spin XYZ.
# locking.csv adds the ChBrakeSimple wheel lock on a level, split-grip track.
# Same fields as braking, then driver modulation, locked, incoming road mu,
# outgoing relative angular speed and net hub torque on spindle about local Y.
# Usage: bash tire-tmeasy.sh BUILD OUT
# Chrono ChTMeasyTire on prescribed wheel states. Headerless cpp.csv columns:
# pattern, step, h, height, camber, vx, vy, vz, spin, road mu, depth,
# world force XYZ, wheel center moment XYZ, post-step bristle x and y.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-tmeasy.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono/physics/ChLinkRevolute.h"
#include "chrono/physics/ChLinkLockBrake.h"
#include "chrono/solver/ChDirectSolverLS.h"
// Build the original vehicle components together on a core-only installation.
#include "chrono_vehicle/ChPart.cpp"
#include "chrono_vehicle/ChSubsysDefs.cpp"
#include "chrono_vehicle/ChVehicleDataPath.cpp"
#include "chrono_vehicle/ChWorldFrame.cpp"
#include "chrono_vehicle/ChTerrain.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChBrake.cpp"
#include "chrono_vehicle/wheeled_vehicle/brake/ChBrakeSimple.cpp"
#include "chrono_vehicle/wheeled_vehicle/ChTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChForceElementTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.cpp"
#include "chrono_vehicle/wheeled_vehicle/tire/ChFialaTire.cpp"


using namespace chrono;
using namespace chrono::vehicle;

class Rim : public ChWheel {
  public:
    Rim() : ChWheel("rim") {}
    double GetWheelMass() const override { return 1; }
    const ChVector3d& GetWheelInertia() const override { static ChVector3d i(1,1,1); return i; }
};


// HMMWV_TMeasyTire.json parameters and a passenger-pattern variant.
class TestTire : public ChTMeasyTire {
  public:
    TestTire(bool passenger) : ChTMeasyTire("rig"), car(passenger) {}
    double GetTireMass() const override { return 37.6; }
    ChVector3d GetTireInertia() const override { return {3.84,6.69,3.84}; }
    void SetTMeasyParams() override {
        double ratio=(.4699-.2095)/.3175;
        if (car) GuessPassCar70Par(9000.,.3175,ratio,2*.2095,200000.,180000.);
        else GuessTruck80Par(108u,.3175,ratio,2*.2095,1.,1.);
    }
    ChVector2d bristles() const { ChVector2d v; GetInternalStates(v); return v; }
  private:
    bool car;
};
class Track : public ChTerrain {
  public:
    float mu;
    double GetHeight(const ChVector3d&) const override { return 0; }
    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(),p.y(),0}; }
    float GetCoefficientFriction(const ChVector3d&) const override { return mu; }
};
void run(int pattern) {
    ChSystemNSC sys;
    Track track;
    auto spindle=chrono_types::make_shared<ChSpindle>();
    sys.AddBody(spindle);
    auto rim=chrono_types::make_shared<Rim>();
    rim->Initialize(nullptr,spindle,LEFT);
    auto probe=chrono_types::make_shared<TestTire>(pattern!=0);
    std::shared_ptr<ChTire> tire=probe;
    tire->Initialize(rim);
    double time=0;
    for (int i=0;i<48;++i) {
        const double dt=i<24 ? .001 : 1./512;
        const double z=i==14 || i==15 ? .55 : i==40 ? .18 : i>=32 ? .43 : .45;
        const double camber=i>=32 ? .075 : 0;
        double x=i<6 ? .15 : i<10 ? 0 : i<14 ? -.2 : i<17 ? 0 : i<25 ? (i-16)*.375 : 8.;
        double y=i<6 ? -.04 : i<17 ? 0 : i<32 ? .15 : (i-32)*.5;
        double spin=i<17 ? 0 : i<25 ? 4 : i<32 ? 12+(i-25)*2 : 17;
        double vz=i==41 ? 10 : i>=32 ? -.25 : 0;
        track.mu=i<24 ? .8f : i<32 ? .45f : .95f;
        spindle->SetPos({0,0,z});
        spindle->SetRot(QuatFromAngleX(camber));
        spindle->SetPosDt({x,y,vz});
        spindle->SetAngVelLocal({0,spin,0});
        tire->SetStepsize(dt);
        tire->Synchronize(time,track);
        tire->Advance(dt);
        auto load=tire->ReportTireForce(&track);
        auto b=probe->bristles();
        auto vec=[](ChVector3d v){std::cout<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        std::cout<<pattern<<','<<i<<','<<dt<<','<<z<<','<<camber<<','<<x<<','<<y<<','<<vz
                 <<','<<spin<<','<<track.mu<<','<<(load.force.z()>0?tire->GetDeflection():0);
        vec(load.force);
        vec(load.moment);
        std::cout<<','<<b.x()<<','<<b.y()<<'\n';
        time+=dt;
    }
}
// Parameters from data/vehicle/generic/tire/FialaTire.json
class Fiala : public ChFialaTire {
  public:
    Fiala() : ChFialaTire("generic") {}
    double GetTireMass() const override { return 35; }
    ChVector3d GetTireInertia() const override { return {3,6,3}; }
    void SetFialaParams() override {
        m_unloaded_radius=.3099;
        m_width=.235;
        m_rolling_resistance=.001;
        m_c_slip=1e6;
        m_c_alpha=45836.6236;
        m_u_min=.9;
        m_u_max=1;
    }
    double GetNormalStiffnessForce(double d) const override { return 310000*d; }
    double GetNormalDampingForce(double, double v) const override { return 3100*v; }
};

class Road : public ChTerrain {
    bool patch(double x) const { return x >= -.5 && x <= .5; }
  public:
    double GetHeight(const ChVector3d& p) const override {
        if (!patch(p.x())) return 0;
        return p.x() < 0 ? (p.x() + .5) / 4 : .125;
    }
    ChVector3d GetPoint(const ChVector3d& p) const override {
        return {p.x(), p.y(), GetHeight(p)};
    }
    ChVector3d GetNormal(const ChVector3d& p) const override {
        return patch(p.x()) && p.x() < 0 ? Vnorm(ChVector3d(-.25,0,1)) : VECT_Z;
    }
    float GetCoefficientFriction(const ChVector3d& p) const override {
        return patch(p.x()) ? .375f : .75f;
    }
};


void methods(std::ostream& out, int model, int method) {
    ChSystemNSC sys;
    Road road;
    auto spindle=chrono_types::make_shared<ChSpindle>();
    sys.AddBody(spindle);
    auto rim=chrono_types::make_shared<Rim>();
    rim->Initialize(nullptr,spindle,LEFT);
    auto truck=chrono_types::make_shared<TestTire>(false);
    std::shared_ptr<ChTire> tire;
    if (model) tire=truck;
    else tire=chrono_types::make_shared<Fiala>();
    constexpr double dt=.001;
    tire->SetCollisionType(static_cast<ChTire::CollisionType>(method));
    tire->SetStepsize(dt);
    tire->Initialize(rim);
    const double z=tire->GetRadius()+.05;
    for (int step=0;step<25;++step) {
        double x=-.737+.067*step;
        double camber=step<12 ? .075 : -.12;
        ChVector3d v(step<14 ? 1.75 : 4.,.08,-.125);
        double spin=step<14 ? 5.15 : 11.5;
        spindle->SetPos({x,0,z});
        spindle->SetRot(QuatFromAngleX(camber));
        spindle->SetPosDt(v);
        spindle->SetAngVelLocal({0,spin,0});
        tire->Synchronize(step*dt,road);
        tire->Advance(dt);
        auto load=tire->ReportTireForce(&road);
        auto b=truck->bristles();
        auto vec=[&](ChVector3d a){out<<','<<a.x()<<','<<a.y()<<','<<a.z();};
        out<<model<<','<<method<<','<<step<<','<<x<<','<<z<<','<<camber;
        vec(v);
        out<<','<<spin<<','<<(load.force.z()>0?tire->GetDeflection():0);
        vec(load.force);
        vec(load.moment);
        out<<','<<b.x()<<','<<b.y()<<'\n';
    }
}

// HMMWV_Wheel.json, including unsprung mass. The wheel and carrier both
// move freely under gravity and exchange an internal hub brake torque.
class MountedRim : public Rim {
  public:
    double GetWheelMass() const override { return 18.8; }
    const ChVector3d& GetWheelInertia() const override {
        static ChVector3d inertia(.4634, .6243, .4634);
        return inertia;
    }
};

// Reuse the original vehicle subsystem's Synchronize and lock transitions.
// A single free carrier takes the place of the suspension and chassis.
class Brake : public ChBrakeSimple {
  public:
    Brake() : ChBrakeSimple("hub") {}
    void Attach(std::shared_ptr<ChLinkLockRevolute> hub, std::shared_ptr<ChLinkLockBrake> brake) {
        m_hub=hub;
        m_brake=brake;
        EnableLocking(true);
    }
    double GetMaxBrakingTorque() override { return 4000; }
    bool locked() const { return m_locked; }
};

class SplitRoad : public Track {
  public:
    float GetCoefficientFriction(const ChVector3d& p) const override {
        return p.x() < -.375 ? .75f : p.x() < .25 ? .25f : p.x() < 1.25 ? .875f : .375f;
    }
};

void braking(std::ostream& out, int method, bool locking=false) {
    ChSystemNSC sys;
    sys.SetNumThreads(1);
    sys.SetSolver(std::make_shared<ChSolverSparseQR>());
    sys.SetGravitationalAcceleration({0,0,-9.81});
    sys.SetTimestepperType(ChTimestepper::Type::EULER_IMPLICIT_LINEARIZED);
    auto carrier=std::make_shared<ChBody>();
    auto spindle=std::make_shared<ChSpindle>();
    ChVector3d p(-.82,0,.455), speed(4.75,.2,0);
    carrier->SetMass(325);
    carrier->SetInertiaXX({200,200,200});
    carrier->SetPos(p);
    carrier->SetPosDt(speed);
    sys.AddBody(carrier);
    spindle->SetMass(10);
    spindle->SetInertiaXX({1.5,1.5,1.5});
    spindle->SetPos(p);
    spindle->SetPosDt(speed);
    spindle->SetAngVelLocal({0,14,0});
    sys.AddBody(spindle);
    auto rim=std::make_shared<MountedRim>();
    rim->Initialize(nullptr,spindle,LEFT);
    auto truck=std::make_shared<TestTire>(false);
    std::shared_ptr<ChTire> tire=truck;
    constexpr double dt=.001;
    tire->SetCollisionType(static_cast<ChTire::CollisionType>(method));
    tire->SetStepsize(dt);
    tire->Initialize(rim);
    ChFramed axis(p,QuatFromAngleX(CH_PI_2));
    auto brake=std::make_shared<ChLinkLockBrake>();
    Brake controller;
    if (locking) {
        auto hub=std::make_shared<ChLinkLockRevolute>();
        hub->Initialize(spindle,carrier,axis);
        sys.AddLink(hub);
        brake->Initialize(spindle,carrier,true,*hub->GetMarker1(),*hub->GetMarker2());
        controller.Attach(hub,brake);
    } else {
        auto hub=std::make_shared<ChLinkRevolute>();
        hub->Initialize(spindle,carrier,axis);
        sys.AddLink(hub);
        brake->Initialize(spindle,carrier,axis);
    }
    sys.AddLink(brake);
    Road ramp;
    SplitRoad split;
    ChTerrain& road=locking ? static_cast<ChTerrain&>(split) : static_cast<ChTerrain&>(ramp);
    auto mu=[&](){return road.GetCoefficientFriction(spindle->GetPos());};
    float previous_mu=mu();
    bool was_touching=false;
    for(int step=1; step<=800; ++step) {
        double pedal=step<=30 ? 0. : step<50 ? .12 : step==50 ? .99 : step<=220 ? 1. :
                     step<=330 ? 0. : step<=430 ? .995 : step<=500 ? 0. : .05;
        if (locking)
            controller.Synchronize(sys.GetChTime(),pedal);
        else
            brake->SetBrakeTorque(step>50 && step<=220 ? 400 : 0);
        const double spin=spindle->GetAngVelLocal().y();
        const auto axle=spindle->GetRotMat().GetAxisY();
        const float incoming_mu=mu();
        spindle->EmptyTireAccumulator();
        tire->Synchronize(sys.GetChTime(),road);
        tire->Advance(dt);
        auto load=tire->ReportTireForce(&road);
        spindle->AccumulateTireForce(load);
        auto b=truck->bristles();
        bool touching=truck->GetRadius() < .4699;
        sys.ForceUpdate();
        if(!sys.DoStepDynamics(dt)) throw std::runtime_error("hub stepping failed");
        bool sample=step==1 || step%10==0 || step==51 || step==221 || touching!=was_touching;
        if (locking) sample=sample || incoming_mu!=previous_mu || step==31 || step==331 || step==431 || step==501;
        previous_mu=incoming_mu;
        was_touching=touching;
        if(!sample) continue;
        auto vec=[&](ChVector3d a){out<<','<<a.x()<<','<<a.y()<<','<<a.z();};
        out << method << ',' << step << ',' << brake->GetBrakeTorque() << ',' << touching
            << ',' << (touching?tire->GetDeflection():0.) << ',' << truck->GetRadius()
            << ',' << truck->GetTireOmega() << ',' << truck->GetLongitudinalSlip_internal()
            << ',' << truck->GetSlipAngle_internal() << ',' << (touching?tire->GetSlipAngle():0.)
            << ',' << (touching?tire->GetCamberAngle():0.);
        vec(load.force);
        vec(load.moment);
        out << ',' << b.x() << ',' << b.y();
        vec(spindle->GetPos());
        vec(spindle->GetPosDt());
        vec(spindle->GetAngVelParent());
        vec(carrier->GetAngVelParent());
        if (locking) {
            const double torque=spindle->GetInertiaXX().y()*(spindle->GetAngVelLocal().y()-spin)/dt
                                - Vdot(load.moment,axle);
            out << ',' << pedal << ',' << controller.locked() << ',' << incoming_mu
                << ',' << controller.GetBrakeSpeed() << ',' << torque;
        }
        out << '\n';
    }
}

int main(int, char** argv) {
    std::ofstream out(argv[1]);
    out<<std::setprecision(17);
    for (int model : {0,1}) for (int method : {0,1,2}) methods(out,model,method);
    if (!out) throw std::runtime_error("failed to write methods.csv");

    std::cout<<std::setprecision(17);
    run(0);
    run(1);
    std::ofstream brake(argv[2]);
    brake<<std::setprecision(17);
    for (int method : {0,1,2}) braking(brake,method);
    if (!brake) throw std::runtime_error("failed to write braking.csv");
    std::ofstream lock(argv[3]);
    lock<<std::setprecision(17);
    braking(lock,0,true);
    if (!lock) throw std::runtime_error("failed to write locking.csv");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$out/methods.csv" "$out/braking.csv" "$out/locking.csv" > "$out/cpp.csv"
