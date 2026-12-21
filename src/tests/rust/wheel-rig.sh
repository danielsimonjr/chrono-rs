#!/usr/bin/env bash
# Usage: bash wheel-rig.sh BUILD OUT
# In-process prescribed spindle trajectory using Chrono DBP rig commands and Fiala loads.
# Columns: case,step,time,x,v,omega,rig slip,hit,depth,center force XYZ,moment XYZ,
# power at center, power at contact, end-of-step accumulated work (SI).
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/wheel-rig.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
// Build the original vehicle components together on a core-only installation.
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
#include "chrono_vehicle/cosim/ChVehicleCosimDBPRig.cpp"

using namespace chrono;
using namespace chrono::vehicle;

class Rim : public ChWheel {
  public:
    Rim() : ChWheel("rim") {}
    double GetWheelMass() const override { return 1; }
    const ChVector3d& GetWheelInertia() const override { static ChVector3d i(1,1,1); return i; }
};

// Parameters from data/vehicle/generic/tire/FialaTire.json
class TestTire : public ChFialaTire {
  public:
    TestTire() : ChFialaTire("generic") {}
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

class Track : public ChTerrain {
  public:
    double GetHeight(const ChVector3d& p) const override {
        return p.x()<0 ? 0 : p.x()<=.25 ? 1./256 : -.02;
    }
    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(),p.y(),GetHeight(p)}; }
    // Exercise both the minimum grip clamp and a nonbinary road coefficient.
    float GetCoefficientFriction(const ChVector3d& p) const override { return p.x()<0 ? .08f : .8f; }
};

void run(int scenario) {
    ChSystemNSC sys;
    Track track;
    auto spindle=chrono_types::make_shared<ChSpindle>();
    sys.AddBody(spindle);
    auto rim=chrono_types::make_shared<Rim>();
    rim->Initialize(nullptr,spindle,LEFT);
    std::shared_ptr<ChTire> tire=chrono_types::make_shared<TestTire>();
    tire->Initialize(rim);
    constexpr double dt=1./128;
    using Rig=ChVehicleCosimDBPRigImposedSlip;
    using Mode=Rig::ActuationType;
    std::shared_ptr<ChVehicleCosimDBPRig> rig=chrono_types::make_shared<Rig>(
        scenario ? Mode::SET_ANG_VEL : Mode::SET_LIN_VEL, scenario ? 8. : 2.5, scenario ? -.25 : .25);
    rig->SetRampingIntervals(1./64,1./16);
    rig->Initialize(spindle,tire->GetRadius(),dt);
    double x=-.125,work=0;
    for (int step=0;step<32;++step) {
        double time=step*dt;
        double omega=rig->GetMotorFunction()->GetVal(time);
        double v=rig->GetLinVel()*(omega/rig->GetAngVel());
        spindle->SetPos({x,0,tire->GetRadius()-.01});
        spindle->SetPosDt({v,0,0});
        spindle->SetAngVelParent({0,omega,0});
        tire->Synchronize(time,track);
        tire->Advance(dt);
        auto load=tire->ReportTireForce(&track);
        ChCoordsys<> frame;
        auto patch=tire->ReportTireForceLocal(&track,frame);
        bool hit=load.force.z()>0;
        auto vel=spindle->GetPosDt();
        auto spin=spindle->GetAngVelParent();
        double power=Vdot(load.force,vel)+Vdot(load.moment,spin);
        auto patch_vel=vel+Vcross(spin,frame.pos-spindle->GetPos());
        double contact=Vdot(patch.force,patch_vel)+Vdot(patch.moment,spin);
        if (std::abs(power-contact)>1e-9) throw std::runtime_error("power imbalance");
        work+=power*dt;
        auto vec=[](ChVector3d a){std::cout<<','<<a.x()<<','<<a.y()<<','<<a.z();};
        std::cout<<scenario<<','<<step<<','<<time<<','<<x<<','<<v<<','<<omega<<','<<rig->GetSlip()
                 <<','<<hit<<','<<(hit?tire->GetDeflection():0);
        vec(load.force);
        vec(load.moment);
        std::cout<<','<<power<<','<<contact<<','<<work<<'\n';
        x+=v*dt;
    }
}

int main() {
    std::cout<<std::setprecision(17);
    run(0);
    run(1);
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" > "$out/cpp.csv"
