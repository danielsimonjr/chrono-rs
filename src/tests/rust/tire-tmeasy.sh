#!/usr/bin/env bash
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
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.cpp"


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
