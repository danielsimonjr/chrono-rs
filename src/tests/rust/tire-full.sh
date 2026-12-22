#!/usr/bin/env bash
# Usage: bash tire-full.sh BUILD OUT
# TMeasyTire.cpp full parameters. Fields in full.csv: case, step, dt, center Z,
# camber, Vx, Vy, Vz, spin, road friction, effective radius, nominal slip,
# internal slip, load-bearing depth, force XYZ, wheel moment XYZ, bristles XY.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono_core shared build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-full.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
# The adapter uses only core JSON helpers. Leave all executable statements intact.
sed 's@chrono_vehicle/utils/ChVehicleUtilsJSON.h@chrono/input_output/ChUtilsJSON.h@' \
    "$root/src/chrono_vehicle/wheeled_vehicle/tire/TMeasyTire.cpp" > "$tmp/TMeasyTire.cpp"
cat > "$tmp/reference.cpp" <<'CPP'
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_thirdparty/rapidjson/istreamwrapper.h"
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
#include "TMeasyTire.cpp"

using namespace chrono;
using namespace chrono::vehicle;

struct Rim : ChWheel {
    Rim() : ChWheel("rim") {}
    double GetWheelMass() const override { return 1; }
    const ChVector3d& GetWheelInertia() const override { static ChVector3d i(1,1,1); return i; }
};

struct Probe : TMeasyTire {
    using TMeasyTire::TMeasyTire;
    ChVector2d bristles() const { ChVector2d b; GetInternalStates(b); return b; }
};

struct Road : ChTerrain {
    float mu;
    double GetHeight(const ChVector3d&) const override { return 0; }
    ChVector3d GetPoint(const ChVector3d& p) const override { return {p.x(),p.y(),0}; }
    float GetCoefficientFriction(const ChVector3d&) const override { return mu; }
};

static void run(int model, const char* path, std::ostream& out) {
    std::ifstream input(path);
    rapidjson::IStreamWrapper stream(input);
    rapidjson::Document doc;
    if (!input || doc.ParseStream<rapidjson::kParseCommentsFlag>(stream).HasParseError())
        throw std::runtime_error(path);
    auto& v=doc["Parameters"]["Vertical"];
    auto& allocator=doc.GetAllocator();
    // The distributed VW sample spells this field differently from the adapter.
    // Change the name only, without changing the published value or bottom radius.
    auto damping=v.FindMember("Vertical Tire Damping [Ns/m]");
    if (damping!=v.MemberEnd()) damping->name.SetString("Tire Vertical Damping [Ns/m]");
    if (model==1) {
        v.RemoveMember("Tire Spring Curve Data");
        v.RemoveMember("Tire Bottoming Radius [m]");
        v.RemoveMember("Tire Bottoming Stiffness [N/m]");
        v.AddMember("Vertical Tire Stiffness [N/m]",165000.,allocator);
        v.AddMember("Maximum Vertical Force [N]",5700.,allocator);
    } else if (model==2) {
        rapidjson::Document table;
        table.Parse("[[0,0],[0.01,1100],[0.023,2450],[0.034,3900],[0.057,7020],[0.069,9040]]");
        v["Tire Spring Curve Data"].CopyFrom(table,allocator);
        v["Tire Bottoming Radius [m]"].SetDouble(.34);
        doc["Parameters"]["Aligning"]["Normalized Trail at Zero Slip sy"][0u].SetDouble(.165);
    }

    ChSystemNSC sys;
    auto spindle=chrono_types::make_shared<ChSpindle>();
    sys.AddBody(spindle);
    auto rim=chrono_types::make_shared<Rim>();
    rim->Initialize(nullptr,spindle,LEFT);
    auto probe=chrono_types::make_shared<Probe>(doc);
    std::shared_ptr<ChTire> tire=probe;
    tire->Initialize(rim);
    Road road;
    double time=0;
    for (int step=0;step<48;++step) {
        double dt=step<20 ? .001 : 1./512;
        double x=step<5 ? .15 : step<9 ? -.2 : step<13 ? 0 : step<21 ? .375*(step-12) : 8.;
        double y=step<13 ? -.04 : step<32 ? .15 : .6*(step-32);
        double spin=step<13 ? 0 : step<21 ? 4 : step<32 ? 10+2*(step-21) : 21;
        double z=step==12 ? .39 : step==44 ? .18 : .375-.009*(step%8);
        double camber=step<21 ? 0 : step<32 ? .05 : -.09;
        double vz=step==10 ? 30 : step<21 ? 0 : -.15;
        road.mu=step<21 ? .8f : step<32 ? .45f : .95f;
        spindle->SetPos({0,0,z});
        spindle->SetRot(QuatFromAngleX(camber));
        spindle->SetPosDt({x,y,vz});
        spindle->SetAngVelLocal({0,spin,0});
        tire->SetStepsize(dt);
        tire->Synchronize(time,road);
        tire->Advance(dt);
        auto load=tire->ReportTireForce(&road);
        auto b=probe->bristles();
        auto vec=[&](ChVector3d v){out<<','<<v.x()<<','<<v.y()<<','<<v.z();};
        out<<model<<','<<step<<','<<dt<<','<<z<<','<<camber<<','<<x<<','<<y<<','<<vz
           <<','<<spin<<','<<road.mu<<','<<tire->GetRadius()<<','<<tire->GetLongitudinalSlip()
           <<','<<probe->GetLongitudinalSlip_internal()<<','<<(load.force.z()>0?tire->GetDeflection():0);
        vec(load.force);
        vec(load.moment);
        out<<','<<b.x()<<','<<b.y()<<'\n';
        time+=dt;
    }
}

int main(int, char** argv) {
    std::ofstream out(argv[2]);
    out<<std::setprecision(17);
    for (int model : {0,1,2}) run(model,argv[1],out);
    if (!out) throw std::runtime_error("cannot write full.csv");
}
CPP
"${CXX:-$compiler}" -std=c++17 -O0 -g0 -DNDEBUG -DEIGEN_DONT_PARALLELIZE \
    -ffunction-sections -fdata-sections -Wl,--gc-sections \
    -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_core -o "$tmp/reference"
"$tmp/reference" "$root/data/vehicle/VW_microbus/json/van_TMeasyTireFull.json" "$out/full.csv"
