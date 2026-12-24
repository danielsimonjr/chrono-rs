#!/usr/bin/env bash
# Usage: bash tire-queries.sh BUILD OUT (shared Chrono_core and Chrono_vehicle)
# The queries of ChTire, ChForceElementTire, ChPac02Tire, ChRigidTire and ChWheel on one HMMWV wheel (hmmwv/wheel/
# HMMWV_Wheel.json, right side, offset 0.1 m) over FlatTerrain(0, 0.8). The spindle takes 40 prescribed states: height
# 0.47 m - 0.03 m sin(0.4 k) at x = 0.02 k (airborne at the top), camber 0.05 sin(0.5 k) about X after yaw 0.1 about Z,
# spin angle 0.1 k, velocity (4 sin(0.15 k), 0.5 cos(0.3 k), 0.1 cos(0.4 k)) m/s, angular velocity (0.1, 10 sin(0.15 k),
# 0.2) rad/s in world axes. At each state Synchronize, then Advance(2 ms) with SetStepsize(0.4 ms).
# OUT/tire-queries.csv, headerless, 17 significant digits. Rows by width:
#   35: tire (0 TMeasy, 1 Fiala, 2 Pac89, 3 Pac02, 4 TMsimple), k, position xyz, rotation e0..e3, velocity xyz, angular
#       velocity xyz, contact flag, then from ReportTireForceLocal the frame origin xyz and rotation e0..e3 (0 without
#       contact), force xyz and moment xyz, GetDeflection (0 without contact, where C++
#       keeps the depth of the failed test), GetTireOmega (the spindle spin for Pac89 and Pac02, which
#       have no such query, 0 without contact), the grip saturations of ChPac02Tire (0 for the others) and the
#       internal states after Advance (0 for Fiala)
#    3: tire, the two numbers of the WriteCheckpoint file after state 35
#    8: 8, vertex, position xyz and velocity xyz of every 17th vertex from ChRigidTire::GetMeshVertexStates of
#       HMMWV_RigidMeshTire_Coarse.json at state 7
#    5: 10, k, GetLongitudinalSlip, GetSlipAngle and GetCamberAngle of HMMWV_RigidTire.json at the states with contact
#    7: 9, velocity and world angular velocity of the bare rim spindle after one step of 1 ms from state 7 without
#       gravity under ChWheel::Synchronize(TerrainForce) with point (0.3, 0.2, 0.1) m, force (1000, -2000, 5000) N and
#       moment (30, -40, 50) N m
# OUT/tire-plots.txt: the files of WritePlots with title "HMMWV", in the order Fiala, TMeasy, TMsimple, each after a
# line "== name" and written before the first Synchronize.
set -euo pipefail
build=$(realpath "${1:?Provide the shared Chrono build directory with Chrono_vehicle}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
here=$(cd "$(dirname "$0")" && pwd)
repo=$(cd "$here/../../.." && pwd)
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
tmp=$(mktemp -d "${TMPDIR:-/tmp}/tire-queries.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/main.cpp" <<'CPP'
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include "chrono/core/ChDataPath.h"
#include "chrono/physics/ChSystemNSC.h"
#include "chrono_vehicle/ChVehicleDataPath.h"
#include "chrono_vehicle/terrain/FlatTerrain.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"
#include "chrono_vehicle/wheeled_vehicle/ChSpindle.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChFialaTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChPac02Tire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChRigidTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMeasyTire.h"
#include "chrono_vehicle/wheeled_vehicle/tire/ChTMsimpleTire.h"
#include "chrono_vehicle/wheeled_vehicle/wheel/Wheel.h"

using namespace chrono;
using namespace chrono::vehicle;

static void put(const ChVector3d& v) {
    std::printf(",%.17g,%.17g,%.17g", v.x(), v.y(), v.z());
}
static void put(const ChQuaternion<>& q) {
    std::printf(",%.17g,%.17g,%.17g,%.17g", q.e0(), q.e1(), q.e2(), q.e3());
}

struct Mount {
    ChSystemNSC sys;
    std::shared_ptr<ChSpindle> spindle = chrono_types::make_shared<ChSpindle>();
    std::shared_ptr<ChWheel> wheel;
    std::shared_ptr<ChTire> tire;
    explicit Mount(const char* file) {
        sys.SetGravitationalAcceleration(ChVector3d(0, 0, -9.81));
        spindle->SetMass(20);
        spindle->SetInertiaXX(ChVector3d(0.5, 0.8, 0.5));
        sys.AddBody(spindle);
        wheel = ReadWheelJSON(GetVehicleDataFile("hmmwv/wheel/HMMWV_Wheel.json"));
        wheel->Initialize(nullptr, spindle, RIGHT, -0.1);
        if (file) {
            tire = ReadTireJSON(GetVehicleDataFile(file));
            tire->Initialize(wheel);
        }
    }
    void state(int k) {
        spindle->SetPos(ChVector3d(0.02 * k, 0, 0.47 - 0.03 * std::sin(0.4 * k)));
        spindle->SetRot(QuatFromAngleZ(0.1) * QuatFromAngleX(0.05 * std::sin(0.5 * k)) * QuatFromAngleY(0.1 * k));
        spindle->SetPosDt(ChVector3d(4 * std::sin(0.15 * k), 0.5 * std::cos(0.3 * k), 0.1 * std::cos(0.4 * k)));
        spindle->SetAngVelParent(ChVector3d(0.1, 10 * std::sin(0.15 * k), 0.2));
    }
};

int main(int argc, char** argv) {
    const std::string data = argv[1], dir = argv[2];
    SetChronoDataPath(data + "/data/");
    SetVehicleDataPath(data + "/data/vehicle/");
    FlatTerrain terrain(0, 0.8f);
    std::ofstream plots(dir + "/tire-plots.txt");
    auto plot = [&](const char* name, auto& tire) {
        const std::string file = dir + "/plot.tmp";
        tire.WritePlots(file, "HMMWV");
        std::ifstream in(file);
        plots << "== " << name << "\n";
        if (in.peek() != EOF)
            plots << in.rdbuf();
    };
    const char* files[] = {"TMeasyTire", "FialaTire", "Pac89Tire", "Pac02Tire", "TMsimpleTire"};
    for (int t = 0; t < 5; t++) {
        Mount m((std::string("hmmwv/tire/HMMWV_") + files[t] + ".json").c_str());
        auto tire = std::dynamic_pointer_cast<ChForceElementTire>(m.tire);
        tire->SetStepsize(4e-4);
        auto pac = std::dynamic_pointer_cast<ChPac02Tire>(tire);
        for (int k = 0; k < 40; k++) {
            m.state(k);
            tire->Synchronize(0, terrain);
            tire->Advance(2e-3);
            ChCoordsys<> frame(VNULL, ChQuaternion<>(0, 0, 0, 0));
            auto force = tire->ReportTireForceLocal(&terrain, frame);
            const bool contact = tire->m_data.in_contact;
            double omega = contact ? m.wheel->GetState().omega : 0;
            if (auto x = std::dynamic_pointer_cast<ChTMeasyTire>(tire))
                omega = x->GetTireOmega();
            if (auto x = std::dynamic_pointer_cast<ChFialaTire>(tire))
                omega = x->GetTireOmega();
            if (auto x = std::dynamic_pointer_cast<ChTMsimpleTire>(tire))
                omega = x->GetTireOmega();
            ChVector2d states(0, 0);
            tire->GetInternalStates(states);
            std::printf("%d,%d", t, k);
            put(m.spindle->GetPos());
            put(m.spindle->GetRot());
            put(m.spindle->GetPosDt());
            put(m.spindle->GetAngVelParent());
            std::printf(",%d", contact);
            put(frame.pos);
            put(frame.rot);
            put(force.force);
            put(force.moment);
            std::printf(",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g\n", contact ? tire->GetDeflection() : 0, omega,
                        pac ? pac->GetLongitudinalGripSaturation() : 0, pac ? pac->GetLateralGripSaturation() : 0, states[0],
                        states[1]);
            if (k == 35 && t != 1) {
                tire->WriteCheckpoint(ChCheckpoint::Format::ASCII, dir + "/tire.tmp");
                std::ifstream in(dir + "/tire.tmp");
                std::string a, b;
                in >> a >> b;
                std::printf("%d,%s,%s\n", t, a.c_str(), b.c_str());
            }
        }
    }
    {
        Mount m("hmmwv/tire/HMMWV_RigidMeshTire_Coarse.json");
        m.state(7);
        std::vector<ChVector3d> pos, vel;
        std::dynamic_pointer_cast<ChRigidTire>(m.tire)->GetMeshVertexStates(pos, vel);
        for (size_t i = 0; i < pos.size(); i += 17) {
            std::printf("8,%zu", i);
            put(pos[i]);
            put(vel[i]);
            std::printf("\n");
        }
    }
    {
        Mount m("hmmwv/tire/HMMWV_RigidTire.json");
        for (int k = 0; k < 40; k++) {
            m.state(k);
            m.tire->Synchronize(0, terrain);
            if (m.spindle->GetPos().z() < 0.46)
                std::printf("10,%d,%.17g,%.17g,%.17g\n", k, m.tire->GetLongitudinalSlip(), m.tire->GetSlipAngle(), m.tire->GetCamberAngle());
        }
    }
    {
        Mount m(nullptr);
        m.sys.SetGravitationalAcceleration(VNULL);
        m.state(7);
        TerrainForce f;
        f.point = ChVector3d(0.3, 0.2, 0.1);
        f.force = ChVector3d(1000, -2000, 5000);
        f.moment = ChVector3d(30, -40, 50);
        m.wheel->Synchronize(f);
        m.sys.DoStepDynamics(1e-3);
        std::printf("9");
        put(m.spindle->GetPosDt());
        put(m.spindle->GetAngVelParent());
        std::printf("\n");
    }
    {
        Mount a("hmmwv/tire/HMMWV_FialaTire.json"), b("hmmwv/tire/HMMWV_TMeasyTire.json"), c("hmmwv/tire/HMMWV_TMsimpleTire.json");
        // The TMsimple forces at zero slip are 0/0 unless the stored slip speed and spin are zero; ChTMsimpleTire
        // does not initialize them.
        auto simple = std::dynamic_pointer_cast<ChTMsimpleTire>(c.tire);
        simple->m_states.vsx = simple->m_states.omega = 0;
        plot("Fiala", *std::dynamic_pointer_cast<ChFialaTire>(a.tire));
        plot("TMeasy", *std::dynamic_pointer_cast<ChTMeasyTire>(b.tire));
        plot("TMsimple", *simple);
    }
}
CPP
"${CXX:-$compiler}" -std=c++17 -O1 -DNDEBUG -fno-access-control -I"$root/src" -I"$root/src/chrono_thirdparty/yaml-cpp/include" -I"$build" \
    -isystem "$eigen" "$tmp/main.cpp" -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/queries"
"$tmp/queries" "$repo" "$tmp" | grep '^[0-9]' > "$out/tire-queries.csv"
cp "$tmp/tire-plots.txt" "$out/tire-plots.txt"
