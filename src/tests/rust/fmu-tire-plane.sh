#!/usr/bin/env bash
# Usage: bash src/tests/rust/fmu-tire-plane.sh BUILD OUT
# BUILD is a shared Chrono build with CH_ENABLE_MODULE_VEHICLE=ON (Chrono_vehicle). Writes
# OUT/fmu-tire-plane.csv.
#
# The documented behaviour of FMU_ForceElementTire, computed by the real ChTMeasyTire:
# the glue of src/chrono_vehicle/fmi/cosim/fmu2_force_element_tire/FMU_ForceElementTire.cpp
# (CreateTire, SynchronizeTire once per DoStep, the Advance loop of doStepIMPL and
# CalculateTireOutputs) with two corrections of the compiled unit:
#   - the local terrain also overrides ChTerrain::GetPoint, so the flat patch passes through
#     (x, y, terrain_height) (the compiled LocalTerrain returns height 0 there,
#     ChTerrain.cpp:31, through ChTerrain::GetProperties);
#   - each Advance(h) is preceded by SetStepsize(h), so the bristles integrate over the step
#     that the unit advances (ChTMeasyTire::Advance integrates over m_stepsize, 1 ms).
# The inputs are those of rust/tests/fmu-tire.csv (scene, k, time, interval, step_size and
# the 18 inputs of each DoStep); the rows have the same columns, with the corrected outputs.
set -euo pipefail
build=$(realpath "${1:?Provide the Chrono build directory}")
mkdir -p "${2:?Provide the output directory}"
out=$(realpath "$2")
setting() { sed -n "s/^$1:[^=]*=//p" "$build/CMakeCache.txt"; }
root=$(setting CMAKE_HOME_DIRECTORY)
compiler=$(setting CMAKE_CXX_COMPILER)
eigen=${EIGEN3_INCLUDE_DIR:-$(setting EIGEN3_INCLUDE_DIR)}
if [[ ! -f "$build/lib/libChrono_vehicle.so" ]]; then
    echo "Build Chrono_vehicle in $build first." >&2
    exit 1
fi
tmp=$(mktemp -d "${TMPDIR:-/tmp}/fmu-tire-plane.XXXXXXXX")
trap 'rm -rf -- "$tmp"' EXIT
cat > "$tmp/reference.cpp" <<'CPP'
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>
#include "chrono/physics/ChSystemSMC.h"
#include "chrono_vehicle/ChTerrain.h"
#include "chrono_vehicle/wheeled_vehicle/ChTire.h"
#include "chrono_vehicle/wheeled_vehicle/ChWheel.h"
#include "chrono_vehicle/utils/ChVehicleUtilsJSON.h"

using namespace chrono;
using namespace chrono::vehicle;

class PlaneTerrain : public ChTerrain {
  public:
    double height = 0;
    ChVector3d normal = ChVector3d(0, 0, 1);
    double mu = 0.8;
    virtual double GetHeight(const ChVector3d& loc) const override { return height; }
    virtual ChVector3d GetPoint(const ChVector3d& loc) const override { return ChVector3d(loc.x(), loc.y(), height); }
    virtual ChVector3d GetNormal(const ChVector3d& loc) const override { return normal; }
    virtual float GetCoefficientFriction(const ChVector3d& loc) const override { return (float)mu; }
};

class Wheel : public ChWheel {
  public:
    Wheel() : ChWheel("tire_wheel"), m_inertia(ChVector3d(0)) {}
    virtual double GetWheelMass() const override { return 0; }
    virtual const ChVector3d& GetWheelInertia() const override { return m_inertia; }
    virtual double GetRadius() const override { return 1; }
    virtual double GetWidth() const override { return 1; }

  private:
    ChVector3d m_inertia;
};

int main(int argc, char** argv) {
    if (argc != 4) return 1;
    std::ifstream in(argv[2]);
    std::vector<std::vector<double>> rows;
    for (std::string line; std::getline(in, line);) {
        std::stringstream ss(line);
        std::vector<double> r;
        for (std::string cell; std::getline(ss, cell, ',');) r.push_back(std::stod(cell));
        rows.push_back(r);
    }
    std::ofstream csv(argv[3]);
    csv << std::setprecision(17);
    size_t i = 0;
    while (i < rows.size()) {
        int scene = (int)rows[i][0];
        ChSystemSMC sys;
        auto tire = ReadTireJSON(argv[1]);
        tire->SetCollisionType(ChTire::CollisionType::SINGLE_POINT);
        auto spindle = chrono_types::make_shared<ChSpindle>();
        sys.AddBody(spindle);
        auto wheel = chrono_types::make_shared<Wheel>();
        wheel->Initialize(nullptr, spindle, LEFT);
        wheel->SetTire(tire);
        tire->Initialize(wheel);
        PlaneTerrain terrain;
        double m_time = rows[i][2];
        for (; i < rows.size() && (int)rows[i][0] == scene; ++i) {
            const auto& r = rows[i];
            double t = r[2], interval = r[3], step_size = r[4];
            spindle->SetPos(ChVector3d(r[5], r[6], r[7]));
            spindle->SetRot(ChQuaterniond(r[8], r[9], r[10], r[11]));
            spindle->SetLinVel(ChVector3d(r[12], r[13], r[14]));
            spindle->SetAngVelParent(ChVector3d(r[15], r[16], r[17]));
            terrain.height = r[18];
            terrain.normal = ChVector3d(r[19], r[20], r[21]);
            terrain.mu = r[22];
            tire->Synchronize(m_time, terrain);
            while (m_time < t + interval) {
                double h = std::min(t + interval - m_time, std::min(interval, step_size));
                tire->SetStepsize(h);
                tire->Advance(h);
                m_time += h;
            }
            auto load = tire->ReportTireForce(&terrain);
            for (int k = 0; k < 23; ++k) csv << (k ? "," : "") << r[k];
            for (const auto& v : {load.point, load.force, load.moment, ChVector3d(r[5], r[6], r[7])})
                csv << "," << v.x() << "," << v.y() << "," << v.z();
            csv << "\n";
        }
    }
    csv.close();
    return csv ? 0 : 1;
}
CPP
"$compiler" -std=c++17 -O1 -g0 -DNDEBUG -I"$root/src" -I"$build" -isystem "$eigen" "$tmp/reference.cpp" \
    -L"$build/lib" -Wl,-rpath,"$build/lib" -lChrono_vehicle -lChrono_core -o "$tmp/reference"
# The first columns of each row are printed as integers when they are whole numbers.
"$tmp/reference" "$root/data/vehicle/fmi/handling_tire/TMeasyTire.json" "$root/rust/tests/fmu-tire.csv" "$tmp/raw.csv"
python3 - "$tmp/raw.csv" "$out/fmu-tire-plane.csv" <<'PY'
import sys
with open(sys.argv[1]) as f, open(sys.argv[2], "w") as o:
    for line in f:
        cells = line.strip().split(",")
        cells[0], cells[1] = str(int(float(cells[0]))), str(int(float(cells[1])))
        o.write(",".join(cells) + "\n")
PY
